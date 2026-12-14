// PackWriter / PackReader 实现。
// 写端：数据按 4KB 对齐攒进 data_，落盘时先写头与表、再分块写数据区，不做整包第二份拷贝。
// 读端：mmap 之后所有访问都是指针算术。
#include "meshview/pack_io.h"

#include <cstdio>
#include <cstring>
#include <fstream>

namespace mvw {

// ---------------------------------------------------------------------------
// 小工具
// ---------------------------------------------------------------------------
static u64 align_up(u64 v, u64 a) {
    if (a == 0) return v;
    u64 r = v % a;
    return r ? (v + (a - r)) : v;
}

// 表里记录的对齐要求（BlockRecord/FieldRecord 里含 u64/f64）
static const u64 kTableAlign = 8;

PackWriter::PackWriter()
    : has_header_(false) {
    std::memset(&header_, 0, sizeof(header_));
}

PackWriter::~PackWriter() {
}

void PackWriter::set_header(const FileHeader& h) {
    header_ = h;
    has_header_ = true;
}

// data_ 尾部补零到 kAlignBytes 边界，返回新的起点
static Status pad_to_align(std::vector<u8>& buf, u64* out_off) {
    u64 cur = (u64)buf.size();
    u64 want = align_up(cur, kAlignBytes);
    if (want != cur) {
        u64 pad = want - cur;
        try {
            buf.resize((size_t)want, (u8)0);
        } catch (...) {
            return kOutOfMemory;
        }
    }
    *out_off = want;
    return kOk;
}

// 追加 bytes 到 buf，返回起始偏移
static Status append_region(std::vector<u8>& buf, const void* src, u64 bytes, u64* out_off) {
    u64 start = (u64)buf.size();
    if (bytes == 0) {
        *out_off = start;
        return kOk;
    }
    if (!src) return kInvalidArg;
    // 尺寸先检查：偏移 + 长度不能越过 size_t 能表示的地址空间
    if (bytes > (u64)(size_t)-1 || start > (u64)(size_t)-1 - bytes) return kOutOfMemory;
    try {
        const u8* p = static_cast<const u8*>(src);
        buf.insert(buf.end(), p, p + bytes);
    } catch (...) {
        return kOutOfMemory;
    }
    *out_off = start;
    return kOk;
}

Status PackWriter::add_block(const BlockRecord& rec, const void* vertex_data, u64 vertex_bytes,
                             const void* index_data, u64 index_bytes,
                             const void* aux_data, u64 aux_bytes) {
    if (!has_header_) return kInvalidArg;
    if (vertex_bytes && !vertex_data) return kInvalidArg;
    if (index_bytes && !index_data) return kInvalidArg;
    if (aux_bytes && !aux_data) return kInvalidArg;

    // 整块起点对齐到 4KB，块内子区再按 8 字节对齐（量化顶点 stride 为 8，索引才不会错位）
    u64 block_start = 0;
    Status st = pad_to_align(data_, &block_start);
    if (st != kOk) return st;

    u64 v_off = 0;
    u64 v_bytes = vertex_bytes;
    if (rec.ref_record != 0) {
        // 共享顶点缓冲：不重复追写，直接指向被引用记录的顶点区
        // 语义是 ref_record = 目标下标 + 1，使得 memset 0 天然表示“自带”
        const u32 idx = rec.ref_record - 1;
        if ((size_t)idx >= blocks_.size()) return kInvalidArg;
        v_off   = blocks_[idx].vertex_offset;
        v_bytes = blocks_[idx].vertex_bytes;
    } else {
        st = append_region(data_, vertex_data, vertex_bytes, &v_off);
        if (st != kOk) return st;
    }

    u64 i_off = (u64)data_.size();
    if (index_bytes) {
        u64 aligned = align_up(i_off, kTableAlign);
        if (aligned != i_off) {
            try {
                data_.resize((size_t)aligned, (u8)0);
            } catch (...) {
                return kOutOfMemory;
            }
            i_off = aligned;
        }
        u64 got = 0;
        st = append_region(data_, index_data, index_bytes, &got);
        if (st != kOk) return st;
    }

    u64 block_end = (u64)data_.size();

    // 附加区（v5）：8 字节对齐就够，它只存 u32 数组
    u64 a_off = 0;
    if (aux_bytes) {
        u64 aligned = align_up(block_end, kTableAlign);
        if (aligned != block_end) {
            try {
                data_.resize((size_t)aligned, (u8)0);
            } catch (...) {
                return kOutOfMemory;
            }
        }
        st = append_region(data_, aux_data, aux_bytes, &a_off);
        if (st != kOk) return st;
        block_end = (u64)data_.size();
    }

    // 回填记录：偏移都是相对 data_offset（= data_ 的起点）的，
    // 不能用块内相对偏移，否则第 2 块之后读端会算错位置。
    BlockRecord out = rec;
    out.vertex_offset = v_off;
    out.vertex_bytes  = v_bytes;
    out.index_offset  = (index_bytes ? i_off : 0);
    out.index_bytes   = index_bytes;
    out.aux_offset    = a_off;
    out.aux_bytes     = aux_bytes;

    try {
        blocks_.push_back(out);
        block_off_.push_back(block_start);
        block_len_.push_back(block_end - block_start);
    } catch (...) {
        return kOutOfMemory;
    }
    return kOk;
}

Status PackWriter::add_field(const FieldRecord& rec, const void* data, u64 bytes) {
    if (!has_header_) return kInvalidArg;
    if (bytes && !data) return kInvalidArg;

    u64 start = 0;
    Status st = pad_to_align(data_, &start);
    if (st != kOk) return st;

    u64 off = 0;
    st = append_region(data_, data, bytes, &off);
    if (st != kOk) return st;

    FieldRecord out = rec;
    out.offset = off;             // 相对 data_offset
    out.bytes  = bytes;

    try {
        fields_.push_back(out);
        field_off_.push_back(start);
        field_len_.push_back(bytes);
    } catch (...) {
        return kOutOfMemory;
    }
    return kOk;
}

Status PackWriter::write(const char* path) {
    if (!path || !*path) return kInvalidArg;
    if (!has_header_) return kInvalidArg;

    const u64 hdr_bytes    = (u64)sizeof(FileHeader);
    const u64 block_bytes  = (u64)blocks_.size() * (u64)sizeof(BlockRecord);
    const u64 field_bytes  = (u64)fields_.size() * (u64)sizeof(FieldRecord);
    const u64 entity_bytes = (u64)entities_.size() * (u64)sizeof(EntityRecord);
    const u64 data_bytes   = (u64)data_.size();

    // 表区偏移：头 → 块表 → 场表 → 实体表 → 数据区
    FileHeader h = header_;
    h.block_count     = (u32)blocks_.size();
    h.field_count     = (u32)fields_.size();
    h.entity_count    = (u32)entities_.size();
    h.blocks_offset   = align_up(hdr_bytes, kTableAlign);
    h.fields_offset   = align_up(h.blocks_offset + block_bytes, kTableAlign);
    h.entities_offset = align_up(h.fields_offset + field_bytes, kTableAlign);
    h.data_offset     = align_up(h.entities_offset + entity_bytes, kAlignBytes);
    h.root_entity     = entities_.empty() ? kNoEntity : 0u;

    if (h.blocks_offset < hdr_bytes) return kInvalidArg;  // 溢出兜底
    if (h.data_offset < h.entities_offset) return kInvalidArg;

    std::ofstream f(path, std::ios::binary | std::ios::out | std::ios::trunc);
    if (!f) return kIoError;

    bool ok = true;

    f.write(reinterpret_cast<const char*>(&h), (std::streamsize)hdr_bytes);
    if (!f) ok = false;

    // 表逐条写：不拼临时缓冲，避免整包副本
    if (ok) {
        for (size_t i = 0; i < blocks_.size(); ++i) {
            f.write(reinterpret_cast<const char*>(&blocks_[i]), (std::streamsize)sizeof(BlockRecord));
            if (!f) { ok = false; break; }
        }
    }
    if (ok) {
        for (size_t i = 0; i < fields_.size(); ++i) {
            f.write(reinterpret_cast<const char*>(&fields_[i]), (std::streamsize)sizeof(FieldRecord));
            if (!f) { ok = false; break; }
        }
    }
    if (ok) {
        for (size_t i = 0; i < entities_.size(); ++i) {
            f.write(reinterpret_cast<const char*>(&entities_[i]), (std::streamsize)sizeof(EntityRecord));
            if (!f) { ok = false; break; }
        }
    }

    // 表区尾部补零到 data_offset
    if (ok) {
        u64 cur = h.fields_offset + field_bytes;
        cur = h.entities_offset + entity_bytes;
        if (h.data_offset > cur) {
            char zeros[kAlignBytes];
            std::memset(zeros, 0, sizeof(zeros));
            u64 pad = h.data_offset - cur;
            while (pad > 0) {
                u64 n = pad < (u64)sizeof(zeros) ? pad : (u64)sizeof(zeros);
                f.write(zeros, (std::streamsize)n);
                if (!f) { ok = false; break; }
                pad -= n;
            }
        }
    }

    // 数据区分块落盘（8MB 一段），不做整包二次拷贝
    if (ok && data_bytes > 0) {
        const u64 kChunk = 8ull * 1024 * 1024;
        const char* base = reinterpret_cast<const char*>(&data_[0]);
        u64 off = 0;
        while (off < data_bytes) {
            u64 n = data_bytes - off;
            if (n > kChunk) n = kChunk;
            f.write(base + off, (std::streamsize)n);
            if (!f) { ok = false; break; }
            off += n;
        }
    }

    f.flush();
    if (!f) ok = false;
    f.close();
    if (!f) ok = false;

    if (!ok) {
        std::remove(path);   // 写失败不留半截包
        return kIoError;
    }
    return kOk;
}

// ---------------------------------------------------------------------------
// PackReader
// ---------------------------------------------------------------------------
PackReader::PackReader()
    : blocks_(0), fields_(0), entities_(0), data_(0), opened_(false) {
    std::memset(&header_, 0, sizeof(header_));
}

PackReader::~PackReader() {
    close();
}

void PackReader::close() {
    file_.close();
    blocks_ = 0;
    fields_ = 0;
    entities_ = 0;
    data_   = 0;
    opened_ = false;
    std::memset(&header_, 0, sizeof(header_));
}

Status PackReader::open(const char* path) {
    close();

    Status st = file_.open(path);
    if (st != kOk) return st;

    const u64 fsize = file_.size();
    if (fsize < (u64)sizeof(FileHeader)) return kCorrupt;

    std::memcpy(&header_, file_.data(), sizeof(FileHeader));

    if (std::memcmp(header_.magic, kPackMagic, sizeof(kPackMagic)) != 0) return kCorrupt;
    if (header_.version != kPackVersion) return kUnsupported;

    const u64 hdr_bytes   = (u64)sizeof(FileHeader);
    const u64 block_bytes = (u64)header_.block_count * (u64)sizeof(BlockRecord);
    const u64 field_bytes = (u64)header_.field_count * (u64)sizeof(FieldRecord);

    // 表区范围必须落在文件内，且表项按 8 字节对齐（映射基址是页对齐的，不齐就没法安全解引用）
    if (header_.blocks_offset < hdr_bytes) return kCorrupt;
    if (header_.blocks_offset % kTableAlign != 0) return kCorrupt;
    if (block_bytes > fsize - header_.blocks_offset) return kCorrupt;

    if (header_.fields_offset % kTableAlign != 0) return kCorrupt;
    if (header_.fields_offset < hdr_bytes) return kCorrupt;
    if (field_bytes > fsize - header_.fields_offset) return kCorrupt;

    if (header_.fields_offset + field_bytes < header_.fields_offset) return kCorrupt;

    if (header_.data_offset < hdr_bytes) return kCorrupt;
    if (header_.data_offset > fsize) return kCorrupt;

    const u8* base = static_cast<const u8*>(file_.data());
    blocks_ = reinterpret_cast<const BlockRecord*>(base + header_.blocks_offset);
    fields_ = reinterpret_cast<const FieldRecord*>(base + header_.fields_offset);
    entities_ = 0;
    if (header_.entity_count > 0) {
        const u64 ent_bytes = (u64)header_.entity_count * (u64)sizeof(EntityRecord);
        if (header_.entities_offset % kTableAlign != 0) return kCorrupt;
        if (header_.entities_offset < hdr_bytes) return kCorrupt;
        if (ent_bytes > fsize - header_.entities_offset) return kCorrupt;
        entities_ = reinterpret_cast<const EntityRecord*>(base + header_.entities_offset);
    }
    data_   = base + header_.data_offset;

    opened_ = true;
    return kOk;
}

const BlockRecord* PackReader::block(u32 i) const {
    if (!opened_ || !blocks_ || i >= header_.block_count) return 0;
    return &blocks_[i];
}

const FieldRecord* PackReader::field(u32 i) const {
    if (!opened_ || !fields_ || i >= header_.field_count) return 0;
    return &fields_[i];
}

const EntityRecord* PackReader::entity(u32 i) const {
    if (!opened_ || !entities_ || i >= header_.entity_count) return 0;
    return &entities_[i];
}

const EntityRecord* PackReader::find_entity(const char* name) const {
    if (!opened_ || !entities_ || !name) return 0;
    for (u32 i = 0; i < header_.entity_count; ++i) {
        const char* n = entities_[i].name;
        bool eq = true;
        for (u32 k = 0; k < (u32)sizeof(entities_[i].name); ++k) {
            if (n[k] != name[k]) { eq = false; break; }
            if (n[k] == 0) break;
        }
        if (eq) return &entities_[i];
    }
    return 0;
}

Status PackWriter::add_entity(const EntityRecord& e) {
    try {
        entities_.push_back(e);
    } catch (...) {
        return kOutOfMemory;
    }
    return kOk;
}

const char* entity_type_name(u32 type) {
    switch (type) {
    case kEntityRoot:        return "root";
    case kEntityGroup:       return "group";
    case kEntityCadPoint:    return "cad_point";
    case kEntityCadLine:     return "cad_line";
    case kEntityCadSurface:  return "cad_surface";
    case kEntityMeshSurface: return "mesh_surface";
    case kEntityBlock:       return "block";
    default:                 return "unknown";
    }
}

// 场名零填充，最多 32 字节；字段数很少，线性比较即可
static bool field_name_eq(const FieldRecord& rec, const char* name) {
    for (u32 i = 0; i < (u32)sizeof(rec.name); ++i) {
        char c = name[i];
        if (c == '\0') return rec.name[i] == '\0';
        if (rec.name[i] != c) return false;
    }
    return false;   // 名称长到 32 字节还没结束，不可能等于记录里的名
}

const FieldRecord* PackReader::find_field(const char* name) const {
    if (!opened_ || !fields_ || !name) return 0;
    for (u32 i = 0; i < header_.field_count; ++i) {
        if (field_name_eq(fields_[i], name)) return &fields_[i];
    }
    return 0;
}

// data_ 区可用长度
static u64 reader_data_size(const FileHeader& h, const MappedFile& f) {
    u64 fsize = f.size();
    if (h.data_offset > fsize) return 0;
    return fsize - h.data_offset;
}

const void* PackReader::block_vertex(u32 i) const {
    const BlockRecord* r = block(i);
    if (!r) return 0;
    u64 avail = reader_data_size(header_, file_);
    if (r->vertex_offset > avail) return 0;
    if (r->vertex_bytes > avail - r->vertex_offset) return 0;
    return data_ + r->vertex_offset;
}

const void* PackReader::block_index(u32 i) const {
    const BlockRecord* r = block(i);
    if (!r) return 0;
    u64 avail = reader_data_size(header_, file_);
    if (r->index_offset > avail) return 0;
    if (r->index_bytes > avail - r->index_offset) return 0;
    return data_ + r->index_offset;
}

const void* PackReader::block_aux(u32 i, u64* bytes) const {
    const BlockRecord* r = block(i);
    if (bytes) *bytes = 0;
    if (!r || r->aux_bytes == 0) return 0;
    u64 avail = reader_data_size(header_, file_);
    if (r->aux_offset > avail) return 0;
    if (r->aux_bytes > avail - r->aux_offset) return 0;
    if (bytes) *bytes = r->aux_bytes;
    return data_ + r->aux_offset;
}

const void* PackReader::field_data(u32 i) const {
    const FieldRecord* r = field(i);
    if (!r) return 0;
    u64 avail = reader_data_size(header_, file_);
    if (r->offset > avail) return 0;
    if (r->bytes > avail - r->offset) return 0;
    return data_ + r->offset;
}

} // namespace mvw