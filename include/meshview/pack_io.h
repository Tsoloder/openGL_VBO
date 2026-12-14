// 契约头文件：包读写与 mmap
#pragma once

#include "types.h"
#include "pack_format.h"

#include <string>
#include <vector>

namespace mvw {

// ---------------------------------------------------------------------------
// 只读内存映射文件。Windows 与 POSIX 各一套实现，接口一致。
// ---------------------------------------------------------------------------
class MappedFile {
public:
    MappedFile();
    ~MappedFile();

    Status open(const char* path);
    void   close();

    const void* data() const { return data_; }
    u64         size() const { return size_; }
    bool        valid() const { return data_ != 0; }

private:
    MappedFile(const MappedFile&);
    MappedFile& operator=(const MappedFile&);

    const void* data_;
    u64         size_;
#if defined(_WIN32)
    void*       file_;
    void*       map_;
#else
    int         fd_;
#endif
};

// ---------------------------------------------------------------------------
// 写包。数据先攒在内存里，最后一次落盘。
// 一亿单元的包约 1~2 GB，所以内部按块 add，不留整份副本。
// ---------------------------------------------------------------------------
class PackWriter {
public:
    PackWriter();
    ~PackWriter();

    // 头部元信息，必须在 add_block/add_field 之前调用一次
    void set_header(const FileHeader& h);

    // 追加一块。顶点与索引数据会被复制进包。
    // aux_data/aux_bytes（v5）：附加区，面 L0 用来挂 quad->cell 映射。
    // 返回 kOk 或错误码。
    Status add_block(const BlockRecord& rec, const void* vertex_data, u64 vertex_bytes,
                     const void* index_data, u64 index_bytes,
                     const void* aux_data = 0, u64 aux_bytes = 0);

    // 追加一个场数组
    Status add_field(const FieldRecord& rec, const void* data, u64 bytes);

    // 追加一个实体（层级节点）。必须在 add_block 之前把实体加完，
    // 因为写盘时实体表紧跟在块表与场表后面。
    Status add_entity(const EntityRecord& e);

    // 落盘。会自动回填 header 里的 count / offset。
    Status write(const char* path);

    u32 block_count() const { return (u32)blocks_.size(); }
    u32 field_count() const { return (u32)fields_.size(); }
    u32 entity_count() const { return (u32)entities_.size(); }

private:
    PackWriter(const PackWriter&);
    PackWriter& operator=(const PackWriter&);

    FileHeader              header_;
    bool                    has_header_;
    std::vector<BlockRecord> blocks_;
    std::vector<FieldRecord> fields_;
    std::vector<EntityRecord> entities_;
    std::vector<u8>          data_;      // 数据区
    std::vector<u64>         block_off_; // 每块在 data_ 里的起点
    std::vector<u64>         block_len_;
    std::vector<u64>         field_off_;
    std::vector<u64>         field_len_;
};

// ---------------------------------------------------------------------------
// 读包。open 之后所有访问都是指针算术，不拷贝。
// ---------------------------------------------------------------------------
class PackReader {
public:
    PackReader();
    ~PackReader();

    Status open(const char* path);
    void   close();

    bool                valid() const { return opened_; }
    const FileHeader&   header() const { return header_; }
    u32                 block_count() const { return header_.block_count; }
    u32                 field_count() const { return header_.field_count; }

    const BlockRecord* block(u32 i) const;
    const FieldRecord* field(u32 i) const;
    const EntityRecord* entity(u32 i) const;
    const EntityRecord* find_entity(const char* name) const;
    const FieldRecord* find_field(const char* name) const;
    u32 entity_count() const { return header_.entity_count; }

    const void* block_vertex(u32 i) const;
    const void* block_index(u32 i) const;
    // v5：附加区（quad->cell 映射），没有则返回 0
    const void* block_aux(u32 i, u64* bytes) const;
    const void* field_data(u32 i) const;

private:
    PackReader(const PackReader&);
    PackReader& operator=(const PackReader&);

    MappedFile         file_;
    FileHeader         header_;
    const BlockRecord* blocks_;
    const FieldRecord* fields_;
    const EntityRecord* entities_;
    const u8*          data_;
    bool               opened_;
};

} // namespace mvw