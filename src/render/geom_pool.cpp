// 显存池实现。约定见 geom_pool.h。
#include "meshview/geom_pool.h"
#include "meshview/render_device.h"

#include <cstdio>
#include <cstring>
#include <algorithm>

namespace mvw {

// 段对齐：256 字节。顶点取数以 32 字节为粒度，取 256 是为了让每次段切换
// 都落在页内稳定的位置，代价是每段平均浪费百来字节，相对记录体量可忽略。
static const u64 kSegAlign  = 256;
static const u64 kSlabAlign = 4096;

static u64 align_up(u64 v, u64 a) {
    return a ? ((v + a - 1) / a) * a : v;
}

// slab 容量按 2 的幂取档，避免大量碎 slab
static u64 pick_cap(u64 need, u64 min_cap) {
    u64 cap = min_cap;
    if (cap < 1u << 20) cap = 1u << 20;
    while (cap < need) cap <<= 1;
    return align_up(cap, kSlabAlign);
}

GeomPool::GeomPool()
    : dev_(0), kind_(kPoolStatic), min_slab_bytes_(16u << 20),
      gen_counter_(0) {}

GeomPool::~GeomPool() {
    // 不在这里删 GL 对象：析构时机可能已经没有当前上下文。
    // 宿主应在上下文还在时调 shutdown()。
}

Status GeomPool::init(RenderDevice* dev, PoolKind kind, u64 min_slab_bytes) {
    if (!dev || !dev->ready()) return kInvalidArg;
    dev_ = dev;
    kind_ = kind;
    min_slab_bytes_ = min_slab_bytes ? min_slab_bytes : (16u << 20);
    return kOk;
}

void GeomPool::shutdown() {
    if (!dev_) return;
    const gl::Api& api = dev_->api();
    for (size_t i = 0; i < slabs_.size(); ++i) {
        if (slabs_[i].vbuf) api.DeleteBuffers(1, &slabs_[i].vbuf);
        if (slabs_[i].ibuf) api.DeleteBuffers(1, &slabs_[i].ibuf);
    }
    slabs_.clear();
    slots_.clear();
    free_slots_.clear();
    dev_ = 0;
}

// ---------------------------------------------------------------------------
// 空间分配
// ---------------------------------------------------------------------------

bool GeomPool::take_from(std::vector<FreeRun>& runs, u64 bytes, u64& off) {
    for (size_t k = 0; k < runs.size(); ++k) {
        if (runs[k].bytes < bytes) continue;
        off = runs[k].off;
        if (runs[k].bytes == bytes) {
            runs.erase(runs.begin() + (std::ptrdiff_t)k);
        } else {
            runs[k].off += bytes;
            runs[k].bytes -= bytes;
        }
        return true;
    }
    return false;
}

void GeomPool::put_run(std::vector<FreeRun>& runs, u64 off, u64 bytes) {
    if (bytes == 0) return;
    size_t k = 0;
    while (k < runs.size() && runs[k].off < off) ++k;
    FreeRun nr;
    nr.off = off;
    nr.bytes = bytes;
    runs.insert(runs.begin() + (std::ptrdiff_t)k, nr);
    // 与后继合并
    if (k + 1 < runs.size() && runs[k].off + runs[k].bytes == runs[k + 1].off) {
        runs[k].bytes += runs[k + 1].bytes;
        runs.erase(runs.begin() + (std::ptrdiff_t)(k + 1));
    }
    // 与前驱合并
    if (k > 0 && runs[k - 1].off + runs[k - 1].bytes == runs[k].off) {
        runs[k - 1].bytes += runs[k].bytes;
        runs.erase(runs.begin() + (std::ptrdiff_t)k);
    }
}

u32 GeomPool::new_slab(u64 v_bytes, u64 i_bytes) {
    if (!dev_) return kSegNone;
    const gl::Api& api = dev_->api();
    // usage hint 决定驱动的内存放置：驻留数据走显存，草稿数据走 pinned 主存。
    const gl::GLenum usage = (kind_ == kPoolScratch) ? GL_STREAM_DRAW : GL_STATIC_DRAW;

    Slab sl;
    if (v_bytes) {
        sl.v_cap = pick_cap(v_bytes, min_slab_bytes_);
        api.GenBuffers(1, &sl.vbuf);
        if (!sl.vbuf) return kSegNone;
        api.BindBuffer(GL_ARRAY_BUFFER, sl.vbuf);
        api.BufferData(GL_ARRAY_BUFFER, (gl::GLsizeiptr)sl.v_cap, 0, usage);
    }
    if (i_bytes) {
        sl.i_cap = pick_cap(i_bytes, min_slab_bytes_ / 4 ? min_slab_bytes_ / 4 : 1u << 20);
        api.GenBuffers(1, &sl.ibuf);
        if (!sl.ibuf) {
            if (sl.vbuf) api.DeleteBuffers(1, &sl.vbuf);
            return kSegNone;
        }
        api.BindBuffer(GL_ELEMENT_ARRAY_BUFFER, sl.ibuf);
        api.BufferData(GL_ELEMENT_ARRAY_BUFFER, (gl::GLsizeiptr)sl.i_cap, 0, usage);
    }
    api.BindBuffer(GL_ARRAY_BUFFER, 0);
    api.BindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);

    slabs_.push_back(sl);
    return (u32)slabs_.size() - 1;
}

u32 GeomPool::alloc_region(bool is_vertex, u64 bytes, u64& off) {
    if (bytes == 0) return kSegNone;

    // 1) 空洞优先：复用已释放的空间，避免显存随增删单调增长
    for (u32 i = 0; i < (u32)slabs_.size(); ++i) {
        std::vector<FreeRun>& runs = is_vertex ? slabs_[i].v_free : slabs_[i].i_free;
        if (take_from(runs, bytes, off)) return i;
    }
    // 2) 尾部追加
    for (u32 i = 0; i < (u32)slabs_.size(); ++i) {
        u64& used = is_vertex ? slabs_[i].v_used : slabs_[i].i_used;
        const u64 cap = is_vertex ? slabs_[i].v_cap : slabs_[i].i_cap;
        if (cap >= used + bytes) {
            off = used;
            used += bytes;
            return i;
        }
    }
    // 3) 新建 slab（只建需要的那一侧，另一侧不必占容量）
    const u32 si = new_slab(is_vertex ? bytes : 0, is_vertex ? 0 : bytes);
    if (si == kSegNone) return kSegNone;
    if (is_vertex) {
        off = slabs_[si].v_used;
        slabs_[si].v_used += bytes;
    } else {
        off = slabs_[si].i_used;
        slabs_[si].i_used += bytes;
    }
    return si;
}

u32 GeomPool::new_slot() {
    ++gen_counter_;
    if (gen_counter_ == 0) ++gen_counter_;   // 0 留作"未分配"
    u32 idx;
    if (!free_slots_.empty()) {
        idx = free_slots_.back();
        free_slots_.pop_back();
    } else {
        slots_.push_back(SlotRec());
        idx = (u32)slots_.size() - 1;
    }
    slots_[idx].gen = gen_counter_;
    return idx;
}

// ---------------------------------------------------------------------------
// 上传
// ---------------------------------------------------------------------------

void GeomPool::upload(u32 vslab, u64 v_off, const void* verts, u64 vbytes,
                      u32 islab, u64 i_off, const void* idx, u64 ibytes) {
    const gl::Api& api = dev_->api();
    if (verts && vbytes && vslab != kSegNone) {
        api.BindBuffer(GL_ARRAY_BUFFER, slabs_[vslab].vbuf);
        api.BufferSubData(GL_ARRAY_BUFFER, (gl::GLintptr)v_off,
                          (gl::GLsizeiptr)vbytes, verts);
    }
    if (idx && ibytes && islab != kSegNone) {
        api.BindBuffer(GL_ELEMENT_ARRAY_BUFFER, slabs_[islab].ibuf);
        api.BufferSubData(GL_ELEMENT_ARRAY_BUFFER, (gl::GLintptr)i_off,
                          (gl::GLsizeiptr)ibytes, idx);
    }
    api.BindBuffer(GL_ARRAY_BUFFER, 0);
    api.BindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
}

Status GeomPool::alloc(const void* verts, u64 vbytes,
                       const void* idx, u64 ibytes,
                       GeomSeg& out, SegPlace& place) {
    if (!dev_ || !verts || vbytes == 0) return kInvalidArg;

    const u64 va = align_up(vbytes, kSegAlign);
    const u64 ia = ibytes ? align_up(ibytes, kSegAlign) : 0;

    u32 vslab = kSegNone, islab = kSegNone;
    u64 voff = 0, ioff = 0;
    vslab = alloc_region(true, va, voff);
    if (vslab == kSegNone) return kOutOfMemory;
    if (ia) {
        islab = alloc_region(false, ia, ioff);
        if (islab == kSegNone) return kOutOfMemory;
    }

    upload(vslab, voff, verts, vbytes, islab, ioff, idx, ibytes);

    const u32 si = new_slot();
    SlotRec& r = slots_[si];
    r.vslab = vslab;
    r.islab = islab;
    r.v_off = voff;
    r.v_bytes = vbytes;
    r.i_off = ioff;
    r.i_bytes = ibytes;
    r.live = true;
    r.shared_verts = false;
    slabs_[vslab].live++;
    if (islab != kSegNone) slabs_[islab].live++;

    out.pool = (u32)kind_;
    out.slab = vslab;
    out.slot = si;
    out.gen = r.gen;

    place.v_off = voff;
    place.v_bytes = vbytes;
    place.i_off = ioff;
    place.i_bytes = ibytes;
    return kOk;
}

Status GeomPool::alloc_shared(const GeomSeg& src, const void* idx, u64 ibytes,
                              GeomSeg& out, SegPlace& place) {
    if (!dev_ || src.null()) return kInvalidArg;
    if (!valid(src)) return kNotFound;
    const SlotRec& sr = slots_[src.slot];

    const u64 ia = ibytes ? align_up(ibytes, kSegAlign) : 0;
    u32 islab = kSegNone;
    u64 ioff = 0;
    if (ia) {
        islab = alloc_region(false, ia, ioff);
        if (islab == kSegNone) return kOutOfMemory;
    }

    upload(kSegNone, 0, 0, 0, islab, ioff, idx, ibytes);

    const u32 si = new_slot();
    SlotRec& r = slots_[si];
    r.vslab = sr.vslab;
    r.islab = islab;
    r.v_off = sr.v_off;
    r.v_bytes = sr.v_bytes;
    r.i_off = ioff;
    r.i_bytes = ibytes;
    r.live = true;
    r.shared_verts = true;
    slabs_[sr.vslab].live++;
    if (islab != kSegNone) slabs_[islab].live++;

    out.pool = (u32)kind_;
    out.slab = sr.vslab;
    out.slot = si;
    out.gen = r.gen;

    place.v_off = sr.v_off;
    place.v_bytes = sr.v_bytes;
    place.i_off = ioff;
    place.i_bytes = ibytes;
    return kOk;
}

// ---------------------------------------------------------------------------
// 改写与回收
// ---------------------------------------------------------------------------

Status GeomPool::write_verts(const GeomSeg& s, u64 off, const void* data, u64 bytes) {
    if (!valid(s) || !data) return kInvalidArg;
    const SlotRec& r = slots_[s.slot];
    if (off + bytes > r.v_bytes) return kInvalidArg;
    if (r.vslab == kSegNone) return kInvalidArg;
    const gl::Api& api = dev_->api();
    api.BindBuffer(GL_ARRAY_BUFFER, slabs_[r.vslab].vbuf);
    api.BufferSubData(GL_ARRAY_BUFFER, (gl::GLintptr)(r.v_off + off),
                      (gl::GLsizeiptr)bytes, data);
    api.BindBuffer(GL_ARRAY_BUFFER, 0);
    return kOk;
}

Status GeomPool::write_index(const GeomSeg& s, u64 off, const void* data, u64 bytes) {
    if (!valid(s) || !data) return kInvalidArg;
    const SlotRec& r = slots_[s.slot];
    if (off + bytes > r.i_bytes) return kInvalidArg;
    if (r.islab == kSegNone) return kInvalidArg;
    const gl::Api& api = dev_->api();
    api.BindBuffer(GL_ELEMENT_ARRAY_BUFFER, slabs_[r.islab].ibuf);
    api.BufferSubData(GL_ELEMENT_ARRAY_BUFFER, (gl::GLintptr)(r.i_off + off),
                      (gl::GLsizeiptr)bytes, data);
    api.BindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
    return kOk;
}

void GeomPool::release(const GeomSeg& s) {
    if (!valid(s)) return;
    SlotRec& r = slots_[s.slot];

    // 归还空间并减掉 slab 上的活段计数。
    // 整块回收不在这里做：批量删除时一块一块扫太浪费，交给 sweep()。
    if (!r.shared_verts && r.vslab != kSegNone) {
        put_run(slabs_[r.vslab].v_free, r.v_off, align_up(r.v_bytes, kSegAlign));
        if (slabs_[r.vslab].live) slabs_[r.vslab].live--;
    }
    if (r.i_bytes && r.islab != kSegNone) {
        put_run(slabs_[r.islab].i_free, r.i_off, align_up(r.i_bytes, kSegAlign));
        if (slabs_[r.islab].live) slabs_[r.islab].live--;
    }

    r.live = false;
    free_slots_.push_back(s.slot);
}

u32 GeomPool::sweep() {
    if (!dev_ || slabs_.size() <= 1) return 0;
    const gl::Api& api = dev_->api();
    u32 n = 0;
    // 从后往前扫：删掉一块只影响它后面的下标，而后面的已经处理过了
    for (i32 i = (i32)slabs_.size() - 1; i >= 0; --i) {
        if (slabs_.size() <= 1) break;
        if (slabs_[(size_t)i].live > 0) continue;
        if (slabs_[(size_t)i].v_cap == 0 && slabs_[(size_t)i].i_cap == 0) continue;

        if (slabs_[(size_t)i].vbuf) api.DeleteBuffers(1, &slabs_[(size_t)i].vbuf);
        if (slabs_[(size_t)i].ibuf) api.DeleteBuffers(1, &slabs_[(size_t)i].ibuf);
        slabs_.erase(slabs_.begin() + (std::ptrdiff_t)i);

        for (size_t k = 0; k < slots_.size(); ++k) {
            if (slots_[k].vslab != kSegNone && slots_[k].vslab > (u32)i) slots_[k].vslab--;
            if (slots_[k].islab != kSegNone && slots_[k].islab > (u32)i) slots_[k].islab--;
        }
        ++n;
    }
    return n;
}

Status GeomPool::reset() {
    if (!dev_) return kInvalidArg;
    if (kind_ != kPoolScratch) return kUnsupported;
    for (size_t i = 0; i < slabs_.size(); ++i) {
        slabs_[i].v_used = 0;
        slabs_[i].i_used = 0;
        slabs_[i].v_free.clear();
        slabs_[i].i_free.clear();
    }
    slots_.clear();
    free_slots_.clear();
    return kOk;
}

// ---------------------------------------------------------------------------
// 查询
// ---------------------------------------------------------------------------

bool GeomPool::valid(const GeomSeg& s) const {
    if (s.null()) return false;
    if (s.pool != (u32)kind_) return false;
    if (s.slot >= slots_.size()) return false;
    const SlotRec& r = slots_[s.slot];
    return r.live && r.gen == s.gen;
}

bool GeomPool::place_of(const GeomSeg& s, SegPlace& out) const {
    if (!valid(s)) return false;
    const SlotRec& r = slots_[s.slot];
    out.v_off = r.v_off;
    out.v_bytes = r.v_bytes;
    out.i_off = r.i_off;
    out.i_bytes = r.i_bytes;
    return true;
}

gl::GLuint GeomPool::vbo_of(const GeomSeg& s) const {
    if (!valid(s)) return 0;
    const SlotRec& r = slots_[s.slot];
    if (r.vslab == kSegNone) return 0;
    return slabs_[r.vslab].vbuf;
}

gl::GLuint GeomPool::ibo_of(const GeomSeg& s) const {
    if (!valid(s)) return 0;
    const SlotRec& r = slots_[s.slot];
    if (r.islab == kSegNone) return 0;
    return slabs_[r.islab].ibuf;
}

u64 GeomPool::index_offset_of(const GeomSeg& s) const {
    if (!valid(s)) return 0;
    return slots_[s.slot].i_off;
}

void GeomPool::attach_vao(const GeomSeg& s, gl::GLuint vao, gl::GLenum index_type) {
    if (!valid(s)) return;
    slots_[s.slot].vao = vao;
    slots_[s.slot].index_type = index_type;
}

void GeomPool::detach_vao(const GeomSeg& s) {
    if (s.null() || s.slot >= slots_.size()) return;
    slots_[s.slot].vao = 0;
}

// ---------------------------------------------------------------------------
// 段级紧凑
//
// 为什么走“新建 buffer + 跨 buffer 拷”而不是同 buffer 内搬：
// glCopyBufferSubData 对同一 buffer 的重叠区域行为未定义，而把活段向左压紧
// 必然会产生重叠。跨 buffer 拷贝则完全没这个问题，代价只是多一次 buffer 分配。
//
// 共享顶点的段（边/点借用面 L0）必须去重，否则同一块顶点会被搬两次、
// 第二次读到的已经是改过的内容。
// ---------------------------------------------------------------------------
Status GeomPool::compact() {
    if (!dev_) return kInvalidArg;
    if (kind_ != kPoolStatic) return kUnsupported;   // 临时池 reset 就够了
    if (slabs_.empty()) return kOk;

    struct VRange { u32 slab; u64 off; u64 bytes; u64 dst; };
    struct IRange { u32 slot; u32 slab; u64 off; u64 bytes; u64 dst; };
    std::vector<VRange> vr;
    std::vector<IRange> ir;

    // 顶点区间去重：同一 (slab, off) 只搬一次
    for (u32 i = 0; i < (u32)slots_.size(); ++i) {
        const SlotRec& r = slots_[i];
        if (!r.live || r.vslab == kSegNone) continue;
        bool dup = false;
        for (size_t k = 0; k < vr.size(); ++k) {
            if (vr[k].slab == r.vslab && vr[k].off == r.v_off) { dup = true; break; }
        }
        if (dup) continue;
        VRange x;
        x.slab = r.vslab; x.off = r.v_off; x.bytes = r.v_bytes; x.dst = 0;
        vr.push_back(x);
    }
    std::sort(vr.begin(), vr.end(), [](const VRange& a, const VRange& b) {
        return a.slab != b.slab ? a.slab < b.slab : a.off < b.off;
    });

    u64 vtotal = 0;
    for (size_t k = 0; k < vr.size(); ++k) {
        vr[k].dst = align_up(vtotal, kSegAlign);
        vtotal = vr[k].dst + align_up(vr[k].bytes, kSegAlign);
    }

    for (u32 i = 0; i < (u32)slots_.size(); ++i) {
        const SlotRec& r = slots_[i];
        if (!r.live || r.i_bytes == 0 || r.islab == kSegNone) continue;
        IRange y;
        y.slot = i; y.slab = r.islab; y.off = r.i_off; y.bytes = r.i_bytes; y.dst = 0;
        ir.push_back(y);
    }
    std::sort(ir.begin(), ir.end(), [](const IRange& a, const IRange& b) {
        return a.slab != b.slab ? a.slab < b.slab : a.off < b.off;
    });

    u64 itotal = 0;
    for (size_t k = 0; k < ir.size(); ++k) {
        ir[k].dst = align_up(itotal, kSegAlign);
        itotal = ir[k].dst + align_up(ir[k].bytes, kSegAlign);
    }

    const gl::Api& api = dev_->api();

    // 新 buffer 只装活数据，不再有大块空洞
    gl::GLuint nvb = 0, nib = 0;
    u64 nvcap = 0, nicap = 0;
    if (vtotal) {
        nvcap = pick_cap(vtotal, min_slab_bytes_);
        api.GenBuffers(1, &nvb);
        if (!nvb) return kOutOfMemory;
        api.BindBuffer(GL_ARRAY_BUFFER, nvb);
        api.BufferData(GL_ARRAY_BUFFER, (gl::GLsizeiptr)nvcap, 0, GL_STATIC_DRAW);
    }
    if (itotal) {
        nicap = pick_cap(itotal, min_slab_bytes_ / 4 ? min_slab_bytes_ / 4 : 1u << 20);
        api.GenBuffers(1, &nib);
        if (!nib) {
            if (nvb) api.DeleteBuffers(1, &nvb);
            return kOutOfMemory;
        }
        api.BindBuffer(GL_ELEMENT_ARRAY_BUFFER, nib);
        api.BufferData(GL_ELEMENT_ARRAY_BUFFER, (gl::GLsizeiptr)nicap, 0, GL_STATIC_DRAW);
    }

    // 跨 buffer 拷：读侧按 slab 分组，逐段一次
    for (size_t k = 0; k < vr.size(); ++k) {
        if (vr[k].bytes == 0) continue;
        api.BindBuffer(GL_COPY_READ_BUFFER, slabs_[vr[k].slab].vbuf);
        api.BindBuffer(GL_COPY_WRITE_BUFFER, nvb);
        api.CopyBufferSubData(GL_COPY_READ_BUFFER, GL_COPY_WRITE_BUFFER,
                              (gl::GLintptr)vr[k].off, (gl::GLintptr)vr[k].dst,
                              (gl::GLsizeiptr)vr[k].bytes);
    }
    for (size_t k = 0; k < ir.size(); ++k) {
        api.BindBuffer(GL_COPY_READ_BUFFER, slabs_[ir[k].slab].ibuf);
        api.BindBuffer(GL_COPY_WRITE_BUFFER, nib);
        api.CopyBufferSubData(GL_COPY_READ_BUFFER, GL_COPY_WRITE_BUFFER,
                              (gl::GLintptr)ir[k].off, (gl::GLintptr)ir[k].dst,
                              (gl::GLsizeiptr)ir[k].bytes);
    }
    api.BindBuffer(GL_COPY_READ_BUFFER, 0);
    api.BindBuffer(GL_COPY_WRITE_BUFFER, 0);

    // 槽表指向新位置。顶点按去重表查，索引按自己的记录查。
    for (u32 i = 0; i < (u32)slots_.size(); ++i) {
        SlotRec& r = slots_[i];
        if (!r.live) continue;
        for (size_t k = 0; k < vr.size(); ++k) {
            if (vr[k].slab == r.vslab && vr[k].off == r.v_off) { r.v_off = vr[k].dst; break; }
        }
        r.vslab = (nvb ? 0u : kSegNone);
        if (r.i_bytes) {
            for (size_t k = 0; k < ir.size(); ++k) {
                if (ir[k].slot == i) { r.i_off = ir[k].dst; break; }
            }
            r.islab = (nib ? (nvb ? 1u : 0u) : kSegNone);
        }
    }

    // 旧 slab 全换掉
    for (size_t i = 0; i < slabs_.size(); ++i) {
        if (slabs_[i].vbuf) api.DeleteBuffers(1, &slabs_[i].vbuf);
        if (slabs_[i].ibuf) api.DeleteBuffers(1, &slabs_[i].ibuf);
    }
    slabs_.clear();
    if (nvb) {
        Slab sl;
        sl.vbuf = nvb; sl.v_cap = nvcap; sl.v_used = vtotal;
        slabs_.push_back(sl);
    }
    if (nib) {
        Slab sl;
        sl.ibuf = nib; sl.i_cap = nicap; sl.i_used = itotal;
        slabs_.push_back(sl);
    }

    // 每块还有活段，整块计数重算
    for (u32 i = 0; i < (u32)slots_.size(); ++i) {
        if (!slots_[i].live) continue;
        if (slots_[i].vslab != kSegNone) slabs_[slots_[i].vslab].live++;
        if (slots_[i].islab != kSegNone) slabs_[slots_[i].islab].live++;
    }

    // VAO 重新配置：名字不变，所以外面拿着的 handle.vao 仍然有效
    for (u32 i = 0; i < (u32)slots_.size(); ++i) {
        SlotRec& r = slots_[i];
        if (!r.live || r.vao == 0) continue;
        api.BindVertexArray(r.vao);
        if (nvb) {
            api.BindBuffer(GL_ARRAY_BUFFER, nvb);
            api.EnableVertexAttribArray(0);
            api.VertexAttribPointer(0, 3, GL_UNSIGNED_SHORT, GL_TRUE, 8,
                                    (const void*)(std::size_t)r.v_off);
            api.EnableVertexAttribArray(1);
            api.VertexAttribPointer(1, 1, GL_UNSIGNED_SHORT, GL_TRUE, 8,
                                    (const void*)(std::size_t)(r.v_off + 6));
        }
        if (nib && r.i_bytes) {
            api.BindBuffer(GL_ELEMENT_ARRAY_BUFFER, nib);
        }
        api.BindVertexArray(0);
    }
    api.BindBuffer(GL_ARRAY_BUFFER, 0);

    return kOk;
}

u64 GeomPool::bytes_used() const {
    u64 sum = 0;
    for (size_t i = 0; i < slabs_.size(); ++i) sum += slabs_[i].v_used + slabs_[i].i_used;
    return sum;
}

// 当前挂着没用的空间：所有空洞之和，现算。
// 它随增删涨落，涨到一定程度就该做一次压缩。
u64 GeomPool::bytes_wasted() const {
    u64 sum = 0;
    for (size_t i = 0; i < slabs_.size(); ++i) {
        for (size_t k = 0; k < slabs_[i].v_free.size(); ++k) sum += slabs_[i].v_free[k].bytes;
        for (size_t k = 0; k < slabs_[i].i_free.size(); ++k) sum += slabs_[i].i_free[k].bytes;
    }
    return sum;
}

u32 GeomPool::live_count() const {
    u32 n = 0;
    for (size_t i = 0; i < slots_.size(); ++i) if (slots_[i].live) ++n;
    return n;
}

u32 GeomPool::slab_count() const { return (u32)slabs_.size(); }

const char* GeomPool::kind_name() const {
    return kind_ == kPoolStatic ? "static" : "scratch";
}

} // namespace mvw
