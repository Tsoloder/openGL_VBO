// 显存池：把几何数据从"一个实体一个 VBO"改成"一个池里若干段"
//
// 为什么要有这层：
//   GL 3.3 没有 buffer 重定位。按实体各建一个 VBO 的模型下，想在中间插入或
//   删除一条记录，只能新建 buffer 拷过去，亿级规模下就是几百 MB 到几 GB 的
//   搬运。改成段分配之后，增删只是段表上的操作，显存不动。
//
// 两种池，用途与回收策略不同，不能混用：
//   kPoolStatic  GL_STATIC_DRAW。长期驻留的包数据。删除时标墓碑，空间进空洞
//                链表，下次分配优先复用。驱动会把这类 buffer 放进显存。
//   kPoolScratch GL_STREAM_DRAW。切片 / 联动边 / 法线 / 极点这类临时几何。
//                整体 reset，写指针归零，不回收单个对象。驱动会把它放在
//                主存 pinned 映射上。
//
//   两者物理分开是硬要求：usage hint 决定驱动的内存放置，混在一个 buffer 里
//   驱动只能按最悲观那个对待，整块降级。
//
// slab 结构：池不是一个大 buffer，而是若干 slab。每条几何记录必须完整落在
// 单个 slab 内，所以扩容永远是"新建一个装得下的 slab"，从不搬迁已有数据，
// VAO 也就从不因扩容失效。
#pragma once

#include "meshview/types.h"
#include "meshview/gl_api.h"

#include <vector>

namespace mvw {

class RenderDevice;

enum PoolKind {
    kPoolStatic  = 0,
    kPoolScratch = 1
};

static const u32 kSegNone = 0xFFFFFFFFu;

// 一段显存的身份。实体表只存这个，不存 GL 对象。
// slot 与 gen 成对使用：槽被回收再分配给别人之后，老引用靠 gen 失配来发现。
struct GeomSeg {
    u32 pool;
    u32 slab;
    u32 slot;
    u32 gen;

    GeomSeg() : pool(kSegNone), slab(kSegNone), slot(kSegNone), gen(0u) {}
    bool null() const { return slot == kSegNone; }
};

// 段在 buffer 内的位置。分配时池给出，调用方缓存起来建 VAO。
struct SegPlace {
    u64 v_off;
    u64 v_bytes;
    u64 i_off;
    u64 i_bytes;

    SegPlace() : v_off(0), v_bytes(0), i_off(0), i_bytes(0) {}
    bool indexed() const { return i_bytes != 0; }
};

class GeomPool {
public:
    GeomPool();
    ~GeomPool();

    // min_slab_bytes 是单个 slab 的起步容量，实际容量按请求向上取 2 的幂。
    Status init(RenderDevice* dev, PoolKind kind, u64 min_slab_bytes);
    void   shutdown();
    bool   ready() const { return dev_ != 0; }

    // 分配并上传。idx 为空表示这段用 DrawArrays（点云）。
    Status alloc(const void* verts, u64 vbytes,
                 const void* idx, u64 ibytes,
                 GeomSeg& out, SegPlace& place);

    // 只上传索引，顶点复用 src 段所在的那份显存。
    // 包里边的五级 stride、点记录都共享面 L0 的顶点，显存里也应该只有一份。
    Status alloc_shared(const GeomSeg& src, const void* idx, u64 ibytes,
                        GeomSeg& out, SegPlace& place);

    // 原地改写。off 是段内字节偏移。设备侧走 glBufferSubData，不产生新段。
    Status write_verts(const GeomSeg& s, u64 off, const void* data, u64 bytes);
    Status write_index(const GeomSeg& s, u64 off, const void* data, u64 bytes);

    // 归还一段。静态池标墓碑并把空间挂进空洞，临时池只清 live 标记。
    // 传值语义，调用方可以把手里的 seg 直接忘掉。
    void release(const GeomSeg& s);

    // 临时池：写指针归零、所有槽失效，下一轮从头分配。
    // 静态池调用它是空操作，返回 kUnsupported。
    Status reset();

    bool valid(const GeomSeg& s) const;
    bool place_of(const GeomSeg& s, SegPlace& out) const;

    // 段落在哪个 GL buffer 上，建 VAO 时要用
    gl::GLuint vbo_of(const GeomSeg& s) const;
    gl::GLuint ibo_of(const GeomSeg& s) const;
    // 段当前的索引字节偏移。compact 会改它，所以调用方不能自己缓存。
    u64 index_offset_of(const GeomSeg& s) const;

    // VAO 归调用方所有，但 compact 要改段偏移，所以池得能重新配置它。
    // 传 vao=0 表示注销。
    void attach_vao(const GeomSeg& s, gl::GLuint vao, gl::GLenum index_type);
    void detach_vao(const GeomSeg& s);

    u64 bytes_used() const;
    u64 bytes_wasted() const;   // 墓碑占着的空间，压缩阈值看这个
    u32 live_count() const;
    u32 slab_count() const;
    // 把活段已归零的 slab 整块还给驱动，返回回收块数。
    // 批量删除之后调一次；单独删一两段不值得扫。
    u32 sweep();
    // 段级紧凑：把所有活段搬到新 buffer 里重新排列，空洞彻底还回去。
    // 走跨 buffer 拷贝，所以不存在同 buffer 内重叠的未定义行为。
    // 代价是整池搬一次 + 每个 VAO 重新配置一次。临时池不支持：它 reset 就够了。
    Status compact();
    const char* kind_name() const;

private:
    GeomPool(const GeomPool&);
    GeomPool& operator=(const GeomPool&);

    struct FreeRun {
        u64 off;
        u64 bytes;
    };

    struct Slab {
        gl::GLuint vbuf;
        gl::GLuint ibuf;
        u64 v_cap;
        u64 i_cap;
        u64 v_used;
        u64 i_used;
        u32 live;                      // 这块上的活段数，归零就整块还回驱动
        std::vector<FreeRun> v_free;   // 按 off 升序，相邻已合并
        std::vector<FreeRun> i_free;

        Slab() : vbuf(0), ibuf(0), v_cap(0), i_cap(0),
                 v_used(0), i_used(0), live(0) {}
    };

    struct SlotRec {
        u32  gen;
        u32  vslab;
        u32  islab;
        u64  v_off;
        u64  v_bytes;
        u64  i_off;
        u64  i_bytes;
        gl::GLuint vao;          // 调用方建的 VAO，compact 时需要重新配置
        gl::GLenum index_type;
        bool live;
        bool shared_verts;   // 顶点借用别的段，归还时不还顶点空间

        SlotRec() : gen(0), vslab(kSegNone), islab(kSegNone),
                    v_off(0), v_bytes(0), i_off(0), i_bytes(0),
                    vao(0), index_type(GL_UNSIGNED_INT),
                    live(false), shared_verts(false) {}
    };

    // 两种池分配逻辑相同（空洞优先、尾追加、新建 slab），
    // 区别只在 usage hint 与是否支持 reset。
    u32  alloc_region(bool is_vertex, u64 bytes, u64& off);
    u32  new_slab(u64 v_bytes, u64 i_bytes);
    u32  new_slot();
    static bool take_from(std::vector<FreeRun>& runs, u64 bytes, u64& off);
    static void put_run(std::vector<FreeRun>& runs, u64 off, u64 bytes);
    void upload(u32 vslab, u64 v_off, const void* verts, u64 vbytes,
                u32 islab, u64 i_off, const void* idx, u64 ibytes);

    RenderDevice*     dev_;
    PoolKind          kind_;
    u64               min_slab_bytes_;
    u32               gen_counter_;

    std::vector<Slab>    slabs_;
    std::vector<SlotRec> slots_;
    std::vector<u32>     free_slots_;
};

} // namespace mvw
