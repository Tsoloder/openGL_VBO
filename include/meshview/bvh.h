// 契约头文件：块内 BVH 与批量统计
#pragma once

#include "types.h"
#include "selection.h"

#include <vector>

namespace mvw {

struct Ray {
    Vec3d origin;
    Vec3d dir;          // 不要求归一化
    Ray();
    Ray(const Vec3d& o, const Vec3d& d);
};

struct RayHit {
    u64 index;          // 命中的单元下标（全局下标）
    f64 t;              // 射线参数
    RayHit();
};

// 块内单元中心的 BVH（用中心点近似，做粗筛足够）。
// 精确到面片级的求交是渲染侧的事，M0 只要粗筛。
class CellBVH {
public:
    CellBVH();

    // centers: 紧凑布局，每单元 3 个 double（全局数组）
    // ids: 本块包含的单元全局下标
    Status build(const f64* centers, const std::vector<u64>& ids);

    // 射线求交，返回最近的命中。未命中返回 false。
    bool raycast(const f64* centers, const Ray& r, RayHit& out) const;

    // 盒选：把包围盒内的单元下标追加到 out
    void query_box(const f64* centers, const BBox3d& box, std::vector<u64>& out) const;

    u64 node_count() const { return nodes_.size(); }

private:
    struct Node {
        BBox3d box;
        u32    left;      // 内部节点：左孩子下标；叶节点：ids 起始
        u32    right;     // 内部节点：右孩子下标；叶节点：0
        u32    count;     // 0 表示内部节点
    };

    std::vector<Node> nodes_;
    std::vector<u64>  ids_;
    u32               root_;
};

// ---------------------------------------------------------------------------
// 批量统计
// ---------------------------------------------------------------------------
struct FieldReduce {
    f64 min_value;
    f64 max_value;
    f64 sum;
    u64 count;
    FieldReduce();
};

// values: 紧凑数组（单元数或节点数），mask 为 null 时统计全部
FieldReduce reduce_field(const f64* values, u64 n, const BitSet* mask);

// 多线程分段统计，n 很大时用它。内部按 4 线程切分，结果汇总后与单线程一致。
FieldReduce reduce_field_parallel(const f64* values, u64 n, const BitSet* mask);
// 直方图：把 values 按 [lo, hi] 分 bins 段统计条数，可选 mask
Status histogram_field(const f64* values, u64 n, const BitSet* mask,
                       f64 lo, f64 hi, u32 bins, std::vector<u64>& out_counts);

// ---------------------------------------------------------------------------
// 三角形 BVH：真正的面片求交，用于精确拾取
// ---------------------------------------------------------------------------
struct TriHit {
    u64 tri;      // 三角形下标
    f64 t;        // 射线参数
    f64 u, v;     // 重心坐标
    TriHit();
};

class TriBVH {
public:
    TriBVH();

    // verts: 3 * vert_count，tris: 3 * tri_count
    Status build(const f64* verts, const u32* tris, u64 tri_count);

    // 最近命中（Mölter–Trumbore）
    bool raycast(const f64* verts, const u32* tris, const Ray& r, TriHit& out) const;

    u64 node_count() const { return nodes_.size(); }

private:
    struct TNode {
        BBox3d box;
        u32    left;
        u32    right;
        u32    begin;
        u32    count;
    };

    std::vector<TNode> nodes_;
    std::vector<u32>   tris_;
    u32                root_;
};

} // namespace mvw