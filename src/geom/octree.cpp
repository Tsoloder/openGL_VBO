// 八叉树分块与 Morton 重排
#include "meshview/octree.h"

#include <algorithm>
#include <cstring>
#include <new>

namespace mvw {

// ---------------------------------------------------------------------------
u64 morton_encode3(u32 x, u32 y, u32 z) {
    // 三个 21 位分量交织，共 63 位。21 次循环，比逐位 63 次快得多。
    u64 code = 0;
    for (int i = 20; i >= 0; --i) {
        code = (code << 3)
             | ((u64)((x >> i) & 1u) << 2)
             | ((u64)((y >> i) & 1u) << 1)
             |  (u64)((z >> i) & 1u);
    }
    return code;
}

void morton_decode3(u64 code, u32& x, u32& y, u32& z) {
    // 与 encode 反向：高位先出，所以从 20 递减到 0
    x = y = z = 0;
    for (int i = 20; i >= 0; --i) {
        x = (x << 1) | (u32)((code >> (i * 3 + 2)) & 1u);
        y = (y << 1) | (u32)((code >> (i * 3 + 1)) & 1u);
        z = (z << 1) | (u32)((code >> (i * 3 + 0)) & 1u);
    }
}

// ---------------------------------------------------------------------------
OctreeParams::OctreeParams()
    : max_cells_per_block(500000), max_depth(24) {}

namespace {

struct Task {
    BBox3d box;
    u32    depth;
    u64    begin;
    u64    end;
};

inline Vec3d center_of(const f64* xyz, u64 i) {
    return Vec3d(xyz[i * 3 + 0], xyz[i * 3 + 1], xyz[i * 3 + 2]);
}

inline BBox3d bbox_of_range(const f64* xyz, const u64* order, u64 begin, u64 end) {
    BBox3d b;
    for (u64 i = begin; i < end; ++i) b.expand(center_of(xyz, order[i]));
    return b;
}

} // namespace

Status build_octree(const CellCenters& centers, const OctreeParams& params,
                    OctreeResult& out) {
    if (!centers.xyz || centers.count == 0) return kInvalidArg;
    if (params.max_cells_per_block == 0) return kInvalidArg;
    // 每个单元要两份 8 字节下标数组，超过 4 亿会吃掉 6.4 GB
    if (centers.count > 400000000ull) {
        log_error("build_octree: 单元数 %llu 超出本实现的处理上限",
                  (unsigned long long)centers.count);
        return kOutOfMemory;
    }

    const u64 n = centers.count;

    try {
        out.blocks.clear();
        out.cell_order.resize((size_t)n);
        for (u64 i = 0; i < n; ++i) out.cell_order[(size_t)i] = i;
    } catch (const std::bad_alloc&) {
        return kOutOfMemory;
    }

    std::vector<u64> tmp;
    std::vector<Task> stack;
    try {
        tmp.resize((size_t)n);
        stack.reserve(1024);
    } catch (const std::bad_alloc&) {
        return kOutOfMemory;
    }

    // 根节点包围盒
    BBox3d root = bbox_of_range(centers.xyz, out.cell_order.data(), 0, n);
    if (root.empty()) return kCorrupt;

    {
        Task t;
        t.box   = root;
        t.depth = 0;
        t.begin = 0;
        t.end   = n;
        stack.push_back(t);
    }

    const f64* xyz = centers.xyz;
    u64* order = out.cell_order.data();

    // 显式栈，孩子按 Morton 序（位 2=x, 1=y, 0=z 的组合 0..7）压栈。
    // 为了结果里兄弟块连续，压栈顺序要反过来：先把 7 号压进去，最后压 0 号。
    while (!stack.empty()) {
        Task t = stack.back();
        stack.pop_back();

        const u64 cnt = t.end - t.begin;
        const bool leaf = (cnt <= params.max_cells_per_block) || (t.depth >= params.max_depth);

        if (leaf) {
            if (cnt > 0) {
                BlockSplit b;
                b.cell_begin = t.begin;
                b.cell_count = cnt;
                b.bbox       = bbox_of_range(xyz, order, t.begin, t.end);
                b.depth      = t.depth;
                out.blocks.push_back(b);
            }
            continue;
        }

        // 按八分区分桶
        const Vec3d c = t.box.center();
        u64 counts[8] = { 0, 0, 0, 0, 0, 0, 0, 0 };
        for (u64 i = t.begin; i < t.end; ++i) {
            Vec3d p = center_of(xyz, order[i]);
            u32 oct = 0;
            if (p.x >= c.x) oct |= 4u;
            if (p.y >= c.y) oct |= 2u;
            if (p.z >= c.z) oct |= 1u;
            ++counts[oct];
        }

        u64 offset[9];
        offset[0] = t.begin;
        for (int o = 0; o < 8; ++o) offset[o + 1] = offset[o] + counts[o];
        u64 cursor[8];
        for (int o = 0; o < 8; ++o) cursor[o] = offset[o];

        for (u64 i = t.begin; i < t.end; ++i) {
            Vec3d p = center_of(xyz, order[i]);
            u32 oct = 0;
            if (p.x >= c.x) oct |= 4u;
            if (p.y >= c.y) oct |= 2u;
            if (p.z >= c.z) oct |= 1u;
            tmp[(size_t)cursor[oct]++] = order[i];
        }
        std::memcpy(order + t.begin, &tmp[(size_t)t.begin],
                    (size_t)cnt * sizeof(u64));

        // 孩子包围盒按父盒八分
        const Vec3d mn = t.box.mn, mx = t.box.mx;
        for (int o = 7; o >= 0; --o) {
            if (counts[o] == 0) continue;
            Task ch;
            ch.depth = t.depth + 1;
            ch.begin = offset[o];
            ch.end   = offset[o] + counts[o];
            ch.box.mn = Vec3d((o & 4) ? c.x : mn.x, (o & 2) ? c.y : mn.y, (o & 1) ? c.z : mn.z);
            ch.box.mx = Vec3d((o & 4) ? mx.x : c.x, (o & 2) ? mx.y : c.y, (o & 1) ? mx.z : c.z);
            stack.push_back(ch);
        }
    }

    return kOk;
}

} // namespace mvw