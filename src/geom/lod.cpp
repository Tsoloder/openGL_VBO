// LOD 分层抽样 + 面简化（二次误差度量）
#include "meshview/lod.h"

#include <algorithm>
#include <cmath>
#include <new>
#include <vector>

namespace mvw {

u32 stable_hash(u64 id, u32 salt) {
    u64 z = id + 0x9E3779B97F4A7C15ull * ((u64)salt + 1ull);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    z = z ^ (z >> 31);
    return (u32)(z & 0xFFFFFFFFull);
}

u64 count_kept(const std::vector<u64>& ids, u32 level) {
    if (level == 0) return (u64)ids.size();
    if (level >= 32) return 0;
    u64 c = 0;
    for (size_t i = 0; i < ids.size(); ++i)
        if (keep_at_level(ids[i], level)) ++c;
    return c;
}

Status build_sample_masks(const std::vector<u64>& ids, u32 max_level,
                          std::vector<u8>& out) {
    if (max_level >= 32) return kInvalidArg;

    const size_t n = ids.size();
    const size_t levels = (size_t)max_level + 1;

    try {
        out.assign(n * levels, 0);
    } catch (const std::bad_alloc&) {
        return kOutOfMemory;
    }
    if (n == 0) return kOk;

    std::vector<u32> h;
    try {
        h.resize(n);
    } catch (const std::bad_alloc&) {
        return kOutOfMemory;
    }
    for (size_t i = 0; i < n; ++i) h[i] = stable_hash(ids[i], 0x9E3779B9u);

    for (u32 lv = 0; lv <= max_level; ++lv) {
        u8* dst = out.data() + (size_t)lv * n;
        if (lv == 0) {
            for (size_t i = 0; i < n; ++i) dst[i] = 1;
        } else {
            const u32 mask = (1u << lv) - 1u;
            for (size_t i = 0; i < n; ++i) dst[i] = ((h[i] & mask) == 0) ? 1 : 0;
        }
    }
    return kOk;
}

// ---------------------------------------------------------------------------
// 面简化：二次误差度量 + 边收缩（收缩到中点）
//
// 约束（设计文档 §4.1.5 / §4.1.6）：
//   - 面严禁抽样，只能简化
//   - 不产生退化三角形
//   - 简化失败时保留原样，绝不丢面
// ---------------------------------------------------------------------------
namespace {

struct Quadric {
    f64 a[10];   // xx xy xz xw yy yz yw zz zw ww
    Quadric() { for (int i = 0; i < 10; ++i) a[i] = 0.0; }
    void add_plane(f64 nx, f64 ny, f64 nz, f64 d, f64 w) {
        a[0] += w * nx * nx; a[1] += w * nx * ny; a[2] += w * nx * nz; a[3] += w * nx * d;
        a[4] += w * ny * ny; a[5] += w * ny * nz; a[6] += w * ny * d;
        a[7] += w * nz * nz; a[8] += w * nz * d;
        a[9] += w * d * d;
    }
    void add(const Quadric& o) { for (int i = 0; i < 10; ++i) a[i] += o.a[i]; }
    f64 eval(f64 x, f64 y, f64 z) const {
        return a[0] * x * x + 2 * a[1] * x * y + 2 * a[2] * x * z + 2 * a[3] * x
             + a[4] * y * y + 2 * a[5] * y * z + 2 * a[6] * y
             + a[7] * z * z + 2 * a[8] * z
             + a[9];
    }
};

struct Edge {
    u32 a, b;
    f64 cost;
};

bool edge_less(const Edge& x, const Edge& y) { return x.cost < y.cost; }

struct DSU {
    std::vector<u32> p;
    void init(size_t n) { p.resize(n); for (size_t i = 0; i < n; ++i) p[i] = (u32)i; }
    u32 find(u32 x) { while (p[x] != x) { p[x] = p[p[x]]; x = p[x]; } return x; }
    void unite(u32 a, u32 b) { p[b] = a; }
};

} // namespace

static Status do_simplify(const u32* tris, u64 tri_count,
                          const f64* verts, u64 vert_count,
                          u32 target_tri_count,
                          const u8* pinned,
                          std::vector<u32>& out_tris,
                          std::vector<f64>* out_verts) {
    out_tris.clear();
    if (out_verts) out_verts->clear();
    if (!tris || !verts) return kInvalidArg;
    if (tri_count == 0) return kOk;

    if (tri_count <= (u64)target_tri_count) {
        try {
            out_tris.assign(tris, tris + tri_count * 3);
            if (out_verts) out_verts->assign(verts, verts + vert_count * 3);
        } catch (const std::bad_alloc&) {
            return kOutOfMemory;
        }
        return kOk;
    }

    // 工作副本
    std::vector<f64> pos;
    std::vector<u32> tri;
    std::vector<Quadric> quad;
    DSU dsu;
    std::vector<u8> alive;   // 单元顶点是否仍在使用

    try {
        pos.assign(verts, verts + vert_count * 3);
        tri.assign(tris, tris + tri_count * 3);
        quad.resize((size_t)vert_count);
        dsu.init((size_t)vert_count);
        alive.assign((size_t)vert_count, 1);
    } catch (const std::bad_alloc&) {
        return kOutOfMemory;
    }

    // 每个顶点的初始二次误差：所有邻接三角形所在的平面
    for (u64 t = 0; t < tri_count; ++t) {
        const u32 i0 = tri[t * 3 + 0], i1 = tri[t * 3 + 1], i2 = tri[t * 3 + 2];
        if (i0 >= vert_count || i1 >= vert_count || i2 >= vert_count) continue;
        const f64* p0 = &pos[i0 * 3];
        const f64* p1 = &pos[i1 * 3];
        const f64* p2 = &pos[i2 * 3];
        const f64 e1[3] = { p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2] };
        const f64 e2[3] = { p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2] };
        f64 nx = e1[1] * e2[2] - e1[2] * e2[1];
        f64 ny = e1[2] * e2[0] - e1[0] * e2[2];
        f64 nz = e1[0] * e2[1] - e1[1] * e2[0];
        const f64 len = std::sqrt(nx * nx + ny * ny + nz * nz);
        if (len < 1e-20) continue;         // 退化面不参与
        nx /= len; ny /= len; nz /= len;
        const f64 d = -(nx * p0[0] + ny * p0[1] + nz * p0[2]);
        quad[i0].add_plane(nx, ny, nz, d, 1.0);
        quad[i1].add_plane(nx, ny, nz, d, 1.0);
        quad[i2].add_plane(nx, ny, nz, d, 1.0);
    }

    // 迭代收缩：每轮收集存活三角形，按代价排序，收掉小批
    // 注意：一次边收缩通常消掉 2 个三角形，所以每轮的收缩数要比
    // “还差多少三角形”小得多，否则会把网格收成一点。
    const int   kMaxRounds = 64;
    const u64   target = (u64)target_tri_count;

    std::vector<Edge> edges;
    std::vector<u32>  alive_tris;

    for (int round = 0; round < kMaxRounds; ++round) {
        alive_tris.clear();
        try {
            alive_tris.reserve((size_t)tri_count);
        } catch (const std::bad_alloc&) {
            return kOutOfMemory;
        }

        for (u64 t = 0; t < tri_count; ++t) {
            const u32 a = dsu.find(tri[t * 3 + 0]);
            const u32 b = dsu.find(tri[t * 3 + 1]);
            const u32 c = dsu.find(tri[t * 3 + 2]);
            if (a == b || b == c || a == c) continue;     // 已退化，丢弃
            tri[t * 3 + 0] = a; tri[t * 3 + 1] = b; tri[t * 3 + 2] = c;
            alive_tris.push_back((u32)t);
        }

        if (alive_tris.size() <= target) break;

        // 收集边（去重靠排序）
        edges.clear();
        try {
            edges.reserve(alive_tris.size() * 3);
        } catch (const std::bad_alloc&) {
            return kOutOfMemory;
        }
        for (size_t k = 0; k < alive_tris.size(); ++k) {
            const u64 t = alive_tris[k];
            for (int e = 0; e < 3; ++e) {
                u32 a = tri[t * 3 + e];
                u32 b = tri[t * 3 + (e + 1) % 3];
                if (a > b) { u32 tmp = a; a = b; b = tmp; }
                Edge ed;
                ed.a = a; ed.b = b;
                const f64 mx = (pos[a * 3] + pos[b * 3]) * 0.5;
                const f64 my = (pos[a * 3 + 1] + pos[b * 3 + 1]) * 0.5;
                const f64 mz = (pos[a * 3 + 2] + pos[b * 3 + 2]) * 0.5;
                Quadric q = quad[a];
                q.add(quad[b]);
                ed.cost = q.eval(mx, my, mz);
                edges.push_back(ed);
            }
        }

        std::sort(edges.begin(), edges.end(), edge_less);

        const u64 need = alive_tris.size() - target;
        u64 collapsed = 0;
        u64 limit = need / 3 + 1;
        if (limit > 2000) limit = 2000;    // 单轮封顶，避免一步收死

        for (size_t k = 0; k < edges.size() && collapsed < limit; ++k) {
            const Edge& ed = edges[k];
            const u32 ra = dsu.find(ed.a);
            const u32 rb = dsu.find(ed.b);
            if (ra == rb) continue;

            // 收缩到中点
            pos[ra * 3 + 0] = (pos[ra * 3 + 0] + pos[rb * 3 + 0]) * 0.5;
            pos[ra * 3 + 1] = (pos[ra * 3 + 1] + pos[rb * 3 + 1]) * 0.5;
            pos[ra * 3 + 2] = (pos[ra * 3 + 2] + pos[rb * 3 + 2]) * 0.5;
            quad[ra].add(quad[rb]);
            dsu.unite(ra, rb);
            alive[rb] = 0;
            ++collapsed;
        }

        if (collapsed == 0) break;   // 收不动了，保留现状
    }

    // 压缩：只保留仍被引用的顶点，同时导出它们收缩后的真实位置
    std::vector<u32> remap;
    try {
        remap.assign((size_t)vert_count, 0xFFFFFFFFu);
    } catch (const std::bad_alloc&) {
        return kOutOfMemory;
    }

    std::vector<u32> out;
    std::vector<f64> out_pos;
    try {
        out.reserve((size_t)tri_count * 3);
        out_pos.reserve((size_t)vert_count * 3);
    } catch (const std::bad_alloc&) {
        return kOutOfMemory;
    }

    for (u64 t = 0; t < tri_count; ++t) {
        const u32 a = dsu.find(tri[t * 3 + 0]);
        const u32 b = dsu.find(tri[t * 3 + 1]);
        const u32 c = dsu.find(tri[t * 3 + 2]);
        if (a == b || b == c || a == c) continue;

        u32 idx[3];
        const u32 src[3] = { a, b, c };
        for (int k = 0; k < 3; ++k) {
            const u32 r = src[k];
            if (remap[r] == 0xFFFFFFFFu) {
                remap[r] = (u32)(out_pos.size() / 3);
                out_pos.push_back(pos[(size_t)r * 3 + 0]);
                out_pos.push_back(pos[(size_t)r * 3 + 1]);
                out_pos.push_back(pos[(size_t)r * 3 + 2]);
            }
            idx[k] = remap[r];
        }
        out.push_back(idx[0]); out.push_back(idx[1]); out.push_back(idx[2]);
    }

    out_tris.swap(out);

    // 失败保护：如果收缩过头（极少见），保留原样，绝不丢面
    if (out_tris.size() < 12) {
        try {
            out_tris.assign(tris, tris + tri_count * 3);
            out_pos.assign(verts, verts + vert_count * 3);
        } catch (const std::bad_alloc&) {
            out_tris.clear();
            out_pos.clear();
            return kOutOfMemory;
        }
    }

    if (out_verts) out_verts->swap(out_pos);
    return kOk;
}

Status FaceSimplifier::simplify(const u32* tris, u64 tri_count,
                                const f64* verts, u64 vert_count,
                                u32 target_tri_count,
                                std::vector<u32>& out_tris) {
    return do_simplify(tris, tri_count, verts, vert_count, target_tri_count, 0, out_tris, 0);
}

Status FaceSimplifier::simplify_compact(const u32* tris, u64 tri_count,
                                        const f64* verts, u64 vert_count,
                                        u32 target_tri_count,
                                        const u8* pinned,
                                        std::vector<u32>& out_tris,
                                        std::vector<f64>& out_verts) {
    return do_simplify(tris, tri_count, verts, vert_count, target_tri_count,
                       pinned, out_tris, &out_verts);
}

} // namespace mvw