#include "meshview/edge_lines.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace mvw {

namespace {

inline u64 edge_key(u32 a, u32 b) {
    return (a < b) ? (((u64)a << 32) | (u64)b) : (((u64)b << 32) | (u64)a);
}
inline u32 key_lo(u64 k) { return (u32)(k & 0xffffffffull); }
inline u32 key_hi(u64 k) { return (u32)(k >> 32); }

struct Walker {
    const f64* pos;
    const std::vector<u32>* off;
    const std::vector<u32>* nbr;
    const std::vector<u32>* eid;
    std::vector<u8>* used;

    // 从 cur 出发（来路是 prev），挑"最接近直行"的未用边。
    // 只接受基本笔直的续接（夹角 < 25°）：块棱处三条线相交，不限制的话
    // 一条线会拐到棱上，变成跨面、弯曲、方向无法归类的长链。
    bool step(u32 prev, u32 cur, u32& next_out, u32& eid_out) const {
        const std::vector<u32>& o = *off;
        const std::vector<u32>& nb_list = *nbr;
        const std::vector<u32>& id_list = *eid;
        std::vector<u8>& u = *used;
        const f64 cx = pos[(size_t)cur * 3 + 0];
        const f64 cy = pos[(size_t)cur * 3 + 1];
        const f64 cz = pos[(size_t)cur * 3 + 2];
        f64 dx = cx - pos[(size_t)prev * 3 + 0];
        f64 dy = cy - pos[(size_t)prev * 3 + 1];
        f64 dz = cz - pos[(size_t)prev * 3 + 2];
        const f64 dl = std::sqrt(dx * dx + dy * dy + dz * dz);
        if (dl > 1e-30) { dx /= dl; dy /= dl; dz /= dl; }

        f64 best = -2.0;
        bool found = false;
        for (u32 s = o[cur]; s < o[cur + 1]; ++s) {
            const u32 nb = nb_list[s];
            if (nb == prev) continue;
            if (u[id_list[s]]) continue;
            f64 ex = pos[(size_t)nb * 3 + 0] - cx;
            f64 ey = pos[(size_t)nb * 3 + 1] - cy;
            f64 ez = pos[(size_t)nb * 3 + 2] - cz;
            const f64 el = std::sqrt(ex * ex + ey * ey + ez * ez);
            if (el < 1e-30) continue;
            const f64 d = (dx * ex + dy * ey + dz * ez) / el;
            if (d > best) { best = d; next_out = nb; eid_out = id_list[s]; found = true; }
        }
        return found && best > 0.90;
    }
};

} // namespace

Status build_edge_polylines(const u32* quads, u64 quad_count,
                            const f64* pos, u64 vertex_count,
                            f64 line_spacing,
                            std::vector<u32>& pool,
                            std::vector<EdgePolyline>& lines) {
    if (!quads || !pos || vertex_count == 0) return kInvalidArg;
    pool.clear();
    lines.clear();
    if (quad_count == 0) return kOk;

    // ---- 1. 唯一无向边 ----
    std::vector<u64> keys;
    keys.reserve((size_t)quad_count * 4);
    for (u64 q = 0; q < quad_count; ++q) {
        const u32* v = &quads[(size_t)q * 4];
        for (int e = 0; e < 4; ++e) {
            const u32 a = v[e];
            const u32 b = v[(e + 1) & 3];
            if (a == b) continue;
            if (a >= vertex_count || b >= vertex_count) return kCorrupt;
            keys.push_back(edge_key(a, b));
        }
    }
    std::sort(keys.begin(), keys.end());
    keys.erase(std::unique(keys.begin(), keys.end()), keys.end());
    const u64 ne = (u64)keys.size();
    if (ne == 0) return kOk;

    // ---- 2. CSR 邻接 ----
    std::vector<u32> off((size_t)vertex_count + 1, 0);
    for (u64 e = 0; e < ne; ++e) {
        ++off[(size_t)key_hi(keys[(size_t)e]) + 1];
        ++off[(size_t)key_lo(keys[(size_t)e]) + 1];
    }
    for (u64 v = 0; v < vertex_count; ++v) off[(size_t)v + 1] += off[(size_t)v];

    std::vector<u32> cursor(off.begin(), off.end() - 1);
    std::vector<u32> nbr((size_t)ne * 2, 0);
    std::vector<u32> eidx((size_t)ne * 2, 0);
    for (u64 e = 0; e < ne; ++e) {
        const u32 a = key_hi(keys[(size_t)e]);
        const u32 b = key_lo(keys[(size_t)e]);
        nbr[(size_t)cursor[a]] = b;  eidx[(size_t)cursor[a]] = (u32)e;  ++cursor[a];
        nbr[(size_t)cursor[b]] = a;  eidx[(size_t)cursor[b]] = (u32)e;  ++cursor[b];
    }

    // ---- 3. 沿"最直"方向拼折线 ----
    Walker w;
    w.pos = pos;
    w.off = &off;
    w.nbr = &nbr;
    w.eid = &eidx;

    std::vector<u8> used((size_t)ne, 0);
    w.used = &used;

    std::vector<u32> chain, head;
    for (u64 e = 0; e < ne; ++e) {
        if (used[(size_t)e]) continue;
        used[(size_t)e] = 1;

        const u32 a = key_hi(keys[(size_t)e]);
        const u32 b = key_lo(keys[(size_t)e]);

        chain.clear();
        chain.push_back(a);
        chain.push_back(b);

        // 从 a 往 b 方向延伸
        {
            u32 prev = a, cur = b;
            for (;;) {
                u32 nx = 0, id = 0;
                if (!w.step(prev, cur, nx, id)) break;
                used[(size_t)id] = 1;
                chain.push_back(nx);
                prev = cur;
                cur = nx;
            }
        }
        // 从 b 往 a 方向延伸（结果要倒序接到前面）
        head.clear();
        {
            u32 prev = b, cur = a;
            for (;;) {
                u32 nx = 0, id = 0;
                if (!w.step(prev, cur, nx, id)) break;
                used[(size_t)id] = 1;
                head.push_back(nx);
                prev = cur;
                cur = nx;
            }
        }
        if (head.size() > 0) {
            chain.insert(chain.begin(), head.rbegin(), head.rend());
        }

        EdgePolyline L;
        L.begin = (u32)pool.size();
        L.count = (u32)chain.size();
        L.key = -1;
        // 主方向：首尾差的主分量
        const u32 v0 = chain.front(), v1 = chain.back();
        const f64 ddx = std::fabs(pos[(size_t)v1 * 3 + 0] - pos[(size_t)v0 * 3 + 0]);
        const f64 ddy = std::fabs(pos[(size_t)v1 * 3 + 1] - pos[(size_t)v0 * 3 + 1]);
        const f64 ddz = std::fabs(pos[(size_t)v1 * 3 + 2] - pos[(size_t)v0 * 3 + 2]);
        L.axis = (ddx >= ddy && ddx >= ddz) ? 0u : ((ddy >= ddz) ? 1u : 2u);

        pool.insert(pool.end(), chain.begin(), chain.end());
        lines.push_back(L);
    }

    // ---- 4. 算抽样键、排序、重排 pool ----
    // 运行时抽稀是按 lines 取样的。如果按“块内第几条”取，一条横贯全场的网格线
    // 在相邻两块里是两条独立折线，会一个抽一个不抽，接缝处就是断口。
    // 所以抽稀键用世界坐标（次轴中点）量化：同一条线在哪一块里都得到同一个 key。
    {
        std::vector<f64> a_of(lines.size(), 0.0);
        std::vector<f64> b_of(lines.size(), 0.0);
        for (size_t i = 0; i < lines.size(); ++i) {
            const EdgePolyline& L = lines[i];
            const u32 mid = pool[(size_t)L.begin + L.count / 2];
            const f64 mx = pos[(size_t)mid * 3 + 0];
            const f64 my = pos[(size_t)mid * 3 + 1];
            const f64 mz = pos[(size_t)mid * 3 + 2];
            if (L.axis == 0)      { a_of[i] = my; b_of[i] = mz; }
            else if (L.axis == 1) { a_of[i] = mz; b_of[i] = mx; }
            else                  { a_of[i] = mx; b_of[i] = my; }
        }

        // 线距：优先用调用方给的全局值（跨块必须一致），没给才从块内估计
        f64 q[3] = { 0.0, 0.0, 0.0 };
        if (line_spacing > 1e-9) {
            q[0] = q[1] = q[2] = line_spacing;
        } else {
        for (u32 ax = 0; ax < 3; ++ax) {
            std::vector<f64> vals;
            for (size_t i = 0; i < lines.size(); ++i)
                if (lines[i].axis == ax) vals.push_back(a_of[i]);
            if (vals.size() < 2) continue;
            std::sort(vals.begin(), vals.end());
            // 用相邻线距的中位数，不用最小值：浮点噪声会让最小值退化成 1e-7。
            std::vector<f64> diffs;
            diffs.reserve(vals.size() - 1);
            for (size_t k = 1; k < vals.size(); ++k) {
                const f64 d = vals[k] - vals[k - 1];
                if (d > 1e-9f) diffs.push_back(d);
            }
            if (diffs.empty()) continue;
            std::sort(diffs.begin(), diffs.end());
            q[ax] = diffs[diffs.size() / 2];
        }
        }

        for (size_t i = 0; i < lines.size(); ++i) {
            const f64 qq = q[lines[i].axis];
            // 抽样键必须两个次轴一起参与。
            // 只用一个坐标的话，同一位置的平行线共用同一个键：
            // 比如 x 向线只用 y，那 y=0 那个面上所有 x 向线的键都是 0，
            // 抽样时整面全留（糊成一片）；而另一个面可能整面全丢，一根不剩。
            // 用两个次轴格号之和对 step 取模，每个面上都能均匀抽到。
            lines[i].key = (qq > 1e-9)
                ? (i64)std::llround(a_of[i] / qq) + (i64)std::llround(b_of[i] / qq)
                : -1;
        }

        if (std::getenv("MVW_EDGE_DEBUG")) {
            std::fprintf(stderr, "[edge] lines=%zu q=%.6f/%.6f/%.6f\n",
                         lines.size(), q[0], q[1], q[2]);
        }

        struct SortItem {
            u32 idx;
            u32 axis;
            f64 a, b;
        };
        std::vector<SortItem> order(lines.size());
        for (size_t i = 0; i < lines.size(); ++i) {
            SortItem it;
            it.idx = (u32)i;
            it.axis = lines[i].axis;
            it.a = a_of[i];
            it.b = b_of[i];
            order[i] = it;
        }
        std::sort(order.begin(), order.end(),
                  [](const SortItem& x, const SortItem& y) {
                      if (x.axis != y.axis) return x.axis < y.axis;
                      if (x.a != y.a) return x.a < y.a;
                      return x.b < y.b;
                  });

        std::vector<u32> new_pool;
        new_pool.reserve(pool.size());
        std::vector<EdgePolyline> new_lines;
        new_lines.reserve(lines.size());
        for (size_t i = 0; i < order.size(); ++i) {
            EdgePolyline L = lines[order[i].idx];
            const u32 old_begin = L.begin;
            L.begin = (u32)new_pool.size();
            new_pool.insert(new_pool.end(),
                            pool.begin() + old_begin,
                            pool.begin() + old_begin + L.count);
            new_lines.push_back(L);
        }
        pool.swap(new_pool);
        lines.swap(new_lines);
    }

    return kOk;
}

Status bake_edge_lod(const std::vector<u32>& pool,
                     const std::vector<EdgePolyline>& lines,
                     u32 level, std::vector<u32>& indices) {
    indices.clear();
    if (pool.empty() || lines.empty()) return kOk;
    if (level > 8) level = 8;
    const u32 step = 1u << level;

    // 预分配：L0 全部线段，高级别按 level 折算
    u64 est = 0;
    for (size_t i = 0; i < lines.size(); i += step) est += (u64)lines[i].count;
    indices.reserve((size_t)(est * 2));

    for (size_t li = 0; li < lines.size(); ++li) {
        const EdgePolyline& L = lines[li];
        if (L.count < 2) continue;

        // 线间抽：有坐标键就按坐标取模（相邻块结论一致），否则退回按下标
        if (step > 1) {
            if (L.key >= 0) {
                i64 m = L.key % (i64)step;
                if (m < 0) m += (i64)step;
                if (m != 0) continue;
            } else if ((li % step) != 0) {
                continue;
            }
        }

        const u32* p = &pool[(size_t)L.begin];
        const u32 n = L.count;
        u32 i0 = 0;
        while (i0 + 1 < n) {
            u32 i1 = i0 + step;
            if (i1 >= n - 1) i1 = n - 1;
            indices.push_back(p[i0]);
            indices.push_back(p[i1]);
            i0 = i1;
        }
    }
    return kOk;
}

} // namespace mvw