// 块内 BVH（基于单元中心点）与批量统计的 BVH 部分
#include "meshview/bvh.h"

#include <algorithm>
#include <cmath>
#include <new>

namespace mvw {

Ray::Ray() : origin(), dir(0, 0, 1) {}
Ray::Ray(const Vec3d& o, const Vec3d& d) : origin(o), dir(d) {}

RayHit::RayHit() : index(0), t(0) {}

CellBVH::CellBVH() : root_(0) {}

namespace {
inline Vec3d ctr(const f64* c, u64 id) {
    return Vec3d(c[id * 3 + 0], c[id * 3 + 1], c[id * 3 + 2]);
}
} // namespace

Status CellBVH::build(const f64* centers, const std::vector<u64>& ids) {
    if (!centers || ids.empty()) return kInvalidArg;

    nodes_.clear();
    ids_ = ids;               // 局部副本，构建时会被重排
    root_ = 0;

    const u64 n = (u64)ids_.size();

    struct Task {
        u32  parent;
        u32  is_right;
        u64  begin;
        u64  end;
        u32  self;
        u32  box_ok;
        BBox3d box;
    };

    std::vector<Task> stack;
    try {
        nodes_.reserve((size_t)(2 * n + 1));
        stack.reserve(64);
    } catch (const std::bad_alloc&) {
        return kOutOfMemory;
    }

    Task t0;
    t0.parent = 0xFFFFFFFFu;
    t0.is_right = 0;
    t0.begin = 0;
    t0.end = n;
    t0.self = 0xFFFFFFFFu;
    t0.box_ok = 0;
    stack.push_back(t0);

    // 迭代构建：孩子创建时回填父节点的 left/right
    while (!stack.empty()) {
        Task t = stack.back();
        stack.pop_back();

        const u32 ni = (u32)nodes_.size();
        {
            Node node;
            node.left = 0;
            node.right = 0;
            node.count = 0;
            nodes_.push_back(node);
        }
        if (t.parent != 0xFFFFFFFFu) {
            if (t.is_right) nodes_[t.parent].right = ni;
            else            nodes_[t.parent].left  = ni;
        }

        // 包围盒
        BBox3d box;
        for (u64 i = t.begin; i < t.end; ++i) box.expand(ctr(centers, ids_[i]));
        nodes_[ni].box = box;

        const u64 cnt = t.end - t.begin;
        if (cnt <= 8) {
            nodes_[ni].left  = (u32)t.begin;
            nodes_[ni].count = (u32)cnt;
            continue;
        }

        // 沿最长轴按中位切
        const Vec3d ex = box.extent();
        int axis = 0;
        if (ex.y > ex.x) axis = 1;
        if ((axis == 0 ? ex.x : ex.y) < ex.z) axis = 2;

        u64 mid = t.begin + cnt / 2;
        f64* base = const_cast<f64*>(centers);   // 只读使用，nth_element 需要非 const 迭代器
        std::nth_element(ids_.begin() + (ptrdiff_t)t.begin,
                         ids_.begin() + (ptrdiff_t)mid,
                         ids_.begin() + (ptrdiff_t)t.end,
                         [base, axis](u64 a, u64 b) {
                             const f64 va = base[a * 3 + axis];
                             const f64 vb = base[b * 3 + axis];
                             return va < vb;
                         });

        // 先右后左压栈，左子树先被创建，节点顺序稳定
        Task rt;
        rt.parent = ni; rt.is_right = 1; rt.begin = mid; rt.end = t.end;
        rt.self = 0xFFFFFFFFu; rt.box_ok = 0;
        stack.push_back(rt);

        Task lt;
        lt.parent = ni; lt.is_right = 0; lt.begin = t.begin; lt.end = mid;
        lt.self = 0xFFFFFFFFu; lt.box_ok = 0;
        stack.push_back(lt);
    }

    root_ = 0;
    return kOk;
}

bool CellBVH::raycast(const f64* centers, const Ray& r, RayHit& out) const {
    if (nodes_.empty() || !centers) return false;

    f64 best_t = 1e300;
    u64 best_id = 0;
    bool found = false;

    std::vector<u32> stack;
    stack.push_back(root_);

    while (!stack.empty()) {
        const u32 ni = stack.back();
        stack.pop_back();
        const Node& nd = nodes_[ni];

        // slab 求交
        f64 tmin = -1e300, tmax = 1e300;
        const f64* o = &r.origin.x;
        const f64* d = &r.dir.x;
        bool miss = false;
        for (int k = 0; k < 3; ++k) {
            const f64 mn = (k == 0 ? nd.box.mn.x : (k == 1 ? nd.box.mn.y : nd.box.mn.z));
            const f64 mx = (k == 0 ? nd.box.mx.x : (k == 1 ? nd.box.mx.y : nd.box.mx.z));
            if (std::fabs(d[k]) < 1e-12) {
                if (o[k] < mn || o[k] > mx) { miss = true; break; }
            } else {
                f64 t1 = (mn - o[k]) / d[k];
                f64 t2 = (mx - o[k]) / d[k];
                if (t1 > t2) { f64 tt = t1; t1 = t2; t2 = tt; }
                if (t1 > tmin) tmin = t1;
                if (t2 < tmax) tmax = t2;
                if (tmin > tmax) { miss = true; break; }
            }
        }
        if (miss || tmin > best_t) continue;

        if (nd.count > 0) {
            for (u32 i = 0; i < nd.count; ++i) {
                const u64 id = ids_[(size_t)nd.left + i];
                const Vec3d p = ctr(centers, id);
                const f64 dx = p.x - r.origin.x;
                const f64 dy = p.y - r.origin.y;
                const f64 dz = p.z - r.origin.z;
                const f64 dd = r.dir.x * r.dir.x + r.dir.y * r.dir.y + r.dir.z * r.dir.z;
                if (dd < 1e-20) continue;
                const f64 t = (dx * r.dir.x + dy * r.dir.y + dz * r.dir.z) / dd;
                // 只接受投影落在正方向、且距离中心足够近（以叶节点盒尺度计）
                if (t < 0 || t > best_t) continue;
                const f64 px = r.origin.x + r.dir.x * t;
                const f64 py = r.origin.y + r.dir.y * t;
                const f64 pz = r.origin.z + r.dir.z * t;
                const f64 ex = nd.box.extent().x * 0.5 + 1e-9;
                const f64 ey = nd.box.extent().y * 0.5 + 1e-9;
                const f64 ez = nd.box.extent().z * 0.5 + 1e-9;
                if (std::fabs(px - p.x) <= ex && std::fabs(py - p.y) <= ey && std::fabs(pz - p.z) <= ez) {
                    best_t = t;
                    best_id = id;
                    found = true;
                }
            }
        } else {
            stack.push_back(nd.left);
            stack.push_back(nd.right);
        }
    }

    if (!found) return false;
    out.index = best_id;
    out.t = best_t;
    return true;
}

void CellBVH::query_box(const f64* centers, const BBox3d& box, std::vector<u64>& out) const {
    if (nodes_.empty() || !centers) return;

    std::vector<u32> stack;
    stack.push_back(root_);

    while (!stack.empty()) {
        const u32 ni = stack.back();
        stack.pop_back();
        const Node& nd = nodes_[ni];
        if (!nd.box.intersects(box)) continue;

        if (nd.count > 0) {
            for (u32 i = 0; i < nd.count; ++i) {
                const u64 id = ids_[(size_t)nd.left + i];
                const Vec3d p = ctr(centers, id);
                if (p.x >= box.mn.x && p.x <= box.mx.x &&
                    p.y >= box.mn.y && p.y <= box.mx.y &&
                    p.z >= box.mn.z && p.z <= box.mx.z) {
                    out.push_back(id);
                }
            }
        } else {
            stack.push_back(nd.left);
            stack.push_back(nd.right);
        }
    }
}

// ---------------------------------------------------------------------------
// 三角形 BVH
// ---------------------------------------------------------------------------
TriHit::TriHit() : tri(0), t(0), u(0), v(0) {}

TriBVH::TriBVH() : root_(0) {}

Status TriBVH::build(const f64* verts, const u32* tris, u64 tri_count) {
    if (!verts || !tris || tri_count == 0) return kInvalidArg;

    nodes_.clear();
    tris_.clear();
    root_ = 0;

    try {
        tris_.resize((size_t)tri_count);
    } catch (const std::bad_alloc&) {
        return kOutOfMemory;
    }
    for (u64 i = 0; i < tri_count; ++i) tris_[(size_t)i] = (u32)i;

    // 三角形重心
    std::vector<f64> cen;
    try {
        cen.resize((size_t)tri_count * 3);
    } catch (const std::bad_alloc&) {
        return kOutOfMemory;
    }
    for (u64 i = 0; i < tri_count; ++i) {
        const u32* t = &tris[i * 3];
        f64 x = 0, y = 0, z = 0;
        for (int k = 0; k < 3; ++k) {
            x += verts[t[k] * 3 + 0];
            y += verts[t[k] * 3 + 1];
            z += verts[t[k] * 3 + 2];
        }
        cen[(size_t)i * 3 + 0] = x / 3.0;
        cen[(size_t)i * 3 + 1] = y / 3.0;
        cen[(size_t)i * 3 + 2] = z / 3.0;
    }

    struct Task { u32 parent; u32 is_right; u64 begin; u64 end; };
    std::vector<Task> stack;
    try {
        nodes_.reserve((size_t)(2 * tri_count + 1));
        stack.reserve(64);
    } catch (const std::bad_alloc&) {
        return kOutOfMemory;
    }

    Task t0; t0.parent = 0xFFFFFFFFu; t0.is_right = 0; t0.begin = 0; t0.end = tri_count;
    stack.push_back(t0);

    while (!stack.empty()) {
        Task t = stack.back();
        stack.pop_back();

        const u32 ni = (u32)nodes_.size();
        {
            TNode n;
            n.left = n.right = n.begin = n.count = 0;
            nodes_.push_back(n);
        }
        if (t.parent != 0xFFFFFFFFu) {
            if (t.is_right) nodes_[t.parent].right = ni;
            else            nodes_[t.parent].left  = ni;
        }

        // 节点盒
        BBox3d box;
        for (u64 i = t.begin; i < t.end; ++i) {
            const u32 ti = tris_[(size_t)i];
            const u32* tr = &tris[ti * 3];
            for (int k = 0; k < 3; ++k)
                box.expand(Vec3d(verts[tr[k] * 3 + 0], verts[tr[k] * 3 + 1], verts[tr[k] * 3 + 2]));
        }
        nodes_[ni].box = box;

        const u64 cnt = t.end - t.begin;
        if (cnt <= 4) {
            nodes_[ni].begin = (u32)t.begin;
            nodes_[ni].count = (u32)cnt;
            continue;
        }

        const Vec3d ex = box.extent();
        int axis = 0;
        if (ex.y > ex.x) axis = 1;
        if ((axis == 0 ? ex.x : ex.y) < ex.z) axis = 2;

        const u64 mid = t.begin + cnt / 2;
        f64* cbase = cen.data();
        std::nth_element(tris_.begin() + (ptrdiff_t)t.begin,
                         tris_.begin() + (ptrdiff_t)mid,
                         tris_.begin() + (ptrdiff_t)t.end,
                         [cbase, axis](u32 a, u32 b) {
                             return cbase[a * 3 + axis] < cbase[b * 3 + axis];
                         });

        Task rt; rt.parent = ni; rt.is_right = 1; rt.begin = mid; rt.end = t.end;
        stack.push_back(rt);
        Task lt; lt.parent = ni; lt.is_right = 0; lt.begin = t.begin; lt.end = mid;
        stack.push_back(lt);
    }

    root_ = 0;
    return kOk;
}

bool TriBVH::raycast(const f64* verts, const u32* tris, const Ray& r, TriHit& out) const {
    if (nodes_.empty() || !verts || !tris) return false;

    f64 best = 1e300;
    u64 best_tri = 0;
    f64 best_u = 0, best_v = 0;
    bool found = false;

    std::vector<u32> stack;
    stack.push_back(root_);

    const f64 ox = r.origin.x, oy = r.origin.y, oz = r.origin.z;
    const f64 dx = r.dir.x, dy = r.dir.y, dz = r.dir.z;

    while (!stack.empty()) {
        const u32 ni = stack.back();
        stack.pop_back();
        const TNode& nd = nodes_[ni];

        f64 tmin = -1e300, tmax = 1e300;
        bool miss = false;
        const f64 o[3] = { ox, oy, oz };
        const f64 d3[3] = { dx, dy, dz };
        const f64 mn3[3] = { nd.box.mn.x, nd.box.mn.y, nd.box.mn.z };
        const f64 mx3[3] = { nd.box.mx.x, nd.box.mx.y, nd.box.mx.z };
        for (int k = 0; k < 3; ++k) {
            if (std::fabs(d3[k]) < 1e-12) {
                if (o[k] < mn3[k] || o[k] > mx3[k]) { miss = true; break; }
            } else {
                f64 t1 = (mn3[k] - o[k]) / d3[k];
                f64 t2 = (mx3[k] - o[k]) / d3[k];
                if (t1 > t2) { f64 tt = t1; t1 = t2; t2 = tt; }
                if (t1 > tmin) tmin = t1;
                if (t2 < tmax) tmax = t2;
                if (tmin > tmax) { miss = true; break; }
            }
        }
        if (miss || tmin > best) continue;

        if (nd.count > 0) {
            for (u32 i = 0; i < nd.count; ++i) {
                const u32 ti = tris_[(size_t)nd.begin + i];
                const u32* tr = &tris[ti * 3];
                const f64* v0 = &verts[tr[0] * 3];
                const f64* v1 = &verts[tr[1] * 3];
                const f64* v2 = &verts[tr[2] * 3];

                const f64 e1x = v1[0] - v0[0], e1y = v1[1] - v0[1], e1z = v1[2] - v0[2];
                const f64 e2x = v2[0] - v0[0], e2y = v2[1] - v0[1], e2z = v2[2] - v0[2];

                const f64 px = dy * e2z - dz * e2y;
                const f64 py = dz * e2x - dx * e2z;
                const f64 pz = dx * e2y - dy * e2x;
                const f64 det = e1x * px + e1y * py + e1z * pz;
                if (std::fabs(det) < 1e-12) continue;
                const f64 inv = 1.0 / det;

                const f64 tx = ox - v0[0], ty = oy - v0[1], tz = oz - v0[2];
                const f64 u = (tx * px + ty * py + tz * pz) * inv;
                if (u < 0.0 || u > 1.0) continue;

                const f64 qx = ty * e1z - tz * e1y;
                const f64 qy = tz * e1x - tx * e1z;
                const f64 qz = tx * e1y - ty * e1x;
                const f64 v = (dx * qx + dy * qy + dz * qz) * inv;
                if (v < 0.0 || u + v > 1.0) continue;

                const f64 tt = (e2x * qx + e2y * qy + e2z * qz) * inv;
                if (tt <= 1e-9 || tt >= best) continue;

                best = tt;
                best_tri = ti;
                best_u = u;
                best_v = v;
                found = true;
            }
        } else {
            stack.push_back(nd.left);
            stack.push_back(nd.right);
        }
    }

    if (!found) return false;
    out.tri = best_tri;
    out.t = best;
    out.u = best_u;
    out.v = best_v;
    return true;
}

} // namespace mvw