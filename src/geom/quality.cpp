// 单元质量指标实现
//
// 计算口径：
//   volume    : 面表三角化后，对每个三角形求「原点 + 三角形」的四面体有符号
//               体积，全部求和再取绝对值。三角形朝向先按单元质心统一成朝外，
//               因为各单元类型的面表绕序并不一致（比如六面体的底面与侧面
//               方向相反），不统一的话单元一旦离开原点，体积就会算错。
//               多面体（PolyFaceTopology 给了面环）走同一套散度公式，只是面
//               表来自文件而不是模板。
//   aspect    : 六面体按 x/y/z 三组对边分别求平均边长，取 max/min；
//               其它类型取全部边长的 max/min。边长都是 3D 距离。
//               单元体积为 0（节点共面）时写 0。
//   skew      : 只对六面体定义。6 个四边形面各取 4 个内角的最大值，
//               (max_angle - 90°) / 90° 就是该面的畸变度，6 个面取最大。
//   jacobian  : 只对六面体定义。8 个角点各用「本点到三个相邻角点」的向量
//               做行列式，除以三条边长乘积归一化，取 8 个值里的最小值。
//               负值表示单元翻转，查坏网格时这一项最有用。
//
// 规则：严格 C++11，不抛异常，不用 std::filesystem / std::optional。
#include "meshview/quality.h"

#include <cmath>
#include <cstdlib>
#include <limits>
#include <new>

namespace mvw {

CellQualityFlags::CellQualityFlags()
    : volume(true), aspect(true), skew(true), jacobian(true) {}

PolyFaceTopology::PolyFaceTopology()
    : cell_face_offsets(0), cell_face_ids(0), face_offsets(0), face_verts(0) {}

PolyFaceTopology::PolyFaceTopology(const std::vector<u32>* coff,
                                   const std::vector<u32>* cfid,
                                   const std::vector<u32>* foff,
                                   const std::vector<u32>* fverts)
    : cell_face_offsets(coff), cell_face_ids(cfid),
      face_offsets(foff), face_verts(fverts) {}

u32 quality_max_cells() {
    const char* e = std::getenv("MVW_QUALITY_MAX_CELLS");
    if (!e || !e[0]) return kQualityMaxCells;
    char* end = 0;
    const unsigned long long v = std::strtoull(e, &end, 10);
    if (end == e || (end && *end != '\0') || v == 0) return kQualityMaxCells;
    if (v > 0xFFFFFFFFull) return 0xFFFFFFFFu;
    return (u32)v;
}

namespace {

// 判零阈值。只用来挡除零，不做几何尺度判断（网格单位可能是毫米也可能是米）。
const f64 kTiny = 1e-200;
const f64 kHalfPi = 1.5707963267948966;

// 一个多边形面：nv 个顶点，v 是单元内局部节点号（CGNS 顺序）
struct FaceDef {
    u8 nv;
    u8 v[4];
};

// 六面体：底面、顶面、四个侧面
const FaceDef kHexa8Faces[6] = {
    { 4, { 0, 1, 2, 3 } }, { 4, { 4, 5, 6, 7 } },
    { 4, { 0, 1, 5, 4 } }, { 4, { 1, 2, 6, 5 } },
    { 4, { 2, 3, 7, 6 } }, { 4, { 3, 0, 4, 7 } }
};

// 四面体：四个三角形面。绕序本身不一致，靠质心统一朝向
const FaceDef kTetra4Faces[4] = {
    { 3, { 0, 1, 2, 0 } }, { 3, { 0, 1, 3, 0 } },
    { 3, { 1, 2, 3, 0 } }, { 3, { 0, 2, 3, 0 } }
};

// 金字塔：四边形底面 + 四个三角形侧面
const FaceDef kPyra5Faces[5] = {
    { 4, { 0, 1, 2, 3 } },
    { 3, { 0, 1, 4, 0 } }, { 3, { 1, 2, 4, 0 } },
    { 3, { 2, 3, 4, 0 } }, { 3, { 3, 0, 4, 0 } }
};

// 三棱柱：两个三角形端面 + 三个四边形侧面
const FaceDef kPenta6Faces[5] = {
    { 3, { 0, 1, 2, 0 } }, { 3, { 3, 4, 5, 0 } },
    { 4, { 0, 1, 4, 3 } }, { 4, { 1, 2, 5, 4 } },
    { 4, { 2, 0, 3, 5 } }
};

// 六面体三组对边（x/y/z 向），组内 4 条边取平均。
// 节点按 CGNS 顺序（底面 0-1-2-3 绕一圈，顶面 4-5-6-7 对应），
// 所以底/顶四边形上的邻边是 (0,1)(1,2)(2,3)(3,0)，对边分组要按这个来：
// 不能写成 0-2 / 1-3，那是四边形的对角线，单位立方体上会多出 √2 的长度。
const u8 kHexaEdges[3][4][2] = {
    { { 0, 1 }, { 2, 3 }, { 4, 5 }, { 6, 7 } },   // x 向
    { { 1, 2 }, { 3, 0 }, { 5, 6 }, { 7, 4 } },   // y 向
    { { 0, 4 }, { 1, 5 }, { 2, 6 }, { 3, 7 } }    // z 向
};

const u8 kTetra4Edges[6][2] = {
    { 0, 1 }, { 1, 2 }, { 2, 0 }, { 0, 3 }, { 1, 3 }, { 2, 3 }
};

const u8 kPyra5Edges[8][2] = {
    { 0, 1 }, { 1, 2 }, { 2, 3 }, { 3, 0 },
    { 0, 4 }, { 1, 4 }, { 2, 4 }, { 3, 4 }
};

const u8 kPenta6Edges[9][2] = {
    { 0, 1 }, { 1, 2 }, { 2, 0 }, { 3, 4 }, { 4, 5 },
    { 5, 3 }, { 0, 3 }, { 1, 4 }, { 2, 5 }
};

// 六面体 8 个角点的三个相邻角点。这个顺序不是随手写的：
// 单位立方体上它使三个边向量的行列式为正，否则规则单元也会得到负雅可比。
const u8 kHexaCornerNb[8][3] = {
    { 1, 3, 4 }, { 2, 0, 5 }, { 3, 1, 6 }, { 0, 2, 7 },
    { 5, 0, 7 }, { 1, 4, 6 }, { 2, 5, 7 }, { 4, 3, 6 }
};

inline f64 dist3(const f64* a, const f64* b) {
    const f64 dx = a[0] - b[0];
    const f64 dy = a[1] - b[1];
    const f64 dz = a[2] - b[2];
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

// 用三角形面表求体积：每个面按扇形拆三角形，逐三角形累加四面体有符号体积。
// 三角形法向与「质心 → 三角形重心」同向时算正，这样各类型面表绕序不一致
// 也不会互相抵消。
f64 cell_volume(const f64* p, const FaceDef* faces, u32 nface, u32 npe) {
    f64 cx = 0.0, cy = 0.0, cz = 0.0;
    for (u32 i = 0; i < npe; ++i) {
        cx += p[(size_t)i * 3 + 0];
        cy += p[(size_t)i * 3 + 1];
        cz += p[(size_t)i * 3 + 2];
    }
    const f64 inv_n = (npe > 0) ? 1.0 / (f64)npe : 0.0;
    cx *= inv_n; cy *= inv_n; cz *= inv_n;

    f64 sum = 0.0;
    for (u32 f = 0; f < nface; ++f) {
        const FaceDef& fd = faces[f];
        if (fd.nv < 3) continue;
        const f64* a = p + (size_t)fd.v[0] * 3;
        for (u32 k = 1; k + 1 < (u32)fd.nv; ++k) {
            const f64* b = p + (size_t)fd.v[k] * 3;
            const f64* c = p + (size_t)fd.v[k + 1] * 3;
            // 6V = a · (b × c)
            f64 det = a[0] * (b[1] * c[2] - b[2] * c[1])
                    + a[1] * (b[2] * c[0] - b[0] * c[2])
                    + a[2] * (b[0] * c[1] - b[1] * c[0]);
            // 法向 (b-a) × (c-a)
            const f64 ux = b[0] - a[0], uy = b[1] - a[1], uz = b[2] - a[2];
            const f64 vx = c[0] - a[0], vy = c[1] - a[1], vz = c[2] - a[2];
            const f64 nx = uy * vz - uz * vy;
            const f64 ny = uz * vx - ux * vz;
            const f64 nz = ux * vy - uy * vx;
            const f64 mx = (a[0] + b[0] + c[0]) * (1.0 / 3.0) - cx;
            const f64 my = (a[1] + b[1] + c[1]) * (1.0 / 3.0) - cy;
            const f64 mz = (a[2] + b[2] + c[2]) * (1.0 / 3.0) - cz;
            if (nx * mx + ny * my + nz * mz < 0.0) det = -det;
            sum += det;
        }
    }
    return std::fabs(sum) / 6.0;
}

// 多面体体积：面表来自文件（PolyFaceTopology），不是模板。
// 逐面环以首顶点为扇心三角化，按散度定理累加 a·(b×c)，取 |Σ|/6。
// 朝向同样按「面质心相对单元质心」统一成朝外：文件里的面环可能从相邻单元
// 抄来（法向指向本单元内部），不统一的话相邻面会互相抵消。
// 三角形面退化成普通四面体体积，和模板路径同一套公式、同一数量级。
f64 poly_cell_volume(const std::vector<u32>& cell_nodes, size_t b, u32 npe,
                     const u32* face_ids, u32 nface,
                     const std::vector<u32>& face_offsets,
                     const std::vector<u32>& face_verts,
                     const std::vector<f64>& points) {
    f64 cx = 0.0, cy = 0.0, cz = 0.0;
    for (u32 i = 0; i < npe; ++i) {
        const size_t g = (size_t)cell_nodes[b + (size_t)i] * 3;
        cx += points[g + 0];
        cy += points[g + 1];
        cz += points[g + 2];
    }
    const f64 inv_n = (npe > 0) ? 1.0 / (f64)npe : 0.0;
    cx *= inv_n; cy *= inv_n; cz *= inv_n;

    f64 sum = 0.0;
    for (u32 f = 0; f < nface; ++f) {
        const size_t fb = (size_t)face_offsets[(size_t)face_ids[f]];
        const size_t fe = (size_t)face_offsets[(size_t)face_ids[f] + 1];
        if (fe < fb + 3) continue;
        const f64* a = points.data() + (size_t)face_verts[fb] * 3;
        for (size_t k = fb + 1; k + 1 < fe; ++k) {
            const f64* b = points.data() + (size_t)face_verts[k] * 3;
            const f64* c = points.data() + (size_t)face_verts[k + 1] * 3;
            f64 det = a[0] * (b[1] * c[2] - b[2] * c[1])
                    + a[1] * (b[2] * c[0] - b[0] * c[2])
                    + a[2] * (b[0] * c[1] - b[1] * c[0]);
            const f64 ux = b[0] - a[0], uy = b[1] - a[1], uz = b[2] - a[2];
            const f64 vx = c[0] - a[0], vy = c[1] - a[1], vz = c[2] - a[2];
            const f64 nx = uy * vz - uz * vy;
            const f64 ny = uz * vx - ux * vz;
            const f64 nz = ux * vy - uy * vx;
            const f64 mx = (a[0] + b[0] + c[0]) * (1.0 / 3.0) - cx;
            const f64 my = (a[1] + b[1] + c[1]) * (1.0 / 3.0) - cy;
            const f64 mz = (a[2] + b[2] + c[2]) * (1.0 / 3.0) - cz;
            if (nx * mx + ny * my + nz * mz < 0.0) det = -det;
            sum += det;
        }
    }
    return std::fabs(sum) / 6.0;
}

// 面环表的整体校验。越界/长度不符一律 kCorrupt，不做部分计算——半套拓扑
// 算出来的体积没有意义，而且会把越界访问藏起来。
Status validate_poly_topology(const PolyFaceTopology* poly, size_t ncell, u64 nnode) {
    if (!poly->cell_face_offsets || !poly->cell_face_ids ||
        !poly->face_offsets || !poly->face_verts) return kCorrupt;
    const std::vector<u32>& co = *poly->cell_face_offsets;
    const std::vector<u32>& ci = *poly->cell_face_ids;
    const std::vector<u32>& fo = *poly->face_offsets;
    const std::vector<u32>& fv = *poly->face_verts;
    if (co.size() != ncell + 1) return kCorrupt;
    if (fo.size() < 2) return kCorrupt;
    if ((u64)co[ncell] > (u64)ci.size()) return kCorrupt;
    if ((u64)fo[fo.size() - 1] > (u64)fv.size()) return kCorrupt;
    for (size_t i = 0; i < ncell; ++i)
        if (co[i + 1] < co[i]) return kCorrupt;
    for (size_t i = 0; i + 1 < fo.size(); ++i)
        if (fo[i + 1] < fo[i]) return kCorrupt;
    const u32 nface = (u32)(fo.size() - 1);
    for (size_t i = 0; i < ci.size(); ++i)
        if (ci[i] >= nface) return kCorrupt;
    for (size_t i = 0; i < fv.size(); ++i)
        if ((u64)fv[i] >= nnode) return kCorrupt;
    return kOk;
}

// max/min 形式的比值，min 归零时返回 0（退化单元）
f64 ratio_safe(f64 mn, f64 mx) {
    if (mn <= kTiny) return 0.0;
    return mx / mn;
}

f64 hexa_aspect(const f64* p) {
    f64 avg[3];
    for (int g = 0; g < 3; ++g) {
        f64 s = 0.0;
        for (int e = 0; e < 4; ++e) {
            s += dist3(p + (size_t)kHexaEdges[g][e][0] * 3,
                       p + (size_t)kHexaEdges[g][e][1] * 3);
        }
        avg[g] = s * 0.25;
    }
    f64 mn = avg[0], mx = avg[0];
    for (int g = 1; g < 3; ++g) {
        if (avg[g] < mn) mn = avg[g];
        if (avg[g] > mx) mx = avg[g];
    }
    return ratio_safe(mn, mx);
}

f64 edge_aspect(const f64* p, const u8 (*edges)[2], u32 nedge) {
    if (nedge == 0) return 0.0;
    f64 mn = dist3(p + (size_t)edges[0][0] * 3, p + (size_t)edges[0][1] * 3);
    f64 mx = mn;
    for (u32 e = 1; e < nedge; ++e) {
        const f64 d = dist3(p + (size_t)edges[e][0] * 3,
                            p + (size_t)edges[e][1] * 3);
        if (d < mn) mn = d;
        if (d > mx) mx = d;
    }
    return ratio_safe(mn, mx);
}

// 四边形面在某个顶点的内角（u、v 是一条边的两个端点）
f64 quad_angle(const f64* b, const f64* u, const f64* v) {
    const f64 ax = u[0] - b[0], ay = u[1] - b[1], az = u[2] - b[2];
    const f64 bx = v[0] - b[0], by = v[1] - b[1], bz = v[2] - b[2];
    const f64 la = std::sqrt(ax * ax + ay * ay + az * az);
    const f64 lb = std::sqrt(bx * bx + by * by + bz * bz);
    if (la <= kTiny || lb <= kTiny) return 0.0;
    f64 cs = (ax * bx + ay * by + az * bz) / (la * lb);
    if (cs < -1.0) cs = -1.0;
    if (cs > 1.0) cs = 1.0;
    return std::acos(cs);
}

f64 hexa_skew(const f64* p) {
    f64 worst = 0.0;
    for (u32 f = 0; f < 6; ++f) {
        const FaceDef& fd = kHexa8Faces[f];
        if (fd.nv != 4) continue;
        f64 max_ang = 0.0;
        for (u32 i = 0; i < 4; ++i) {
            const f64* b = p + (size_t)fd.v[i] * 3;
            const f64* u = p + (size_t)fd.v[(i + 3) & 3] * 3;
            const f64* v = p + (size_t)fd.v[(i + 1) & 3] * 3;
            const f64 ang = quad_angle(b, u, v);
            if (ang > max_ang) max_ang = ang;
        }
        const f64 dev = (max_ang - kHalfPi) / kHalfPi;
        if (dev > worst) worst = dev;
    }
    return worst;
}

f64 hexa_jacobian(const f64* p) {
    f64 mn = 0.0;
    bool first = true;
    for (u32 c = 0; c < 8; ++c) {
        const f64* o = p + (size_t)c * 3;
        f64 e[3][3];
        f64 len[3];
        bool ok = true;
        for (int k = 0; k < 3; ++k) {
            const f64* q = p + (size_t)kHexaCornerNb[c][k] * 3;
            e[k][0] = q[0] - o[0];
            e[k][1] = q[1] - o[1];
            e[k][2] = q[2] - o[2];
            len[k] = std::sqrt(e[k][0] * e[k][0] + e[k][1] * e[k][1] +
                               e[k][2] * e[k][2]);
            if (len[k] <= kTiny) ok = false;
        }
        // 三边退化成一点时给 0：既不是正常单元，也不至于除零
        f64 j = 0.0;
        if (ok) {
            j = (e[0][0] * (e[1][1] * e[2][2] - e[1][2] * e[2][1])
               + e[0][1] * (e[1][2] * e[2][0] - e[1][0] * e[2][2])
               + e[0][2] * (e[1][0] * e[2][1] - e[1][1] * e[2][0]))
                / (len[0] * len[1] * len[2]);
        }
        if (first || j < mn) { mn = j; first = false; }
    }
    return first ? 0.0 : mn;
}

// 单个单元的四项指标。p 是 8*3 的角点坐标（CGNS 局部顺序，前 npe 个有效）。
// 显式单元表与结构化索引空间两条路径都走这里，保证公式只有一份、数值一致。
// 返回 false 表示 npe 不受支持（四项保持 0）。
struct CellMetrics {
    f64 volume;
    f64 aspect;
    f64 skew;
    f64 jacobian;
};

bool cell_metrics(const f64* p, u32 npe, const CellQualityFlags& flags,
                  CellMetrics& m) {
    m.volume = 0.0;
    m.aspect = 0.0;
    m.skew = 0.0;
    m.jacobian = 0.0;

    const FaceDef* faces = 0;
    u32 nface = 0;
    switch (npe) {
        case 4: faces = kTetra4Faces; nface = 4; break;
        case 5: faces = kPyra5Faces;  nface = 5; break;
        case 6: faces = kPenta6Faces; nface = 5; break;
        case 8: faces = kHexa8Faces;  nface = 6; break;
        default: return false;    // 其它节点数：四项都保持 0
    }

    const f64 vol = (flags.volume || flags.aspect)
                    ? cell_volume(p, faces, nface, npe) : 0.0;
    if (flags.volume) m.volume = vol;

    if (flags.aspect) {
        // 体积为 0 说明这组节点共面（2D Zone 的四边形伪单元就是这个形态，
        // 4 个节点在 CSR 里和四面体长得一模一样）。平面单元的「棱长」里
        // 还混着一条对角线，算出来的长宽比没有物理意义，直接给 0。
        f64 a = 0.0;
        if (vol > 0.0) {
            if (npe == 8)      a = hexa_aspect(p);
            else if (npe == 4) a = edge_aspect(p, kTetra4Edges, 6);
            else if (npe == 5) a = edge_aspect(p, kPyra5Edges, 8);
            else               a = edge_aspect(p, kPenta6Edges, 9);
        }
        m.aspect = a;
    }
    // 畸变与雅可比只对六面体有定义，其它类型写 0
    if (flags.skew)     m.skew     = (npe == 8) ? hexa_skew(p) : 0.0;
    if (flags.jacobian) m.jacobian = (npe == 8) ? hexa_jacobian(p) : 0.0;
    return true;
}

} // namespace

Status compute_cell_quality(const std::vector<u32>& cell_offsets,
                            const std::vector<u32>& cell_nodes,
                            const std::vector<f64>& points,
                            const CellQualityFlags& flags,
                            const PolyFaceTopology* poly,
                            CellQuality& out) {
    if (cell_offsets.size() < 2) return kInvalidArg;
    if (points.size() % 3 != 0) return kInvalidArg;

    const size_t ncell = cell_offsets.size() - 1;
    const u64 nnode = (u64)(points.size() / 3);
    if ((u64)cell_offsets[ncell] > (u64)cell_nodes.size()) return kCorrupt;
    for (size_t i = 0; i < ncell; ++i)
        if (cell_offsets[i + 1] < cell_offsets[i]) return kCorrupt;
    if (poly) {
        const Status ps = validate_poly_topology(poly, ncell, nnode);
        if (ps != kOk) return ps;
    }

    // 输出数组一律先铺 0：不适用、类型不认识、退化，全都落到 0，
    // 保证调用方拿到的每个元素都写过。
    try {
        if (flags.volume)   out.volume.assign(ncell, 0.0f);   else out.volume.clear();
        if (flags.aspect)   out.aspect.assign(ncell, 0.0f);   else out.aspect.clear();
        if (flags.skew)     out.skew.assign(ncell, 0.0f);     else out.skew.clear();
        if (flags.jacobian) out.jacobian.assign(ncell, 0.0f); else out.jacobian.clear();
    } catch (const std::bad_alloc&) {
        return kOutOfMemory;
    }
    if (ncell == 0) return kOk;

    for (size_t c = 0; c < ncell; ++c) {
        const u32 b = cell_offsets[c];
        const u32 e = cell_offsets[c + 1];
        const u32 npe = e - b;
        const bool known = (npe == 4 || npe == 5 || npe == 6 || npe == 8);
        // 多面体的面区间。没有拓扑、或这个单元没有面（体单元段）时为空。
        const u32 poly_b = poly ? (*poly->cell_face_offsets)[c] : 0;
        const u32 poly_e = poly ? (*poly->cell_face_offsets)[c + 1] : 0;
        const u32 poly_nf = (poly_e > poly_b) ? (poly_e - poly_b) : 0;
        // 两项都没有：不认识的节点数、也没有面环 → 四项保持 0
        if (!known && poly_nf == 0) continue;

        // 模板路径只需要前 8 个节点；多面体路径要用全部节点算质心。
        f64 p[8 * 3];
        bool ok = true;
        for (u32 k = 0; k < npe && k < 8; ++k) {
            const u64 g = (u64)cell_nodes[(size_t)b + k];
            if (g >= nnode) { ok = false; break; }
            p[(size_t)k * 3 + 0] = points[(size_t)g * 3 + 0];
            p[(size_t)k * 3 + 1] = points[(size_t)g * 3 + 1];
            p[(size_t)k * 3 + 2] = points[(size_t)g * 3 + 2];
        }
        if (known && !ok) return kCorrupt;
        if (!known) {
            // 多面体：节点号要全部检查，越界直接报错而不是悄悄算个错体积
            for (u32 k = 0; k < npe; ++k)
                if ((u64)cell_nodes[(size_t)b + k] >= nnode) return kCorrupt;
        }

        CellMetrics m;
        const bool templated = known && cell_metrics(p, npe, flags, m);
        if (!templated) {
            // 非模板节点数：长宽比/畸变/雅可比不适用，保持 0
            m.volume = 0.0; m.aspect = 0.0; m.skew = 0.0; m.jacobian = 0.0;
        }
        if (poly_nf > 0 && flags.volume) {
            // 有面环就以它为准：多面体只有这条路能算；4/5/6/8 节点的单元
            // （比如 NFACE 写出来的六面体）也用它，避免节点顺序不是模板顺序
            // 时算出一个错值。
            m.volume = poly_cell_volume(cell_nodes, (size_t)b, npe,
                                        &(*poly->cell_face_ids)[poly_b], poly_nf,
                                        *poly->face_offsets, *poly->face_verts,
                                        points);
        }
        if (flags.volume)   out.volume[c]   = (f32)m.volume;
        if (flags.aspect)   out.aspect[c]   = (f32)m.aspect;
        if (flags.skew)     out.skew[c]     = (f32)m.skew;
        if (flags.jacobian) out.jacobian[c] = (f32)m.jacobian;
    }
    return kOk;
}

Status compute_structured_quality(u32 nx, u32 ny, u32 nz,
                                  const f64* points, u32 stride,
                                  const CellQualityFlags& flags,
                                  CellQuality& out) {
    // 节点维是单元数 + 1，先挡掉 u32 上限（否则 ni/nj 会回绕）
    if (nx == 0xFFFFFFFFu || ny == 0xFFFFFFFFu || nz == 0xFFFFFFFFu) return kInvalidArg;

    const u64 max64 = std::numeric_limits<u64>::max();
    const u32 dims[3] = { nx, ny, nz };
    u64 ncell64 = 1;
    for (int a = 0; a < 3; ++a) {
        if (dims[a] == 0) { ncell64 = 0; break; }
        if (ncell64 > max64 / dims[a]) return kInvalidArg;
        ncell64 *= dims[a];
    }
    if (ncell64 > (u64)std::numeric_limits<size_t>::max()) return kInvalidArg;
    if (ncell64 > 0 && (!points || stride < 3)) return kInvalidArg;

    const size_t ncell = (size_t)ncell64;
    try {
        if (flags.volume)   out.volume.assign(ncell, 0.0f);   else out.volume.clear();
        if (flags.aspect)   out.aspect.assign(ncell, 0.0f);   else out.aspect.clear();
        if (flags.skew)     out.skew.assign(ncell, 0.0f);     else out.skew.clear();
        if (flags.jacobian) out.jacobian.assign(ncell, 0.0f); else out.jacobian.clear();
    } catch (const std::bad_alloc&) {
        return kOutOfMemory;
    }
    if (ncell == 0) return kOk;

    const u64 ni = (u64)nx + 1;
    const u64 nj = (u64)ny + 1;
    for (u32 k = 0; k < nz; ++k) {
        for (u32 j = 0; j < ny; ++j) {
            for (u32 i = 0; i < nx; ++i) {
                const size_t c = ((size_t)k * ny + j) * nx + i;
                const u64 l0 = ((u64)k * nj + j) * ni + i;
                // 与 app/viewer_widget.cpp 的结构化分支完全一致（那里 nx/ny 是节点数）
                const u64 li[8] = {
                    l0, l0 + 1, l0 + 1 + ni, l0 + ni,
                    l0 + ni * nj, l0 + 1 + ni * nj,
                    l0 + 1 + ni + ni * nj, l0 + ni + ni * nj
                };
                f64 p[8 * 3];
                for (u32 q = 0; q < 8; ++q) {
                    const f64* src = points + (size_t)li[q] * stride;
                    p[(size_t)q * 3 + 0] = src[0];
                    p[(size_t)q * 3 + 1] = src[1];
                    p[(size_t)q * 3 + 2] = src[2];
                }

                CellMetrics m;
                if (!cell_metrics(p, 8, flags, m)) continue;
                if (flags.volume)   out.volume[c]   = (f32)m.volume;
                if (flags.aspect)   out.aspect[c]   = (f32)m.aspect;
                if (flags.skew)     out.skew[c]     = (f32)m.skew;
                if (flags.jacobian) out.jacobian[c] = (f32)m.jacobian;
            }
        }
    }
    return kOk;
}

} // namespace mvw
