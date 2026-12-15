#include "meshview/import_cgns.h"
#include "meshview/hdf5_lite.h"
#include "meshview/pack_format.h"   // GridType（打包时给 header 的网格类型提示）

#include <cmath>
#include <cstdio>
#include <cstring>
#include <algorithm>
#include <unordered_map>

namespace mvw {

CgnsReadOptions::CgnsReadOptions() : verbose(true), derive_boundary(true) {}

// CGNS 连接是 1 基，合法范围 1..npt；0、负数和越界统一落到 0。
// 这里曾写成 (u64)v >= npt，把合法的最后一个节点 npt 错杀成 0，
// 连带 v == 0 时 v-1 下溢。非 static：单测直接覆盖边界值。
u32 cgns_node_index(i64 v, u64 npt) {
    return (v >= 1 && (u64)v <= npt) ? (u32)(v - 1) : 0u;
}

void CgnsMesh::clear() {
    zone_name.clear();
    zone_type.clear();
    points.clear();
    cell_offsets.clear();
    cell_nodes.clear();
    cell_centers.clear();
    cell_face_offsets.clear();
    cell_face_ids.clear();
    poly_face_offsets.clear();
    poly_face_verts.clear();
    face_offsets.clear();
    face_verts.clear();
    face_owner.clear();
    face_bc.clear();
    bc_names.clear();
    node_scalar_name.clear();
    node_scalar.clear();
    scalar_raw.clear();
    fields.clear();
    structured = false;
    cell_dim[0] = cell_dim[1] = cell_dim[2] = 0;
    scalar_min = 0.0;
    scalar_max = 1.0;
    for (int i = 0; i < 3; ++i) { dim[i] = 0; grid_origin[i] = 0.0; }
    grid_cell = 0.0;
    uniform = false;
}

namespace {

// ---- 单元类型 → 面划分 ----
// 每个面的顶点数固定不超过 4（四面体 3、六面体 4、金字塔 1 四 4 三、三棱柱 2 三 3 四）
struct CellFaces {
    int  nfaces;
    int  nv[6];          // 每面的顶点数
    int  idx[6][4];      // 每面的局部节点号（0 基）
};

const CellFaces kHexaFaces = {
    6,
    { 4, 4, 4, 4, 4, 4 },
    { {0,1,2,3}, {4,5,6,7}, {0,1,5,4}, {1,2,6,5}, {2,3,7,6}, {3,0,4,7} }
};
const CellFaces kTetraFaces = {
    4,
    { 3, 3, 3, 3, 0, 0 },
    { {0,1,2}, {0,1,3}, {0,2,3}, {1,2,3}, {0,0,0,0}, {0,0,0,0} }
};
const CellFaces kPyraFaces = {
    5,
    { 4, 3, 3, 3, 3, 0 },
    { {0,1,2,3}, {0,1,4}, {1,2,4}, {2,3,4}, {3,0,4}, {0,0,0,0} }
};
const CellFaces kPentaFaces = {
    5,
    { 3, 3, 4, 4, 4, 0 },
    { {0,1,2}, {3,4,5}, {0,1,4,3}, {1,2,5,4}, {2,0,3,5}, {0,0,0,0} }
};

// 按元素类型与每单元节点数决定这是体单元还是面单元
bool is_volume(int etype, u32 npe) {
    if (etype == kCgTetra4 || etype == kCgPyra5 || etype == kCgPenta6 ||
        etype == kCgHexa8 || etype == kCgHexa20) return true;
    if (etype == kCgTri3 || etype == kCgQuad4) return false;
    // 类型不可信时（3.0.0 那批把 HEXA_8 写成 18）按节点数兜底
    return (npe == 5 || npe == 6 || npe == 8);
}

int volume_npe(int etype, u32 npe) {
    if (etype == kCgHexa20) return 8;      // 二十节点六面体只用角点
    if (etype == kCgTetra4) return 4;
    if (etype == kCgPyra5)  return 5;
    if (etype == kCgPenta6) return 6;
    if (etype == kCgHexa8)  return 8;
    if (npe == 4 || npe == 5 || npe == 6 || npe == 8) return (int)npe;
    return 0;
}

const CellFaces* faces_of(int npe) {
    switch (npe) {
    case 8: return &kHexaFaces;
    case 4: return &kTetraFaces;
    case 5: return &kPyraFaces;
    case 6: return &kPentaFaces;
    default: return 0;
    }
}

// 面键：把顶点排序后做 64 位散列，冲突时再比真实节点
inline u64 face_hash(const u32* v, int n) {
    u32 s[4];
    for (int i = 0; i < n; ++i) s[i] = v[i];
    std::sort(s, s + n);
    u64 h = 1469598103934665603ull;
    for (int i = 0; i < n; ++i) {
        h ^= (u64)s[i];
        h *= 1099511628211ull;
    }
    h ^= (u64)n;
    h *= 1099511628211ull;
    return h;
}

struct FaceEnt {
    u32 cell;
    int nv;
    u32 v[4];
};

// 读一个「可能直接是数据集、也可能是带 data 子数据集」的组。
// 两次尝试都失败时，把更具体的原因（非 NotFound）报上去，
// 否则 chunked 存储会被掩盖成“找不到”。
Status read_data_i64(const h5::File& f, const char* path, std::vector<i64>& out) {
    const Status s1 = f.read_i64(path, out);
    if (s1 == kOk) return kOk;
    std::string p(path);
    p += "/ data";
    const Status s2 = f.read_i64(p.c_str(), out);
    if (s2 == kOk) return kOk;
    return (s1 != kNotFound) ? s1 : s2;
}

Status read_data_f64(const h5::File& f, const char* path, std::vector<f64>& out) {
    const Status s1 = f.read_f64(path, out);
    if (s1 == kOk) return kOk;
    std::string p(path);
    p += "/ data";
    const Status s2 = f.read_f64(p.c_str(), out);
    if (s2 == kOk) return kOk;
    return (s1 != kNotFound) ? s1 : s2;
}

bool ends_with(const std::string& s, const char* suffix) {
    const size_t n = std::strlen(suffix);
    return s.size() >= n && s.compare(s.size() - n, n, suffix) == 0;
}

} // namespace

// ---------------------------------------------------------------------------
// FlowSolution：把里面每个标量数组都读出来。
// 关联方式按长度判定：等于节点数是节点场，等于单元数是单元场。
// 真实 CFD 解多数是 CellCenter，这条以前被“只取节点场”直接丢掉了。
// 节点场里优先 Pressure 额外烘一份归一化值到顶点，作为默认云图。
// ---------------------------------------------------------------------------
static void read_flow_fields(const h5::File& f, const std::string& zroot,
                             u64 npt, u64 ncell, CgnsMesh& out) {
    std::vector<std::string> zone_kids;
    h5::ObjRef zref;
    if (!f.find(zroot.c_str(), zref)) return;
    if (f.children(zref, zone_kids) != kOk) return;

    for (size_t zi = 0; zi < zone_kids.size(); ++zi) {
        if (zone_kids[zi].compare(0, 12, "FlowSolution") != 0) continue;
        const std::string fs = zroot + "/" + zone_kids[zi];
        std::vector<std::string> kids;
        h5::ObjRef fsref;
        if (!f.find(fs.c_str(), fsref)) continue;
        if (f.children(fsref, kids) != kOk) continue;

        // 数据集顺序不定，Pressure 排前面：默认云图优先用它
        for (size_t i = 1; i < kids.size(); ++i) {
            if (kids[i].find("Pressure") != std::string::npos) {
                std::swap(kids[0], kids[i]);
                break;
            }
        }

        for (size_t i = 0; i < kids.size(); ++i) {
            std::vector<f64> vals;
            const std::string p = fs + "/" + kids[i];
            if (read_data_f64(f, p.c_str(), vals) != kOk) continue;
            u32 assoc = 0xFFFFFFFFu;
            if (vals.size() == (size_t)npt)      assoc = kAssocNode;
            else if (vals.size() == (size_t)ncell) assoc = kAssocCell;
            else continue;                       // 维度对不上（比如单元-节点混合场），不猜

            bool dup = false;
            for (size_t k = 0; k < out.fields.size(); ++k) {
                if (out.fields[k].name == kids[i] && out.fields[k].assoc == assoc) {
                    dup = true;
                    break;
                }
            }
            if (dup) continue;

            CgnsField fld;
            fld.name = kids[i];
            fld.assoc = assoc;
            fld.values.resize(vals.size());
            for (size_t k = 0; k < vals.size(); ++k) fld.values[k] = (f32)vals[k];
            out.fields.push_back(fld);
        }
    }

    // 默认顶点标量：第一个节点场（Pressure 已在 kids 里排到前面）
    for (size_t i = 0; i < out.fields.size(); ++i) {
        const CgnsField& fld = out.fields[i];
        if (fld.assoc != kAssocNode || fld.values.empty()) continue;
        f64 lo = fld.values[0], hi = fld.values[0];
        for (size_t k = 1; k < fld.values.size(); ++k) {
            if (fld.values[k] < lo) lo = fld.values[k];
            if (fld.values[k] > hi) hi = fld.values[k];
        }
        const f64 span = (hi > lo) ? (hi - lo) : 1.0;
        out.node_scalar.resize(fld.values.size());
        out.scalar_raw.assign(fld.values.begin(), fld.values.end());
        for (size_t k = 0; k < fld.values.size(); ++k)
            out.node_scalar[k] = (f32)(((f64)fld.values[k] - lo) / span);
        out.node_scalar_name = fld.name;
        out.scalar_min = lo;
        out.scalar_max = hi;
        break;
    }
}

// ---------------------------------------------------------------------------
// 2D 结构化 Zone：VertexSize 只有两个分量。CGNS 里这种 Zone 是一张面网格，
// 每个 (i,j) 方格就是一个四边形单元。这里把它接成「每个四边形一个伪单元」，
// 后面合并/打包/云图/拾取全部复用同一条通路；体积类能力（切片、体内查询）不适用。
// ---------------------------------------------------------------------------
static Status read_structured_2d(const h5::File& f, const std::string& zroot,
                                 const std::vector<i64>& zdata, CgnsMesh& out) {
    const u64 ni = (u64)zdata[0];
    const u64 nj = (u64)zdata[1];
    if (ni < 2 || nj < 2) {
        log_error("2D 结构化 Zone 的 VertexSize=[%llu,%llu] 退化",
                  (unsigned long long)ni, (unsigned long long)nj);
        return kUnsupported;
    }
    const u64 npt = ni * nj;

    const char* ax[3] = { "CoordinateX", "CoordinateY", "CoordinateZ" };
    std::vector<f64> c[3];
    for (int a = 0; a < 3; ++a) {
        const std::string p = zroot + "/GridCoordinates/" + ax[a];
        const Status s = read_data_f64(f, p.c_str(), c[a]);
        if (s != kOk) {
            log_error("读不到 %s: %s", ax[a], status_name(s));
            return s;
        }
        if (c[a].size() != (size_t)npt) {
            log_error("%s 有 %llu 个值，按 VertexSize 应为 %llu（带 Rind 的暂不支持）",
                      ax[a], (unsigned long long)c[a].size(), (unsigned long long)npt);
            return kUnsupported;
        }
    }
    out.points.resize((size_t)npt * 3);
    for (u64 v = 0; v < npt; ++v) {
        out.points[(size_t)v * 3 + 0] = c[0][(size_t)v];
        out.points[(size_t)v * 3 + 1] = c[1][(size_t)v];
        out.points[(size_t)v * 3 + 2] = c[2][(size_t)v];
    }

    const u32 ncx = (u32)(ni - 1);
    const u32 ncy = (u32)(nj - 1);
    const u64 ncells = (u64)ncx * ncy;

    // 单元：每个方格 4 个节点
    out.cell_offsets.reserve((size_t)ncells + 1);
    out.cell_nodes.reserve((size_t)ncells * 4);
    out.cell_centers.resize((size_t)ncells * 3, 0.0);
    out.cell_offsets.push_back(0);
    u64 ci = 0;
    for (u32 j = 0; j < ncy; ++j)
        for (u32 i = 0; i < ncx; ++i, ++ci) {
            const u32 n0 = (u32)((u64)j * ni + i);
            const u32 v[4] = { n0, n0 + 1, n0 + 1 + (u32)ni, n0 + (u32)ni };
            f64 sx = 0, sy = 0, sz = 0;
            for (int q = 0; q < 4; ++q) {
                out.cell_nodes.push_back(v[q]);
                sx += out.points[(size_t)v[q] * 3 + 0];
                sy += out.points[(size_t)v[q] * 3 + 1];
                sz += out.points[(size_t)v[q] * 3 + 2];
            }
            out.cell_offsets.push_back((u32)out.cell_nodes.size());
            out.cell_centers[(size_t)ci * 3 + 0] = sx * 0.25;
            out.cell_centers[(size_t)ci * 3 + 1] = sy * 0.25;
            out.cell_centers[(size_t)ci * 3 + 2] = sz * 0.25;
        }

    // 边界面：整张面网格，每个单元一张四边形
    out.bc_names.push_back("surface");
    out.face_offsets.push_back(0);
    for (u64 c2 = 0; c2 < ncells; ++c2) {
        for (int q = 0; q < 4; ++q)
            out.face_verts.push_back(out.cell_nodes[(size_t)c2 * 4 + (size_t)q]);
        out.face_offsets.push_back((u32)out.face_verts.size());
        out.face_owner.push_back((u32)c2);
        out.face_bc.push_back(0);
    }

    // 2D 没有体单元排布，不能当均匀体网格切片
    out.dim[0] = out.dim[1] = out.dim[2] = 0;
    out.grid_cell = 0.0;
    out.uniform = false;
    out.structured = false;

    read_flow_fields(f, zroot, npt, ncells, out);
    return kOk;
}

// ---------------------------------------------------------------------------
// 结构化 Zone。CGNS 里结构化 Zone 的 data 是 VertexSize（节点数，不是单元数）：
// 单元数 = VertexSize - 1，节点号 = (k*nj + j)*ni + i（i 最快）。这与
// gen_grid 造出来的索引空间完全一致，所以后面的合并/打包/云图/拾取都能直接复用。
//
// 文件里没有单元与内部面，这两样只能自己造：
//   单元 = 8 节点六面体，局部节点顺序沿用 kHexaFaces；
//   内部面不存，只造六个侧面上的四边形（owner 就是邻接的那个单元）。
// ---------------------------------------------------------------------------
static Status read_structured_zone(const h5::File& f, const std::string& zroot,
                                   const std::vector<i64>& zdata, CgnsMesh& out) {
    if (zdata.size() < 3) {
        log_error("结构化 Zone 的 VertexSize 只有 %d 项（2D 暂不支持）", (int)zdata.size());
        return kUnsupported;
    }
    const u64 ni = (u64)zdata[0], nj = (u64)zdata[1], nk = (u64)zdata[2];
    if (ni < 2 || nj < 2 || nk < 2) {
        log_error("结构化 Zone VertexSize=[%llu,%llu,%llu] 退化（2D 或单层暂不支持）",
                  (unsigned long long)ni, (unsigned long long)nj, (unsigned long long)nk);
        return kUnsupported;
    }
    const u64 npt = ni * nj * nk;

    // ---- 坐标（CGNS 存成 (nk,nj,ni)，拍平后 i 最快）----
    {
        const char* ax[3] = { "CoordinateX", "CoordinateY", "CoordinateZ" };
        std::vector<f64> c[3];
        for (int a = 0; a < 3; ++a) {
            const std::string p = zroot + "/GridCoordinates/" + ax[a];
            const Status s = read_data_f64(f, p.c_str(), c[a]);
            if (s != kOk) {
                log_error("读不到 %s: %s", ax[a], status_name(s));
                return s;
            }
            if (c[a].size() != (size_t)npt) {
                log_error("%s 有 %llu 个值，按 VertexSize 应为 %llu（带 Rind 的暂不支持）",
                          ax[a], (unsigned long long)c[a].size(),
                          (unsigned long long)npt);
                return kUnsupported;
            }
        }
        out.points.resize((size_t)npt * 3);
        for (u64 v = 0; v < npt; ++v) {
            out.points[(size_t)v * 3 + 0] = c[0][(size_t)v];
            out.points[(size_t)v * 3 + 1] = c[1][(size_t)v];
            out.points[(size_t)v * 3 + 2] = c[2][(size_t)v];
        }
    }

    const u64 ncx = ni - 1, ncy = nj - 1, ncz = nk - 1;
    const u64 ncells = ncx * ncy * ncz;
    (void)ncells;
    const u64 stride_x = 1, stride_y = ni, stride_z = ni * nj;

    // ---- 单元表：v11 起不再实体化 ----
    // 结构化网格的连接与单元号都是索引空间的算术结果，打包器按索引区间分块、
    // 按需生成即可。1 亿节点时 cell_nodes 是 3.2 GB，这一步必须先省掉。
    out.structured = true;
    out.cell_dim[0] = (u32)ncx;
    out.cell_dim[1] = (u32)ncy;
    out.cell_dim[2] = (u32)ncz;

    // ---- 六个侧面的边界面 ----
    // 面的编号与 kHexaFaces 的六面体面顺序一致：
    //   0 k-  1 k+  2 j-  3 i+  4 j+  5 i-
    {
        static const char* side_name[6] = { "k-min", "k-max", "j-min",
                                            "i-max", "j-max", "i-min" };
        for (int s = 0; s < 6; ++s) out.bc_names.push_back(side_name[s]);
        out.face_offsets.push_back(0);

        for (u64 k = 0; k < ncz; ++k)
            for (u64 j = 0; j < ncy; ++j)
                for (u64 i = 0; i < ncx; ++i) {
                    const u64 n0 = (k * nj + j) * ni + i;
                    u64 v[8];
                    v[0] = n0;
                    v[1] = n0 + stride_x;
                    v[2] = n0 + stride_x + stride_y;
                    v[3] = n0 + stride_y;
                    v[4] = n0 + stride_z;
                    v[5] = n0 + stride_x + stride_z;
                    v[6] = n0 + stride_x + stride_y + stride_z;
                    v[7] = n0 + stride_y + stride_z;
                    const u32 cell = (u32)((k * ncy + j) * ncx + i);
                    for (int fi = 0; fi < 6; ++fi) {
                        bool on = false;
                        if (fi == 0)      on = (k == 0);
                        else if (fi == 1) on = (k + 1 == ncz);
                        else if (fi == 2) on = (j == 0);
                        else if (fi == 3) on = (i + 1 == ncx);
                        else if (fi == 4) on = (j + 1 == ncy);
                        else              on = (i == 0);
                        if (!on) continue;
                        const int* idx = kHexaFaces.idx[fi];
                        for (int q = 0; q < 4; ++q)
                            out.face_verts.push_back((u32)v[idx[q]]);
                        out.face_offsets.push_back((u32)out.face_verts.size());
                        out.face_owner.push_back(cell);
                        out.face_bc.push_back((u32)fi);
                    }
                }
    }

    // ---- 单元中心：v11 起不再物化 ----
    // 均匀格用 origin + 索引算术，弯曲格由打包器在索引区间内按 8 个角点现算。
    // 1 亿单元的中心数组是 2.4 GB，不能先铺出来。

    // ---- 是均匀轴对齐格吗 ----
    // header 里只有一个标量 grid_cell，所以三向间距必须相等；有扰动就不填，
    // 宁可让轴对齐切片用不了，也不拿错的原点去生成切片几何。
    out.dim[0] = (u32)ncx;
    out.dim[1] = (u32)ncy;
    out.dim[2] = (u32)ncz;
    {
        const f64 dx = out.points[3 + 0] - out.points[0];
        const f64 dy = out.points[(size_t)ni * 3 + 1] - out.points[1];
        const f64 dz = out.points[(size_t)(ni * nj) * 3 + 2] - out.points[2];
        const f64 eps = 1e-9 * (std::fabs(dx) + std::fabs(dy) + std::fabs(dz)) + 1e-12;
        bool ok = (dx > 0.0 && dy > 0.0 && dz > 0.0 &&
                   std::fabs(dx - dy) <= eps && std::fabs(dx - dz) <= eps);
        const f64 ox = out.points[0], oy = out.points[1], oz = out.points[2];
        for (u64 k = 0; ok && k < nk; ++k)
            for (u64 j = 0; ok && j < nj; ++j)
                for (u64 i = 0; ok && i < ni; ++i) {
                    const size_t v = (size_t)((k * nj + j) * ni + i) * 3;
                    if (std::fabs(out.points[v + 0] - (ox + (f64)i * dx)) > eps ||
                        std::fabs(out.points[v + 1] - (oy + (f64)j * dy)) > eps ||
                        std::fabs(out.points[v + 2] - (oz + (f64)k * dz)) > eps)
                        ok = false;
                }
        out.uniform = ok;
        if (ok) {
            out.grid_cell = dx;
            out.grid_origin[0] = ox;
            out.grid_origin[1] = oy;
            out.grid_origin[2] = oz;
        }
    }

    return kOk;
}

// ---------------------------------------------------------------------------
// 读单个 Zone。多 Zone 时外层循环调用它，再把结果拼起来。
// ---------------------------------------------------------------------------
static Status read_cgns_zone(const h5::File& f, const std::string& base_name,
                             const std::string& zone_name,
                             CgnsMesh& out, const CgnsReadOptions& opt) {
    out.clear();
    Status st = kOk;
    out.zone_name = zone_name;
    const std::string zroot = base_name + "/" + zone_name;

    // ---- ZoneType ----
    {
        std::string zt;
        std::string p = zroot + "/ZoneType";
        if (f.read_str(p.c_str(), zt) != kOk) {
            p += "/ data";
            f.read_str(p.c_str(), zt);
        }
        // 有些文件把它存成 int8 数组，这里按字符处理
        if (zt.empty()) {
            std::vector<i64> codes;
            if (read_data_i64(f, (zroot + "/ZoneType").c_str(), codes) == kOk && !codes.empty()) {
                for (size_t i = 0; i < codes.size(); ++i)
                    if (codes[i] > 0 && codes[i] < 128) zt.push_back((char)codes[i]);
            }
        }
        out.zone_type = zt;
    }
    out.zone_type.erase(0, out.zone_type.find_first_not_of(" \0") == std::string::npos
                            ? out.zone_type.size() : out.zone_type.find_first_not_of(" \0"));
    while (!out.zone_type.empty() &&
           (out.zone_type[out.zone_type.size() - 1] == '\0' ||
            out.zone_type[out.zone_type.size() - 1] == ' '))
        out.zone_type.erase(out.zone_type.size() - 1);

    // ---- Zone 尺寸 ----
    // 结构化是 VertexSize 三元组（节点数），非结构是 [节点数, 单元数, 边界顶点数]，
    // 两者都是 3 个数，只能靠 ZoneType 区分，不能看长度猜。
    std::vector<i64> zdata;
    st = read_data_i64(f, (zroot + "/ data").c_str(), zdata);
    if (st != kOk) {
        log_error("读不到 Zone 尺寸: %s", status_name(st));
        return st;                      // chunked 等不支持的情况把真实原因传上去
    }
    if (zdata.size() < 2) {
        log_error("Zone 尺寸字段不完整");
        return kCorrupt;
    }

    // ---- 结构化 Zone：展开成 i 最快的索引空间，走与非结构同一条打包通路 ----
    if (out.zone_type == "Structured") {
        // 2D：VertexSize 只有两个分量，整张 Zone 是一张面网格
        if (zdata.size() == 2) {
            const Status s2 = read_structured_2d(f, zroot, zdata, out);
            if (s2 != kOk) return s2;
            if (opt.verbose) {
                log_info("CGNS: zone=%s type=Structured2D nodes=%llu cells=%llu faces=%llu",
                         out.zone_name.c_str(),
                         (unsigned long long)out.node_count(),
                         (unsigned long long)out.cell_count(),
                         (unsigned long long)out.face_count());
            }
            return kOk;
        }
        const Status ss = read_structured_zone(f, zroot, zdata, out);
        if (ss != kOk) return ss;
        read_flow_fields(f, zroot, out.node_count(), out.cell_count(), out);
        if (opt.verbose) {
            log_info("CGNS: zone=%s type=Structured dim=%ux%ux%u nodes=%llu cells=%llu faces=%llu uniform=%d",
                     out.zone_name.c_str(), out.dim[0], out.dim[1], out.dim[2],
                     (unsigned long long)out.node_count(),
                     (unsigned long long)out.cell_count(),
                     (unsigned long long)out.face_count(),
                     out.uniform ? 1 : 0);
        }
        return kOk;
    }
    if (!out.zone_type.empty() && out.zone_type != "Unstructured") {
        log_error("暂不支持 %s Zone（只做结构/非结构体网格）", out.zone_type.c_str());
        return kUnsupported;
    }

    // ---- 坐标 ----
    {
        std::vector<f64> cx, cy, cz;
        const char* ax[3] = { "CoordinateX", "CoordinateY", "CoordinateZ" };
        std::vector<f64>* dst[3] = { &cx, &cy, &cz };
        for (int a = 0; a < 3; ++a) {
            std::string p = zroot + "/GridCoordinates/" + ax[a];
            st = read_data_f64(f, p.c_str(), *dst[a]);
            if (st != kOk) {
                log_error("读不到 %s: %s", ax[a], status_name(st));
                return st;
            }
        }
        const size_t n = cx.size();
        if (cy.size() != n || cz.size() != n || n == 0) {
            log_error("三个坐标数组长度不一致");
            return kCorrupt;
        }
        out.points.resize(n * 3);
        for (size_t i = 0; i < n; ++i) {
            out.points[i * 3 + 0] = cx[i];
            out.points[i * 3 + 1] = cy[i];
            out.points[i * 3 + 2] = cz[i];
        }
    }
    const u64 npt = out.node_count();

    // ---- 遍历 Zone 下所有 Element 段 ----
    std::vector<std::string> zkids;
    {
        h5::ObjRef zo;
        if (!f.find(zroot.c_str(), zo)) return kCorrupt;
        st = f.children(zo, zkids);
        if (st != kOk) return st;
    }

    // 体单元与面单元分开收集
    struct Sec {
        u32  etype;
        u64  count;
        u32  npe;
        std::string name;
        std::vector<u32> conn;   // 原始连接（节点号 0 基）
    };
    std::vector<Sec> vol_secs, bnd_secs;

    // 多面体：NGON_n 给面（逐面节点数不等），NFACE_n 给单元（逐单元的面号表）。
    // 段里的元素号是全局的（ElementRange），所以还要记住每段的起点。
    struct PolyFaceSec {
        std::string name;
        i64 elem_base;                 // ElementRange 起点
        std::vector<u32> off;          // 面数 + 1
        std::vector<u32> verts;
        std::vector<u32> parent1, parent2;   // ParentElements（0 基，0xFFFFFFFF 空）
        bool has_parents;
        PolyFaceSec() : elem_base(1), has_parents(false) {}
    };
    struct PolyCellSec {
        std::string name;
        std::vector<u32> off;          // 单元数 + 1，指向 face_ref
        std::vector<i64> face_ref;     // 面号（1 基，可带负号表示法向相反）
    };
    std::vector<PolyFaceSec> ngon_secs;
    std::vector<PolyCellSec> nface_secs;

    for (size_t i = 0; i < zkids.size(); ++i) {
        const std::string sec = zroot + "/" + zkids[i];
        h5::ObjRef so;
        if (!f.find(sec.c_str(), so)) continue;
        if (!f.has((sec + "/ElementConnectivity").c_str())) continue;

        std::vector<i64> head, conn;
        if (read_data_i64(f, (sec + "/ data").c_str(), head) != kOk || head.size() < 2) continue;
        if (read_data_i64(f, (sec + "/ElementConnectivity/ data").c_str(), conn) != kOk) {
            if (read_data_i64(f, (sec + "/ElementConnectivity").c_str(), conn) != kOk) continue;
        }
        if (conn.empty()) continue;

        u64 count = 0;
        i64 range_lo = 1;
        std::vector<i64> rng;
        if (read_data_i64(f, (sec + "/ElementRange/ data").c_str(), rng) == kOk &&
            rng.size() >= 2 && rng[1] >= rng[0]) {
            count = (u64)(rng[1] - rng[0] + 1);
            range_lo = rng[0];
        }
        if (count == 0) {                  // 没有 ElementRange 就按 ElementSize
            count = (head[1] > 0) ? (u64)head[1] : 0;
        }
        if (count == 0) continue;

        const u32 etype = (u32)head[0];

        // ---- 多面体的面段：节点数逐面不同，只能按 ElementStartOffset 切 ----
        if (etype == kCgNgon || etype == kCgNface) {
            std::vector<i64> soff;
            if (read_data_i64(f, (sec + "/ElementStartOffset/ data").c_str(), soff) != kOk ||
                soff.size() < (size_t)count + 1) {
                log_error("%s: %s 缺 ElementStartOffset，逐元素长度无法确定",
                          zkids[i].c_str(), etype == kCgNgon ? "NGON_n" : "NFACE_n");
                return kUnsupported;
            }
            bool shape_ok = true;
            for (u64 e = 0; e < count; ++e) {
                const i64 a = soff[(size_t)e], b = soff[(size_t)e + 1];
                if (a < 0 || b < a || (u64)b > conn.size()) { shape_ok = false; break; }
            }
            if (!shape_ok) {
                log_error("%s: ElementStartOffset 越界（与实际连通性长度不符）", zkids[i].c_str());
                return kCorrupt;
            }

            if (etype == kCgNgon) {
                PolyFaceSec ps;
                ps.name = zkids[i];
                ps.elem_base = range_lo;
                ps.off.push_back(0);
                for (u64 e = 0; e < count; ++e) {
                    for (i64 k = soff[(size_t)e]; k < soff[(size_t)e + 1]; ++k) {
                        const i64 v = conn[(size_t)k];
                        ps.verts.push_back(cgns_node_index(v, npt));
                    }
                    ps.off.push_back((u32)ps.verts.size());
                }
                std::vector<i64> pe;
                if (read_data_i64(f, (sec + "/ParentElements/ data").c_str(), pe) == kOk &&
                    pe.size() >= (size_t)count * 2) {
                    ps.has_parents = true;
                    ps.parent1.resize((size_t)count);
                    ps.parent2.resize((size_t)count);
                    for (u64 e = 0; e < count; ++e) {
                        const i64 p1 = pe[(size_t)(e * 2)], p2 = pe[(size_t)(e * 2 + 1)];
                        ps.parent1[(size_t)e] = (p1 >= 1) ? (u32)(p1 - 1) : 0xFFFFFFFFu;
                        ps.parent2[(size_t)e] = (p2 >= 1) ? (u32)(p2 - 1) : 0xFFFFFFFFu;
                    }
                }
                ngon_secs.push_back(ps);
            } else {
                PolyCellSec cs;
                cs.name = zkids[i];
                cs.off.push_back(0);
                for (u64 e = 0; e < count; ++e) {
                    for (i64 k = soff[(size_t)e]; k < soff[(size_t)e + 1]; ++k)
                        cs.face_ref.push_back(conn[(size_t)k]);
                    cs.off.push_back((u32)cs.face_ref.size());
                }
                nface_secs.push_back(cs);
            }
            continue;
        }

        const u32 npe = (u32)((u64)conn.size() / count);
        if (npe == 0) continue;

        Sec s;
        s.etype = etype;
        s.count = count;
        s.npe = npe;
        s.name = zkids[i];
        s.conn.resize(conn.size());
        for (size_t k = 0; k < conn.size(); ++k) {
            // CGNS 是 1 基，合法范围 1..npt（含最后一个节点）
            s.conn[k] = cgns_node_index(conn[k], npt);
        }

        if (is_volume((int)s.etype, npe)) vol_secs.push_back(s);
        else if ((int)s.etype == kCgTri3 || (int)s.etype == kCgQuad4 || npe == 3 || npe == 4)
            bnd_secs.push_back(s);
    }

    if (vol_secs.empty() && nface_secs.empty()) {
        if (!ngon_secs.empty()) {
            log_error("只有 NGON_n 面段，没有 NFACE_n 单元定义：画得出面但算不出单元");
            return kUnsupported;
        }
        log_error("没有体单元段");
        return kCorrupt;
    }

    // ---- 拼单元表 ----
    {
        u64 total = 0;
        for (size_t i = 0; i < vol_secs.size(); ++i) total += vol_secs[i].count;
        out.cell_offsets.reserve((size_t)total + 1);
        out.cell_offsets.push_back(0);
        for (size_t i = 0; i < vol_secs.size(); ++i) {
            const Sec& s = vol_secs[i];
            const int npe = volume_npe((int)s.etype, s.npe);
            if (npe <= 0) continue;
            for (u64 e = 0; e < s.count; ++e) {
                for (int k = 0; k < npe; ++k)
                    out.cell_nodes.push_back(s.conn[(size_t)(e * s.npe + k)]);
                out.cell_offsets.push_back((u32)out.cell_nodes.size());
            }
        }
    }

    // ---- 多面体的面表（NGON_n）：先铺成一张全局面表，面号（1 基）→ 下标 ----
    // 结构：first/nv 指向 gverts 里的一段，bc 是该面所属的段（一个段一个 patch），
    // owner/nref 是归属：nref==1 边界、==2 内部、==0 未知（后面反查）。
    struct GFace {
        u32 first, nv, bc, owner, nref;
    };
    std::vector<GFace> gfaces;
    std::vector<u32> gverts;
    std::unordered_map<i64, u32> gface_of_no;
    if (!ngon_secs.empty()) {
        const u32 bc0 = (u32)out.bc_names.size();
        for (size_t s = 0; s < ngon_secs.size(); ++s) {
            const PolyFaceSec& ps = ngon_secs[s];
            const u64 nf = ps.off.size() - 1;
            for (u64 f = 0; f < nf; ++f) {
                GFace g;
                g.first = (u32)gverts.size();
                g.nv = ps.off[(size_t)f + 1] - ps.off[(size_t)f];
                g.bc = bc0 + (u32)s;
                g.owner = 0xFFFFFFFFu;
                g.nref = 0;
                for (u32 q = ps.off[(size_t)f]; q < ps.off[(size_t)f + 1]; ++q)
                    gverts.push_back(ps.verts[q]);
                // ParentElements 给了就直接用，比事后再反查可靠
                if (ps.has_parents && f < ps.parent1.size()) {
                    g.owner = ps.parent1[(size_t)f];
                    g.nref = (ps.parent2[(size_t)f] == 0xFFFFFFFFu) ? 1u : 2u;
                }
                gfaces.push_back(g);
                gface_of_no[ps.elem_base + (i64)f] = (u32)(gfaces.size() - 1);
            }
            out.bc_names.push_back(ps.name);
        }
    }

    // ---- 多面体单元（NFACE_n）：单元 = 一组面号，归属也从面号引用推 ----
    // 被两个单元引用的面就是内部面，不进边界；只被一个引用的就是边界。
    // 面环拓扑同时留一份：cell_face_offsets/cell_face_ids 指向 poly_face_*，
    // 给质量计算用（NFACE 单元的节点表是“按面拼出来的”，顺序没有几何含义，
    // 只有面环能算体积）。体单元段的单元先占号，它们的区间保持为空。
    const u64 struct_cell_count = out.cell_count();
    if (!nface_secs.empty()) {
        out.cell_face_offsets.assign((size_t)struct_cell_count + 1, 0);
        out.poly_face_offsets.reserve(gfaces.size() + 1);
        for (size_t fi = 0; fi < gfaces.size(); ++fi)
            out.poly_face_offsets.push_back(gfaces[fi].first);
        out.poly_face_offsets.push_back((u32)gverts.size());
        out.poly_face_verts = gverts;

        std::vector<u32> nds;
        std::vector<u32> fl;
        for (size_t s = 0; s < nface_secs.size(); ++s) {
            const PolyCellSec& cs = nface_secs[s];
            const u64 nc = cs.off.size() - 1;
            for (u64 c = 0; c < nc; ++c) {
                nds.clear();
                fl.clear();
                for (u32 r = cs.off[(size_t)c]; r < cs.off[(size_t)c + 1]; ++r) {
                    const i64 no = cs.face_ref[(size_t)r];
                    std::unordered_map<i64, u32>::const_iterator it =
                        gface_of_no.find(no < 0 ? -no : no);
                    if (it == gface_of_no.end()) continue;
                    const u32 fi = it->second;
                    if (std::find(fl.begin(), fl.end(), fi) == fl.end()) fl.push_back(fi);
                    const GFace& g = gfaces[(size_t)fi];
                    for (u32 q = 0; q < g.nv; ++q) {
                        const u32 v = gverts[(size_t)(g.first + q)];
                        // 单元中心按“不重复的节点”平均，重复节点会把中心拉偏
                        if (std::find(nds.begin(), nds.end(), v) == nds.end())
                            nds.push_back(v);
                    }
                }
                if (nds.empty()) continue;
                const u32 cell = (u32)out.cell_count();
                for (size_t q = 0; q < nds.size(); ++q) out.cell_nodes.push_back(nds[q]);
                out.cell_offsets.push_back((u32)out.cell_nodes.size());
                // 面环拓扑：本单元引用的面号（全局 NGON 面号 = gfaces 下标）
                for (size_t q = 0; q < fl.size(); ++q)
                    out.cell_face_ids.push_back(fl[q]);
                out.cell_face_offsets.push_back((u32)out.cell_face_ids.size());
                for (size_t q = 0; q < fl.size(); ++q) {
                    GFace& g = gfaces[(size_t)fl[q]];
                    if (g.owner == 0xFFFFFFFFu) {
                        g.owner = cell;
                        g.nref = 1;                       // 目前只有一个单元引用
                    } else if (g.owner != cell) {
                        g.nref = 2;                       // 两个单元共用 = 内部面
                    }
                }
            }
        }
    }

    const u64 ncell = out.cell_count();
    if (ncell == 0) return kCorrupt;

    // ---- 单元中心 ----
    out.cell_centers.resize((size_t)ncell * 3, 0.0);
    for (u64 c = 0; c < ncell; ++c) {
        const u32 b = out.cell_offsets[(size_t)c];
        const u32 e = out.cell_offsets[(size_t)c + 1];
        f64 sx = 0, sy = 0, sz = 0;
        u32 n = 0;
        for (u32 k = b; k < e; ++k) {
            const u32 v = out.cell_nodes[k];
            if (v >= npt) continue;
            sx += out.points[(size_t)v * 3 + 0];
            sy += out.points[(size_t)v * 3 + 1];
            sz += out.points[(size_t)v * 3 + 2];
            ++n;
        }
        if (n) {
            out.cell_centers[(size_t)c * 3 + 0] = sx / (f64)n;
            out.cell_centers[(size_t)c * 3 + 1] = sy / (f64)n;
            out.cell_centers[(size_t)c * 3 + 2] = sz / (f64)n;
        }
    }

    // ---- 单元面表：用于反查 boundary owner，也用于推导边界 ----
    std::vector<FaceEnt> fents;
    std::unordered_multimap<u64, u32> fmap;
    for (u64 c = 0; c < ncell; ++c) {
        // 多面体单元不参与这张表：它的面是文件直接给的（NGON_n），
        // 而且节点数也能凑成 6/8，按六面体/三棱柱去猜反而会造出假面。
        if (!nface_secs.empty() && c >= struct_cell_count) continue;
        const u32 b = out.cell_offsets[(size_t)c];
        const u32 e = out.cell_offsets[(size_t)c + 1];
        const int npe = (int)(e - b);
        const CellFaces* cf = faces_of(npe);
        if (!cf) continue;
        for (int fi = 0; fi < cf->nfaces; ++fi) {
            const int nv = cf->nv[fi];
            FaceEnt fe;
            fe.cell = (u32)c;
            fe.nv = nv;
            for (int k = 0; k < nv; ++k) fe.v[k] = out.cell_nodes[b + (u32)cf->idx[fi][k]];
            const u64 h = face_hash(fe.v, nv);
            fmap.insert(std::make_pair(h, (u32)fents.size()));
            fents.push_back(fe);
        }
    }

    // 反查某个面的所属单元。cnt_out 返回命中的单元个数（1 = 边界，2 = 内部）。
    // 面表只存得下 4 个节点（结构体单元的面最多 4 边），多边形的面直接不给结果。
    auto find_owner = [&](const u32* v, int nv, u32* cnt_out) -> u32 {
        u32 first = 0xFFFFFFFFu;
        u32 cnt = 0;
        if (nv >= 3 && nv <= 4) {
            const u64 h = face_hash(v, nv);
            u32 s[4];
            for (int i = 0; i < nv; ++i) s[i] = v[i];
            std::sort(s, s + nv);
            auto rg = fmap.equal_range(h);
            for (auto it = rg.first; it != rg.second; ++it) {
                const FaceEnt& fe = fents[it->second];
                if (fe.nv != nv) continue;
                u32 t[4];
                for (int i = 0; i < nv; ++i) t[i] = fe.v[i];
                std::sort(t, t + nv);
                bool same = true;
                for (int i = 0; i < nv; ++i) if (t[i] != s[i]) { same = false; break; }
                if (same) {
                    if (cnt == 0) first = fe.cell;
                    ++cnt;
                }
            }
        }
        if (cnt_out) *cnt_out = cnt;
        return first;
    };

    // ---- 边界面之一：多面体的面（只留只被一个单元引用的）----
    if (!gfaces.empty()) {
        if (out.face_offsets.empty()) out.face_offsets.push_back(0);
        for (size_t fi = 0; fi < gfaces.size(); ++fi) {
            const GFace& g = gfaces[fi];
            u32 owner = g.owner;
            u32 nref = g.nref;
            if (nref == 0) {   // 文件没给归属：靠单元面表反查
                owner = find_owner(&gverts[g.first], (int)g.nv, &nref);
            }
            if (nref != 1) continue;      // 内部面、或查不到归属的面都不进边界
            for (u32 q = 0; q < g.nv; ++q)
                out.face_verts.push_back(gverts[(size_t)(g.first + q)]);
            out.face_offsets.push_back((u32)out.face_verts.size());
            out.face_owner.push_back(owner);
            out.face_bc.push_back(g.bc);
        }
    }

    // ---- 边界面 ----
    if (out.face_offsets.empty()) out.face_offsets.push_back(0);
    if (!bnd_secs.empty()) {
        for (size_t i = 0; i < bnd_secs.size(); ++i) {
            const Sec& s = bnd_secs[i];
            const int nv = (int)s.npe;
            if (nv != 3 && nv != 4) continue;
            const u32 bcid = (u32)out.bc_names.size();
            out.bc_names.push_back(s.name);
            for (u64 e = 0; e < s.count; ++e) {
                u32 v[4];
                for (int k = 0; k < nv; ++k) v[k] = s.conn[(size_t)(e * s.npe + k)];
                for (int k = 0; k < nv; ++k) out.face_verts.push_back(v[k]);
                out.face_offsets.push_back((u32)out.face_verts.size());
                u32 own = find_owner(v, nv, 0);
                out.face_owner.push_back(own);
                out.face_bc.push_back(bcid);
            }
        }
    } else if (opt.derive_boundary && ngon_secs.empty()) {
        // 没有边界面段：面表里出现一次的即为边界
        std::vector<u64> keys;
        keys.reserve(fents.size());
        for (size_t i = 0; i < fents.size(); ++i) keys.push_back(face_hash(fents[i].v, fents[i].nv));
        std::vector<size_t> order(fents.size());
        for (size_t i = 0; i < order.size(); ++i) order[i] = i;
        std::sort(order.begin(), order.end(),
                  [&](size_t a, size_t b) { return keys[a] < keys[b]; });
        for (size_t i = 0; i < order.size();) {
            size_t j = i + 1;
            while (j < order.size() && keys[order[j]] == keys[order[i]]) ++j;
            // 组内按真实顶点再分
            std::vector<size_t> grp;
            for (size_t k = i; k < j; ++k) grp.push_back(order[k]);
            std::vector<u8> used(grp.size(), 0);
            for (size_t a = 0; a < grp.size(); ++a) {
                if (used[a]) continue;
                const FaceEnt& fa = fents[grp[a]];
                u32 sa[4];
                for (int m = 0; m < fa.nv; ++m) sa[m] = fa.v[m];
                std::sort(sa, sa + fa.nv);
                u32 cnt = 1;
                for (size_t b = a + 1; b < grp.size(); ++b) {
                    if (used[b]) continue;
                    const FaceEnt& fb = fents[grp[b]];
                    if (fb.nv != fa.nv) continue;
                    u32 sb[4];
                    for (int m = 0; m < fb.nv; ++m) sb[m] = fb.v[m];
                    std::sort(sb, sb + fb.nv);
                    bool same = true;
                    for (int m = 0; m < fa.nv; ++m) if (sa[m] != sb[m]) { same = false; break; }
                    if (same) { used[b] = 1; ++cnt; }
                }
                if (cnt == 1) {
                    for (int m = 0; m < fa.nv; ++m) out.face_verts.push_back(fa.v[m]);
                    out.face_offsets.push_back((u32)out.face_verts.size());
                    out.face_owner.push_back(fa.cell);
                }
            }
            i = j;
        }
    }

    // ---- FlowSolution 标量 ----
    read_flow_fields(f, zroot, out.node_count(), out.cell_count(), out);

    if (opt.verbose) {
        log_info("CGNS: zone=%s type=%s nodes=%llu cells=%llu faces=%llu",
                 out.zone_name.c_str(),
                 out.zone_type.empty() ? "?" : out.zone_type.c_str(),
                 (unsigned long long)out.node_count(),
                 (unsigned long long)out.cell_count(),
                 (unsigned long long)out.face_count());
    }
    return kOk;
}

// ---------------------------------------------------------------------------
// 把单个 Zone 的结果拼到总结果里。所有下标都要加上前驱的偏移量。
// prefix 是 Zone 名，会加到 BC 名前面：实体树里就是 "Zone 1/InflowElem"。
// ---------------------------------------------------------------------------
static void append_zone(CgnsMesh& dst, const CgnsMesh& src,
                        const std::string& prefix) {
    const u32 node_base = (u32)dst.node_count();
    const u32 cell_base = (u32)dst.cell_count();
    // 单个结构化 Zone：保持惰性描述，不展开单元表。必须在取完两个 base 之后做，
    // 否则 dst 的 cell_count 会先变成 576，把 owner 号整体偏移一格。
    // 多 Zone 在调用前已经 materialize，src.structured 为 false。
    if (src.structured && dst.points.empty() && dst.cell_offsets.empty()) {
        dst.structured = true;
        for (int a = 0; a < 3; ++a) dst.cell_dim[a] = src.cell_dim[a];
    }
    const u32 bc_base   = (u32)dst.bc_names.size();

    dst.points.insert(dst.points.end(), src.points.begin(), src.points.end());

    // 单元：offsets 整体平移。结构化惰性路径下 src 没有单元表，也不该造一个假的 0。
    if (!dst.structured && dst.cell_offsets.empty()) dst.cell_offsets.push_back(0);
    const u32 cell_off_base = dst.cell_offsets.empty() ? 0u : dst.cell_offsets.back();
    for (size_t i = 0; i < src.cell_nodes.size(); ++i)
        dst.cell_nodes.push_back(src.cell_nodes[i] + node_base);
    for (size_t i = 1; i < src.cell_offsets.size(); ++i)
        dst.cell_offsets.push_back(src.cell_offsets[i] + cell_off_base);

    dst.cell_centers.insert(dst.cell_centers.end(),
                            src.cell_centers.begin(), src.cell_centers.end());

    // 多面体面环拓扑：只有带 NFACE 的 Zone 才有；面号与节点号都要平移。
    // 没有拓扑的 Zone 也要给 dst 补一段空区间，否则 cell_face_offsets 的长度
    // 会对不上合并后的 cell_count + 1。
    if (!src.cell_face_offsets.empty() && src.poly_face_offsets.size() >= 2) {
        const u32 fid_base = dst.poly_face_offsets.empty()
                             ? 0u : (u32)(dst.poly_face_offsets.size() - 1);
        const u32 pvert_base = (u32)dst.poly_face_verts.size();
        for (size_t i = 0; i < src.poly_face_verts.size(); ++i)
            dst.poly_face_verts.push_back(src.poly_face_verts[i] + node_base);
        if (dst.poly_face_offsets.empty()) dst.poly_face_offsets.push_back(0);
        for (size_t i = 1; i < src.poly_face_offsets.size(); ++i)
            dst.poly_face_offsets.push_back(src.poly_face_offsets[i] + pvert_base);
        const u32 id_base = (u32)dst.cell_face_ids.size();
        for (size_t i = 0; i < src.cell_face_ids.size(); ++i)
            dst.cell_face_ids.push_back(src.cell_face_ids[i] + fid_base);
        if (dst.cell_face_offsets.empty())
            dst.cell_face_offsets.assign((size_t)cell_base + 1, 0);
        for (size_t i = 1; i < src.cell_face_offsets.size(); ++i)
            dst.cell_face_offsets.push_back(src.cell_face_offsets[i] + id_base);
    } else if (!dst.cell_face_offsets.empty()) {
        for (u64 i = 0; i < src.cell_count(); ++i)
            dst.cell_face_offsets.push_back((u32)dst.cell_face_ids.size());
    }

    // 边界面
    if (dst.face_offsets.empty()) dst.face_offsets.push_back(0);
    const u32 vert_base = dst.face_offsets.back();
    for (size_t i = 0; i < src.face_verts.size(); ++i)
        dst.face_verts.push_back(src.face_verts[i] + node_base);
    for (size_t i = 1; i < src.face_offsets.size(); ++i)
        dst.face_offsets.push_back(src.face_offsets[i] + vert_base);
    for (size_t i = 0; i < src.face_owner.size(); ++i) {
        const u32 o = src.face_owner[i];
        dst.face_owner.push_back(o == 0xFFFFFFFFu ? o : (o + cell_base));
    }

    // BC：名字带 Zone 前缀；没 BC 段的 Zone 整个当作一个 patch
    if (!src.bc_names.empty()) {
        for (size_t i = 0; i < src.bc_names.size(); ++i)
            dst.bc_names.push_back(prefix.empty() ? src.bc_names[i]
                                                  : (prefix + "/" + src.bc_names[i]));
        for (size_t i = 0; i < src.face_bc.size(); ++i)
            dst.face_bc.push_back(src.face_bc[i] + bc_base);
    } else if (src.face_count() > 0) {
        dst.bc_names.push_back(prefix.empty() ? "patch" : prefix);
        for (u64 i = 0; i < src.face_count(); ++i)
            dst.face_bc.push_back(bc_base);
    }

    // 场：同名同关联的按 Zone 顺序拼接。多 Zone 里有的区没有这个变量时，
    // 拼出来的长度会对不上总数，read_cgns 末尾会把它丢掉（不假装完整）。
    for (size_t fi = 0; fi < src.fields.size(); ++fi) {
        const CgnsField& sf = src.fields[fi];
        size_t k = 0;
        for (; k < dst.fields.size(); ++k) {
            if (dst.fields[k].assoc == sf.assoc && dst.fields[k].name == sf.name) break;
        }
        if (k == dst.fields.size()) {
            CgnsField nf;
            nf.name = sf.name;
            nf.assoc = sf.assoc;
            dst.fields.push_back(nf);
        }
        dst.fields[k].values.insert(dst.fields[k].values.end(),
                                    sf.values.begin(), sf.values.end());
    }
}

// 多 Zone 合并时，结构化 Zone 必须先转成显式单元表，才能和别的 Zone 拼在一起。
// 单 Zone（也是 1 亿节点的主场景）走惰性路径，不经过这里。
static void materialize_structured_cells(CgnsMesh& m) {
    if (!m.structured) return;
    const u32 nx = m.cell_dim[0], ny = m.cell_dim[1], nz = m.cell_dim[2];
    if (nx == 0 || ny == 0 || nz == 0) return;
    const u32 ni = nx + 1, nj = ny + 1;
    const u64 ncells = (u64)nx * ny * nz;
    m.cell_offsets.reserve((size_t)ncells + 1);
    m.cell_nodes.reserve((size_t)ncells * 8);
    m.cell_centers.resize((size_t)ncells * 3, 0.0);
    m.cell_offsets.push_back(0);
    u64 c = 0;
    for (u32 k = 0; k < nz; ++k)
        for (u32 j = 0; j < ny; ++j)
            for (u32 i = 0; i < nx; ++i, ++c) {
                const u32 n0 = (k * nj + j) * ni + i;
                const u32 v[8] = {
                    n0, n0 + 1, n0 + 1 + ni, n0 + ni,
                    n0 + ni * nj, n0 + 1 + ni * nj, n0 + 1 + ni + ni * nj, n0 + ni + ni * nj
                };
                f64 sx = 0, sy = 0, sz = 0;
                for (int q = 0; q < 8; ++q) {
                    m.cell_nodes.push_back(v[q]);
                    sx += m.points[(size_t)v[q] * 3 + 0];
                    sy += m.points[(size_t)v[q] * 3 + 1];
                    sz += m.points[(size_t)v[q] * 3 + 2];
                }
                m.cell_offsets.push_back((u32)m.cell_nodes.size());
                m.cell_centers[(size_t)c * 3 + 0] = sx / 8.0;
                m.cell_centers[(size_t)c * 3 + 1] = sy / 8.0;
                m.cell_centers[(size_t)c * 3 + 2] = sz / 8.0;
            }
    m.structured = false;
}

// CGNS 有两种容器：ADF（1.x/2.x 时代的老存储）与 HDF5（3.1.4 起默认）。
// 本读取器只做 HDF5。ADF 文件开头 8 字节里就有 "ADF"，先嗅一下，
// 否则拿 HDF5 解析器去撞只会得到一个没意义的 kCorrupt。
static bool looks_like_adf(const char* file) {
    FILE* fp = std::fopen(file, "rb");
    if (!fp) return false;
    char head[64];
    const size_t n = std::fread(head, 1, sizeof(head), fp);
    std::fclose(fp);
    for (size_t i = 0; i + 3 <= n; ++i)
        if (head[i] == 'A' && head[i + 1] == 'D' && head[i + 2] == 'F') return true;
    return false;
}

// ---------------------------------------------------------------------------
Status read_cgns(const char* file, CgnsMesh& out, const CgnsReadOptions& opt) {
    if (!file) return kInvalidArg;
    out.clear();

    if (looks_like_adf(file)) {
        log_error("这是 CGNS 的 ADF 容器（1.x/2.x 老存储），当前只支持 HDF5 容器：%s", file);
        log_error("转换办法：用 cgnslib 自带的 cgnsconvert 把它存成 HDF5，或让导出工具选 HDF5 输出");
        return kUnsupported;
    }

    h5::File f;
    Status st = f.open(file);
    if (st != kOk) {
        log_error("CGNS 打开失败: %s (%s)", status_name(st), f.last_error());
        return st;
    }

    // ---- 枚举所有 Base，再枚举每个 Base 下的 Zone ----
    // 以前只取第一个名字带 Base 的组，多 Base 文件会静默漏数据。
    // 判据统一成「下面有带 ZoneType 的组」，不靠名字。
    std::vector<std::string> root_kids;
    st = f.children(f.root(), root_kids);
    if (st != kOk) return st;

    struct ZoneRef {
        std::string base;
        std::string zone;
    };
    std::vector<ZoneRef> zrefs;
    for (size_t i = 0; i < root_kids.size(); ++i) {
        const std::string& b = root_kids[i];
        h5::ObjRef bref;
        if (!f.find(b.c_str(), bref)) continue;
        std::vector<std::string> kids;
        if (f.children(bref, kids) != kOk) continue;
        for (size_t k = 0; k < kids.size(); ++k) {
            if (f.has((b + "/" + kids[k] + "/ZoneType").c_str())) {
                ZoneRef zr;
                zr.base = b;
                zr.zone = kids[k];
                zrefs.push_back(zr);
            }
        }
    }
    if (zrefs.empty()) {
        log_error("CGNS 里找不到 Zone（需要带 ZoneType 的组）");
        return kCorrupt;
    }
    const size_t nzones = zrefs.size();

    // ---- 逐个读并合并 ----
    std::vector<f32> raw_all;          // 拼接后的节点场原值
    std::string scalar_name;
    bool all_have_scalar = true;
    std::string merged_name;
    int ok_zones = 0;

    for (size_t zi = 0; zi < nzones; ++zi) {
        CgnsMesh one;
        const Status zs = read_cgns_zone(f, zrefs[zi].base, zrefs[zi].zone, one, opt);
        if (zs != kOk) {
            // 单个 Zone 读不了就跳过，不让整个文件废掉
            log_warn("跳过 Zone %s/%s: %s", zrefs[zi].base.c_str(), zrefs[zi].zone.c_str(),
                     status_name(zs));
            continue;
        }
        if (one.cell_count() == 0) continue;

        // 单元号是全局递增的，所以只有“整个文件就一个 Zone”时 dim/origin/grid_cell
        // 才能反映单元编号排布；多 Zone 合并后这套参数不再成立（切片该退回不可用）。
        if (nzones == 1) {
            for (int a = 0; a < 3; ++a) {
                out.dim[a] = one.dim[a];
                out.grid_origin[a] = one.grid_origin[a];
            }
            out.grid_cell = one.grid_cell;
            out.uniform = one.uniform;
            out.zone_type = one.zone_type;
        }

        // 多 Zone 合并时结构化 Zone 不能保持惰性：把它转成显式单元表再拼。
        if (nzones > 1) materialize_structured_cells(one);
        const std::string prefix = (nzones > 1)
            ? (zrefs[zi].base + "/" + zrefs[zi].zone) : std::string();
        append_zone(out, one, prefix);

        if (one.scalar_raw.empty()) all_have_scalar = false;
        else raw_all.insert(raw_all.end(), one.scalar_raw.begin(), one.scalar_raw.end());
        if (scalar_name.empty()) scalar_name = one.node_scalar_name;
        if (!merged_name.empty()) merged_name += "+";
        merged_name += (prefix.empty() ? zrefs[zi].zone : prefix);
        ++ok_zones;
    }

    if (ok_zones == 0) {
        log_error("没有可用的 Zone");
        return kUnsupported;
    }
    out.zone_name = merged_name;
    if (nzones > 1) out.zone_type = "MultiZone";

    // ---- 场长度校验：多 Zone 合并后对不上的（说明有 Zone 缺这个变量）丢掉 ----
    {
        std::vector<CgnsField> keep;
        for (size_t i = 0; i < out.fields.size(); ++i) {
            const CgnsField& fld = out.fields[i];
            const u64 want = (fld.assoc == kAssocCell) ? out.cell_count() : out.node_count();
            if ((u64)fld.values.size() == want) {
                keep.push_back(fld);
            } else {
                log_warn("场 %s 长度 %llu 与总数 %llu 不符，丢弃",
                         fld.name.c_str(), (unsigned long long)fld.values.size(),
                         (unsigned long long)want);
            }
        }
        out.fields.swap(keep);
    }

    // ---- 节点场：全局归一化（各 Zone 分头归一化会让色标对不上）----
    if (all_have_scalar && !raw_all.empty() && raw_all.size() == (size_t)out.node_count()) {
        f64 lo = raw_all[0], hi = raw_all[0];
        for (size_t i = 1; i < raw_all.size(); ++i) {
            if (raw_all[i] < lo) lo = raw_all[i];
            if (raw_all[i] > hi) hi = raw_all[i];
        }
        const f64 span = (hi > lo) ? (hi - lo) : 1.0;
        out.node_scalar.resize(raw_all.size());
        for (size_t i = 0; i < raw_all.size(); ++i)
            out.node_scalar[i] = (f32)(((f64)raw_all[i] - lo) / span);
        out.scalar_raw = raw_all;
        out.node_scalar_name = scalar_name;
        out.scalar_min = lo;
        out.scalar_max = hi;
    }

    if (opt.verbose) {
        log_info("CGNS 合计: zones=%d nodes=%llu cells=%llu faces=%llu bcs=%llu fields=%llu default=%s",
                 ok_zones,
                 (unsigned long long)out.node_count(),
                 (unsigned long long)out.cell_count(),
                 (unsigned long long)out.face_count(),
                 (unsigned long long)out.bc_names.size(),
                 (unsigned long long)out.fields.size(),
                 out.node_scalar_name.empty() ? "无" : out.node_scalar_name.c_str());
    }
    return kOk;
}

Status cgns_to_face_mesh(const CgnsMesh& in, OpenFoamMesh& out) {
    if (in.node_count() == 0 || in.cell_count() == 0) return kInvalidArg;
    out.points = in.points;
    out.face_offsets = in.face_offsets;
    out.face_verts = in.face_verts;
    out.face_owner = in.face_owner;
    out.face_neighbour.assign(in.face_count(), 0xFFFFFFFFu);
    return kOk;
}

Status pack_cgns_to_mvpack(const char* cgnsPath, const char* outPath,
                           const OpenFoamPackOptions& opt) {
    if (!cgnsPath || !outPath) return kInvalidArg;

    CgnsMesh cm;
    CgnsReadOptions ro;
    ro.verbose = opt.verbose;
    Status st = read_cgns(cgnsPath, cm, ro);
    if (st != kOk) return st;

    OpenFoamMesh fm;
    st = cgns_to_face_mesh(cm, fm);
    if (st != kOk) return st;

    // 把所有可选的附数据都喂给打包器：
    // 单元中心（CGNS 按单元节点平均算的）、节点场（直接进顶点第 4 分量）、
    // 面子所属的 BC（建 mesh_surface 子实体，可以按边界条件显隐）。
    PackExtras ex;
    ex.cell_centers = cm.cell_centers.empty() ? 0 : &cm.cell_centers;
    if (!cm.node_scalar.empty()) ex.node_scalar = &cm.node_scalar;
    // v10：FlowSolution 里的全部标量都进包。cell 关联的解（真实 CFD 最常见）
    // 以前被“只取节点场”丢掉了，云图只能拿底色糊过去。
    for (size_t i = 0; i < cm.fields.size(); ++i) {
        PackField pf;
        pf.name = cm.fields[i].name;
        pf.assoc = cm.fields[i].assoc;
        pf.values = cm.fields[i].values;
        ex.fields.push_back(pf);
    }
    // v11：结构化 Zone 走索引空间惰性路径，单元表与单元中心都不进内存。
    // 多 Zone 已在此前 materialize 成显式表，所以这里只可能是单 Zone。
    if (cm.structured) {
        ex.structured = true;
        for (int a = 0; a < 3; ++a) ex.cell_dim[a] = cm.cell_dim[a];
        ex.structured_points = &cm.points;
    } else if (!cm.cell_offsets.empty() && !cm.cell_nodes.empty() &&
               !(cm.uniform && cm.grid_cell > 0.0)) {
        ex.cell_offsets = &cm.cell_offsets;
        ex.cell_nodes = &cm.cell_nodes;
    }
    // R2：多面体面环拓扑。有 NFACE 单元才给，其余（纯体单元段/结构区）不给，
    // 走模板路径算体积，数值与改动前一致。
    PolyFaceTopology pt;
    if (!cm.cell_face_offsets.empty() && !cm.cell_face_ids.empty() &&
        cm.poly_face_offsets.size() >= 2 && !cm.poly_face_verts.empty()) {
        pt.cell_face_offsets = &cm.cell_face_offsets;
        pt.cell_face_ids = &cm.cell_face_ids;
        pt.face_offsets = &cm.poly_face_offsets;
        pt.face_verts = &cm.poly_face_verts;
        ex.poly = &pt;
    }
    if (!cm.face_bc.empty()) {
        ex.face_bc = &cm.face_bc;
        ex.bc_names = cm.bc_names;
    }
    // 结构化 Zone：只有均匀轴对齐格才能直接当切片参数用，弯曲网格不给。
    StructPackParams sp;
    if (cm.uniform && cm.grid_cell > 0.0) {
        for (int a = 0; a < 3; ++a) {
            sp.dim[a] = cm.dim[a];
            sp.origin[a] = cm.grid_origin[a];
        }
        sp.cell = cm.grid_cell;
        ex.struct_params = &sp;
    }
    // 网格类型：纯结构化 Zone 就是结构化，哪怕它是弯曲的（只是不能直接切片）；
    // 多 Zone 合并后可能结构/非结构都有，交回面表自己判。
    if (cm.zone_type == "Structured") ex.grid_type = kGridStructured;
    else if (cm.zone_type == "MultiZone") ex.grid_type = kGridHybrid;
    return pack_faces_to_mvpack(fm, outPath, opt, &ex);
}

} // namespace mvw
