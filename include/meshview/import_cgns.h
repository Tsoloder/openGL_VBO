// 契约头文件：CGNS 读取（HDF5 容器）
//
// 覆盖两种 Zone：
//   非结构（Unstructured）：体单元段（HEXA_8 / TETRA_4 / PYRA_5 / PENTA_6 …
//     + 多面体的 NGON_n/NFACE_n）+ 面单元边界段。
//   结构（Structured）：VertexSize 三元组 → 展开成 i 最快的索引空间，
//     单元数 = VertexSize - 1，边界面按六个侧面生成。与非结构 Zone 走同一条
//     合并/打包通路，所以一个算例里两种 Zone 可以同时显示。
//
// CGNS 不存内部面，只有单元→节点。边界面的几何在文件里通常以独立的
// Element 段给出（ElementType 是 TRI_3 / QUAD_4），但 owner 要自己反查：
// 枚举每个单元的所有面建一张表，边界段里的面去表里查所属单元。
// 多面体（NGON_n + NFACE_n）例外：面表本身就是文件给的，owner 从 NFACE 的
// 面号引用直接推出来，不用反查。
#pragma once

#include "types.h"
#include "import_openfoam.h"   // 复用 FaceMesh / OpenFoamPackOptions

#include <string>
#include <vector>

namespace mvw {

// 一条 FlowSolution 标量。assoc 用 kAssocCell / kAssocNode。
struct CgnsField {
    std::string name;
    u32 assoc;
    std::vector<f32> values;
    CgnsField() : assoc(0) {}
};

// CGNS 的 ElementType（只列用得到的）
enum CgnsElementType {
    kCgTri3   = 5,
    kCgQuad4  = 7,
    kCgTetra4 = 10,
    kCgPyra5  = 12,
    kCgPenta6 = 14,
    kCgHexa8  = 17,
    kCgHexa20 = 18,
    kCgMixed  = 20,
    kCgPyra13 = 21,
    kCgNgon   = 22,   // 多面体的“面”：逐面节点表，节点数不固定
    kCgNface  = 23    // 多面体的“单元”：逐单元的面号表
};

struct CgnsMesh {
    std::string zone_name;
    std::string zone_type;          // "Unstructured" / "Structured"

    std::vector<f64> points;        // 3 * node_count
    std::vector<u32> cell_offsets;  // cell_count + 1
    std::vector<u32> cell_nodes;    // 展平的单元节点索引
    std::vector<f64> cell_centers;  // 3 * cell_count

    // 多面体（NFACE_n）单元的面环拓扑。只有 NFACE_n 定义出来的单元有面区间，
    // 其它单元（体单元段）对应的区间为空；文件里没有多面体时四个数组都为空。
    // cell_face_* 的下标是单元号，poly_face_* 的下标是多面体面号（NGON_n 的全局
    // 面号，按文件顺序 0 基）。有了它才能对任意面数的多面体算体积。
    std::vector<u32> cell_face_offsets;  // cell_count + 1（空 = 没有拓扑）
    std::vector<u32> cell_face_ids;      // 每个单元引用的面号
    std::vector<u32> poly_face_offsets;  // face_count + 1
    std::vector<u32> poly_face_verts;    // 展平节点号

    // 边界面（文件里给的 Element 段或结构化 Zone 的六个侧面）
    std::vector<u32> face_offsets;  // face_count + 1
    std::vector<u32> face_verts;
    std::vector<u32> face_owner;    // 所属单元号，0xFFFFFFFF 表示没查到
    std::vector<u32> face_bc;       // 每个边界面属于哪个 BC 段（与 face 对齐）
    std::vector<std::string> bc_names;   // BC 段名（取 Element 段的名字）

    // 节点标量（取自 FlowSolution），已归一化到 0..1；空表示没有
    std::string node_scalar_name;
    std::vector<f32> node_scalar;   // 归一化，写进顶点
    std::vector<f32> scalar_raw;    // 原值，写入 FieldRecord（色标用）
    f64 scalar_min, scalar_max;

    // v10：FlowSolution 里的全部标量。assoc 由数组长度决定：
    // 长度等于节点数是节点场，等于单元数是单元场。真实 CFD 解多数是后者。
    std::vector<CgnsField> fields;

    // 结构化 Zone 的单元排布（= VertexSize - 1，i 最快）。dim 全 0 表示
    // 非结构，或已经和其它 Zone 合并（合并后这套参数就不再成立）。
    // uniform = true 表示坐标正好是轴对齐均匀格，header 的
    // dim/origin/grid_cell 可以直接用来生成切片几何；弯曲网格只填 dim。
    u32  dim[3];
    f64  grid_origin[3];
    f64  grid_cell;
    bool uniform;

    // 结构化 Zone：单元按索引空间惰性生成，cell_offsets/cell_nodes 故意留空，
    // 避免 1 亿节点时先铺出 3.2 GB 的单元表。cell_dim 是单元数（ni-1, nj-1, nk-1）。
    bool structured;
    u32  cell_dim[3];

    u64 node_count() const { return points.size() / 3; }
    u64 cell_count() const {
        if (structured)
            return (u64)cell_dim[0] * (u64)cell_dim[1] * (u64)cell_dim[2];
        return cell_offsets.empty() ? 0 : cell_offsets.size() - 1;
    }
    u64 face_count() const { return face_offsets.empty() ? 0 : face_offsets.size() - 1; }
    void clear();
};

struct CgnsReadOptions {
    bool verbose;
    // 文件里没有边界面段时，靠单元面计数推导（出现一次即边界）
    bool derive_boundary;
    CgnsReadOptions();
};

Status read_cgns(const char* file, CgnsMesh& out, const CgnsReadOptions& opt);

// polyMesh / CGNS 共用：把 CGNS 的结果转成打包器认识的面表
Status cgns_to_face_mesh(const CgnsMesh& in, OpenFoamMesh& out);

// 一步到位：CGNS → .mvpack
Status pack_cgns_to_mvpack(const char* cgnsPath, const char* outPath,
                           const OpenFoamPackOptions& opt);

} // namespace mvw
