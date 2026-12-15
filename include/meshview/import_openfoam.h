// 契约头文件：OpenFOAM polyMesh ASCII 读取
//
// 只支持 ASCII 格式（format ascii）。二进制格式（format binary）返回 kUnsupported。
// 目录结构按 OpenFOAM 约定：
//   <dir>/points   <dir>/faces   <dir>/owner   <dir>/neighbour（可选）
#pragma once

#include "types.h"
#include "quality.h"   // PolyFaceTopology

#include <string>
#include <utility>
#include <vector>

namespace mvw {

struct OpenFoamMesh {
    std::vector<f64> points;          // 3 * point_count
    std::vector<u32> face_offsets;    // face_count + 1，指向 face_verts
    std::vector<u32> face_verts;      // 每个面的顶点索引
    std::vector<u32> face_owner;      // 可能为空
    std::vector<u32> face_neighbour;  // 与 face 对齐，0xFFFFFFFF 表示边界

    OpenFoamMesh();

    u64 point_count() const { return points.size() / 3; }
    u64 face_count() const { return face_offsets.empty() ? 0 : face_offsets.size() - 1; }
    u64 cell_count() const;
};

// 读 polyMesh 目录。neighbour 缺失时所有面都当边界。
Status read_openfoam_polymesh(const char* dir, OpenFoamMesh& out);

// 把边界面三角化（n 边形用扇形拆）。
// out_tris: 3 * tri_count 的顶点索引
// out_boundary_faces: 实际参与三角化的面数
Status openfoam_boundary_triangles(const OpenFoamMesh& mesh,
                                   std::vector<u32>& out_tris,
                                   u64& out_boundary_faces);

// 由 owner 面估算单元中心（每个单元取其所属面顶点的平均），
// 精度不高，但足够给八叉树分块用。
Status openfoam_cell_centers(const OpenFoamMesh& mesh, std::vector<f64>& out_xyz);

// ---------------------------------------------------------------------------
// 从面表反推六面体单元的 CGNS 角点顺序（polyMesh 本身没有单元节点表）。
//
// 逐单元收集 owner/neighbour 两侧的面：
//   - 必须恰好 6 个面、每面 4 节点，否则 ++skipped 跳过；
//   - 每个面的环序先按「面质心相对单元质心」统一成法向朝外；
//   - 第一面取节点集合字典序最小的那个（与面的输入顺序无关）；
//   - 找与它节点集合不相交的对面，按最近点匹配把两环一一对齐；
//   - 输出 CGNS hex 顺序 [f0_0..3, f1_0..3]（底面 0-3、顶面 4-7 一一对应）。
//     CGNS 的底面环序法向指向单元内部（顶面朝外），所以第一面写的是朝外环的
//     反向；照抄朝外环会让所有规则六面体的雅可比变成 -1（被当成翻转单元）。
// 面的选取与环序都是确定性的，所以打乱面的输入顺序不影响结果。
//
// 输出只覆盖转换成功的单元：
//   cell_offsets : hex_count + 1，指向 cell_nodes
//   cell_nodes   : 每个 hex 8 个全局节点号（CGNS 顺序）
//   cell_ids     : hex_count 个，对应单元在网格里的全局单元号
// face_owner 为空时无法确定单元，返回空表、skipped = cell_count，不报错。
// ---------------------------------------------------------------------------
Status openfoam_hex_cells(const OpenFoamMesh& mesh,
                          std::vector<u32>& cell_offsets,
                          std::vector<u32>& cell_nodes,
                          std::vector<u32>& cell_ids,
                          u64& hex_count, u64& skipped);

// ---------------------------------------------------------------------------
// polyMesh 直接打成 .mvpack
// ---------------------------------------------------------------------------
struct OpenFoamPackOptions {
    u64  max_cells_per_block;
    bool verbose;
    OpenFoamPackOptions();
};

Status pack_openfoam_to_mvpack(const char* polyMeshDir, const char* outPath,
                               const OpenFoamPackOptions& opt);

// 通用入口：拿到「节点坐标 + 面表 + owner/neighbour」就能打包。
// OpenFOAM 与以后的 CGNS 都走这一条，不用各写一遍。
// OpenFoamMesh 里已经没有任何 OpenFOAM 专有字段，所以另给一个别名，
// 第二个格式的代码不用叫 OpenFoam…。
typedef OpenFoamMesh FaceMesh;

// 打包时可选的附加数据。不同格式能提供的东西不一样，全部可选。

// 结构化网格参数（v6 header 的 dim/origin/grid_cell）。结构化 CGNS Zone
// 给出它们，轴对齐切片就能直接生成几何；混合/非结构留 0。
struct StructPackParams {
    u32 dim[3];      // 单元数 nx,ny,nz
    f64 origin[3];
    f64 cell;        // 均匀单元边长
    StructPackParams();
};

// 打包时的额外场。assoc 决定按单元还是按节点排。
struct PackField {
    std::string name;
    u32 assoc;                      // kAssocCell / kAssocNode
    std::vector<f32> values;
    PackField() : assoc(0) {}
};

struct PackExtras {
    // 单元中心（3*cell_count）。给了就不再用边界面反推。
    const std::vector<f64>* cell_centers;
    // 节点标量，已归一化到 0..1。写进顶点第 4 个 u16，云图直接用。
    const std::vector<f32>* node_scalar;
    // 每个边界面属于哪个 BC 组（下标与 face 对齐），配合 bc_names 建子实体
    const std::vector<u32>* face_bc;
    std::vector<std::string> bc_names;
    // 额外场：名字 + 数据（f32）。cell_fields 按单元关联，node_fields 按节点关联。
    // v10 起用 fields 统一表达，旧的这两个仍保留（合成网格路径在用）。
    std::vector<std::pair<std::string, std::vector<f32> > > cell_fields;
    std::vector<std::pair<std::string, std::vector<f32> > > node_fields;
    std::vector<PackField> fields;
    // v10：块内单元拓扑（cell_offsets[cell_count+1] + cell_nodes）。
    // 给了就随包写一份 kGeomCellTopo 记录，切片与体内查询靠它。
    // 均匀结构网格不用给（dim/grid_cell 已经能隐式生成），省体积。
    const std::vector<u32>* cell_offsets;
    const std::vector<u32>* cell_nodes;
    // R2：多面体面环拓扑（CGNS NFACE_n）。给了就按面环算多面体体积。
    const PolyFaceTopology* poly;
    // R6：只覆盖部分单元的显式单元表（OpenFOAM hex 反推）。cell_ids 是这些单元
    // 在网格里的全局单元号；质量场按 cell_ids 散写回全局位置，其余单元写 0。
    // 与 cell_offsets/cell_nodes 不同，它不能拿来写块内单元拓扑（编号不连续）。
    const std::vector<u32>* partial_cell_offsets;
    const std::vector<u32>* partial_cell_nodes;
    const std::vector<u32>* partial_cell_ids;
    // v11：结构化索引空间。为 true 时忽略 cell_offsets/cell_nodes/cell_centers，
    // 由打包器按 cell_dim 划分索引区间、现算单元中心与连接。
    bool structured;
    u32  cell_dim[3];        // 单元数 nx,ny,nz
    const std::vector<f64>* structured_points;   // 节点坐标（结构化网格的全部点）
    // 结构化网格参数（可选）
    const StructPackParams* struct_params;
    // 网格类型（可选）：kGridStructured/kGridUnstructured/kGridHybrid，-1 = 看面表自动判
    int grid_type;

    PackExtras()
        : cell_centers(0), node_scalar(0), face_bc(0),
          cell_offsets(0), cell_nodes(0), poly(0),
          partial_cell_offsets(0), partial_cell_nodes(0), partial_cell_ids(0),
          structured(false), structured_points(0), struct_params(0), grid_type(-1) {
        cell_dim[0] = cell_dim[1] = cell_dim[2] = 0;
    }
};

Status pack_faces_to_mvpack(const OpenFoamMesh& mesh, const char* outPath,
                            const OpenFoamPackOptions& opt,
                            const PackExtras* extras = 0);

} // namespace mvw
