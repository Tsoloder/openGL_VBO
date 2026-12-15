// 单元质量指标（体积 / 长宽比 / 畸变 / 雅可比）
//
// 输入是最朴素的「CSR 单元表 + 节点坐标」：
//   cell_offsets : cell_count + 1 个下标，指向 cell_nodes
//   cell_nodes   : 每个单元的节点号，按 CGNS 局部顺序排列
//   points       : 3 * node_count 的连续坐标
//
// 输出四个数组，长度都等于 cell_count（cell_offsets.size() - 1）。
// 指标对当前单元类型不适用的位置一律写 0，不留未初始化内存，
// 也不写 NaN——云图着色遇到 NaN 会整块变黑。
//
// 支持的单元类型（按每单元节点数 npe 区分）：
//   4  = 四面体   5 = 金字塔   6 = 三棱柱   8 = 六面体
// 其它 npe 视为多面体：给了 PolyFaceTopology 就按面环散度算体积，
// 没给（poly = 0）或面区间为空时体积写 0；其余三项一律写 0。
#pragma once

#include "meshview/types.h"

#include <vector>

namespace mvw {

// 每个指标单独开关。默认全开。
struct CellQualityFlags {
    bool volume;
    bool aspect;
    bool skew;
    bool jacobian;
    CellQualityFlags();
};

struct CellQuality {
    std::vector<f32> volume;     // 单元体积（取绝对值，>= 0）
    std::vector<f32> aspect;     // 长宽比，>= 1；退化单元写 0
    std::vector<f32> skew;       // 四边形面最大内角相对 90 度的归一化偏差，>= 0
    std::vector<f32> jacobian;   // 角点归一化雅可比，负值表示翻转
};

// 多面体的面环拓扑（CGNS 的 NGON_n + NFACE_n）。四个数组必须一起给：
//   cell_face_offsets : cell_count + 1，单元 → cell_face_ids 的区间
//   cell_face_ids     : 每个单元引用的面号（下标进 face_offsets）
//   face_offsets      : face_count + 1，面 → face_verts 的区间
//   face_verts        : 展平节点号（全局节点号，和 cell_nodes 同一套编号）
// 指针全为空（nullptr）表示没有拓扑，等价于旧行为。
struct PolyFaceTopology {
    const std::vector<u32>* cell_face_offsets;
    const std::vector<u32>* cell_face_ids;
    const std::vector<u32>* face_offsets;
    const std::vector<u32>* face_verts;

    PolyFaceTopology();
    PolyFaceTopology(const std::vector<u32>* coff, const std::vector<u32>* cfid,
                     const std::vector<u32>* foff, const std::vector<u32>* fverts);
};

// 计算单元质量。cell_offsets / cell_nodes / points 长度不自洽时返回 kCorrupt，
// 参数明显非法（cell_offsets 少于 2 项、points 不是 3 的倍数等）返回 kInvalidArg。
// poly 非空但面环表为空 / 长度对不上 / 面号或节点号越界，同样返回 kCorrupt。
Status compute_cell_quality(const std::vector<u32>& cell_offsets,
                            const std::vector<u32>& cell_nodes,
                            const std::vector<f64>& points,
                            const CellQualityFlags& flags,
                            const PolyFaceTopology* poly,
                            CellQuality& out);

// 旧签名：没有面环拓扑（poly = 0）。内联转发，调用点不用改。
inline Status compute_cell_quality(const std::vector<u32>& cell_offsets,
                                   const std::vector<u32>& cell_nodes,
                                   const std::vector<f64>& points,
                                   const CellQualityFlags& flags,
                                   CellQuality& out) {
    return compute_cell_quality(cell_offsets, cell_nodes, points, flags,
                                (const PolyFaceTopology*)0, out);
}

// 质量场的默认单元数上限。超过时调用方应跳过并告警，不要静默截断。
const u32 kQualityMaxCells = 20000000u;

// 上限的运行时取值：环境变量 MVW_QUALITY_MAX_CELLS 可覆盖 kQualityMaxCells。
// 未设置或不是正整数时返回默认值。
u32 quality_max_cells();

// 结构化索引空间下的单元质量（CGNS structured Zone / 合成 hex 网格）。
//   nx, ny, nz : 单元数（不是节点数）
//   points     : 节点坐标，节点数 = (nx+1)*(ny+1)*(nz+1)，i 最快
//   stride     : 每个节点在 points 里占的 f64 个数（>= 3，通常为 3）
//
// 单元号 = (k*ny + j)*nx + i。角点顺序与查看器的结构化分支一致：
//   l0, l0+1, l0+1+ni, l0+ni, l0+ni*nj, l0+1+ni*nj,
//   l0+1+ni+ni*nj, l0+ni+ni*nj
// 其中 ni = nx+1, nj = ny+1, l0 = (k*nj + j)*ni + i，对应 CGNS 六面体的
// 8 节点局部顺序，因此可以和非结构路径共用同一套单单元公式。
//
// 输出向量长度 = nx*ny*nz；任一维为 0 时输出空数组并返回 kOk。
// 本函数不做规模截断：调用方按 kQualityMaxCells 自行限制，并保证 points
// 覆盖全部节点。
Status compute_structured_quality(u32 nx, u32 ny, u32 nz,
                                  const f64* points, u32 stride,
                                  const CellQualityFlags& flags,
                                  CellQuality& out);

} // namespace mvw
