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
// 其它 npe：体积写 0，其余三项也写 0。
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

// 计算单元质量。cell_offsets / cell_nodes / points 长度不自洽时返回 kCorrupt，
// 参数明显非法（cell_offsets 少于 2 项、points 不是 3 的倍数等）返回 kInvalidArg。
Status compute_cell_quality(const std::vector<u32>& cell_offsets,
                            const std::vector<u32>& cell_nodes,
                            const std::vector<f64>& points,
                            const CellQualityFlags& flags,
                            CellQuality& out);

} // namespace mvw
