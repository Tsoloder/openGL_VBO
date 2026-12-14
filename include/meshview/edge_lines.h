// 从四边形面列表恢复网格线（polyline 组织）
//
// 为什么需要这一步：
//   边上按"每个四边形四条边"存索引，相邻四边形共享的边会存两遍，
//   而且运行时抽稀只能按四边形跳，跳掉的那段就是缺口，远景看起来是点线。
//   按折线组织之后，一条网格线是一串连续顶点，抽稀是整条抽、线内按点距抽，
//   线始终连续。
//
// 恢复算法不依赖结构化网格的行列信息，只靠几何：
//   1. 四边形的 4 条边取无向去重，得到唯一边集（图）
//   2. 在每个顶点处，从"进入方向"挑最接近直行的那条未用边（dot 最大）
//   3. 一条走到底就是一条网格线
#pragma once

#include "meshview/types.h"

#include <vector>

namespace mvw {

struct EdgePolyline {
    u32 begin;   // 在 pool 里的起始下标
    u32 count;   // 顶点个数，>= 2
    u32 axis;    // 主方向 0/1/2
    // 次轴坐标量化后的整数。抽稀拿它取模，不用“块内第几条”，
    // 这样同一条网格线在相邻两块里会得到同一个结论，接缝处不会一段有一段无。
    i64 key;
};

// quads: 每 4 个 u32 一个四边形（局部顶点号）
// pos  : vertex_count 个顶点的坐标，每点 3 个 f64
// line_spacing: 相邻网格线的间距（全局统一值，通常就是单元尺寸）。
//               传 <= 0 时按块内相邻线距的中位数估计。
//               抽稀编号必须全局一致，否则跨块的同一条线会一个抽一个不抽。
Status build_edge_polylines(const u32* quads, u64 quad_count,
                            const f64* pos, u64 vertex_count,
                            f64 line_spacing,
                            std::vector<u32>& pool,
                            std::vector<EdgePolyline>& lines);

// 烘焙某一级的 GL_LINES 索引。
// level k：每隔 2^k 条线取一条，线内每 2^k 个点取一个（每段首尾都保留），
// 所以抽稀后每条线仍然首尾相连，不会断开。
Status bake_edge_lod(const std::vector<u32>& pool,
                     const std::vector<EdgePolyline>& lines,
                     u32 level, std::vector<u32>& indices);

} // namespace mvw