// 契约头文件：八叉树分块与 Morton 重排
#pragma once

#include "types.h"

#include <vector>

namespace mvw {

// Morton 编码（3 维 21 位共 63 位，足够覆盖 2^21 = 2M 的网格分辨率）
u64 morton_encode3(u32 x, u32 y, u32 z);
void morton_decode3(u64 code, u32& x, u32& y, u32& z);

// 单元中心点数组（紧凑布局，每单元 3 个 double）
struct CellCenters {
    const f64* xyz;
    u64        count;
};

struct OctreeParams {
    u64 max_cells_per_block;   // 叶块上限，建议 500000
    u32 max_depth;             // 保护性上限，建议 24
    OctreeParams();
};

struct BlockSplit {
    u64    cell_begin;         // 在重排后数组中的起始下标
    u64    cell_count;
    BBox3d bbox;
    u32    depth;
};

struct OctreeResult {
    std::vector<BlockSplit> blocks;
    std::vector<u64>        cell_order;   // 新下标 -> 原下标
};

// 按单元中心点递归切分。返回的 blocks 按 Morton 序遍历顺序排列，
// cell_order 是按块分好的全局重排表（同一块内的单元连续）。
Status build_octree(const CellCenters& centers, const OctreeParams& params, OctreeResult& out);

} // namespace mvw