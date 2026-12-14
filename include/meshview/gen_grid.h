// 契约头文件：合成测试网格生成（M0 用，替代真实 CFD 数据）
#pragma once

#include "types.h"

#include <vector>

namespace mvw {

struct HexGridSpec {
    u32 nx, ny, nz;      // 三个方向的单元数
    f64 cell_size;       // 单元边长（米）
    Vec3d origin;        // 网格原点
    // 是否同时生成内部面（单元之间的共用面）。
    // 边界面图元数随 N^2 涨，内部面随 N^3 涨：千万量级单元全部面展开就是亿级图元。
    bool interior;
    HexGridSpec();
    u64 cell_count() const;
    u64 node_count() const;
    u64 boundary_quad_count() const;
    u64 interior_quad_count() const;
};

struct HexGridData {
    std::vector<f64> cell_centers;    // 3 * cell_count，紧凑 xyz
    std::vector<f64> node_xyz;        // 3 * node_count
    std::vector<u32> boundary_quads;  // 4 * boundary_quad_count，节点索引
    // 与 boundary_quads 一一对应的所属单元全局号。
    // 边界面四边形恰好只属于一个单元，所以能一一对应。
    std::vector<u32> boundary_quad_cell;
    // 六个方向边界面在 boundary_quads 里的起止。
    // 按方向索引：0=x- 1=x+ 2=y- 3=y+ 4=z- 5=z+。
    // 注意生成顺序是 z-、z+、y-、y+、x-、x+，所以 begin 不是按方向单调递增的，
    // 必须配 count 查，不能拿 begin[dir+1] 当结尾。
    u32 face_quad_begin[6];
    u32 face_quad_count[6];
    // 内部面：单元之间的共用面（只有 spec.interior 为真时才有）
    std::vector<u32> interior_quads;      // 4 * interior_quad_count
    std::vector<u32> interior_quad_cell;  // 每个面记左侧（i/j/k 较小一侧）那个单元

    u64 cell_count() const { return cell_centers.size() / 3; }
    u64 node_count() const { return node_xyz.size() / 3; }
    u64 boundary_quad_count() const { return boundary_quads.size() / 4; }
    u64 interior_quad_count() const { return interior_quads.size() / 4; }
};

Status generate_hex_grid(const HexGridSpec& spec, HexGridData& out);

// 生成一个假的标量场，定义在单元中心。
// mode: 0 = 线性梯度，1 = 正弦波，2 = 中心峰值
Status generate_scalar_field(const HexGridData& grid, const HexGridSpec& spec,
                             u32 mode, std::vector<f64>& out);

} // namespace mvw