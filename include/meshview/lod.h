// 契约头文件：LOD 分层抽样
//
// 设计要点（见设计文档 §4.1.5）：
//   点与边用分层抽样，面不能用抽样（会破洞），面走简化或包围壳。
//   抽样必须"父子嵌套"，即 L2 ⊂ L1 ⊂ L0，否则切换 LOD 时元素会跳变。
//   实现上用稳定哈希 + 掩码：level L 保留 (hash & ((1<<L)-1)) == 0 的元素。
#pragma once

#include "types.h"

#include <vector>

namespace mvw {

// 稳定哈希：同一 id 在任何机器、任何次运行都得到同一个值
u32 stable_hash(u64 id, u32 salt);

// level=0 表示全部保留
inline bool keep_at_level(u64 id, u32 level) {
    if (level == 0) return true;
    if (level >= 32) return false;
    const u32 mask = (1u << level) - 1u;
    return (stable_hash(id, 0x9E3779B9u) & mask) == 0;
}

// 统计某一级实际保留了多个（用于校验抽样比例）
u64 count_kept(const std::vector<u64>& ids, u32 level);

// 为一批元素生成各级掩码。
// out 布局：out[level * n + i] = 1 表示该元素在 level 级可见。
// max_level 含端点，level 从 0 到 max_level 共 max_level+1 份。
Status build_sample_masks(const std::vector<u64>& ids, u32 max_level, std::vector<u8>& out);

// 面的简化（二期实现）。当前返回 kNotImplemented，
// 调用方必须按"未实现就用原样"处理，不能静默丢面。
struct FaceSimplifier {
    // 输入三角形顶点索引（每 3 个一组），输出简化后的索引
    Status simplify(const u32* tris, u64 tri_count,
                    const f64* verts, u64 vert_count,
                    u32 target_tri_count,
                    std::vector<u32>& out_tris);

    // 连同顶点位置一起输出（紧凑重编号），用于生成 LOD 几何。
    // 边收缩会把顶点移到中点，所以必须用这份位置，不能拿原顶点数组配新索引。
    // pinned: 长度为 vert_count 的锁定标记，非零表示该顶点不得被收缩。
    //   块间缝合靠这个：边界一圈顶点锁定后，相邻块的 LOD 接缝才会对齐。
    Status simplify_compact(const u32* tris, u64 tri_count,
                            const f64* verts, u64 vert_count,
                            u32 target_tri_count,
                            const u8* pinned,
                            std::vector<u32>& out_tris,
                            std::vector<f64>& out_verts);
};

} // namespace mvw