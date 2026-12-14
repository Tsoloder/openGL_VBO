// 块调度：视锥剔除 + 屏幕空间误差 LOD
#pragma once

#include "meshview/types.h"
#include "meshview/render_device.h"

#include <vector>

namespace mvw {

struct Frustum {
    // 6 个平面，法向朝内，p.x*n.x + ... + d >= 0 表示在内部
    f32 n[6][3];
    f32 d[6];
};

Frustum frustum_from_viewproj(const Mat4& vp);

bool frustum_contains_sphere(const Frustum& f, const Vec3f& c, f32 r);

enum {
    kLodCoarse = 0,   // 应急：外壳
    kLodMedium = 1,   // 交互
    kLodFull   = 2    // 补齐 / 静止
};

struct LodRequest {
    u32 block;
    u32 lod;
};

struct SchedulerStats {
    u32 visible;
    u32 culled;
    u32 lod_counts[3];
    SchedulerStats();
};

class BlockScheduler {
public:
    BlockScheduler();

    // 设置块包围盒（从包里读出来后一次性灌进来）
    void set_blocks(const std::vector<BBox3d>& boxes);

    // 每帧调用。eye 用于算距离，vp 用于剔除。
    // quality: 0=交互 1=补齐 2=静止，决定 LOD 的激进程度。
    void update(const Mat4& vp, const Vec3f& eye, int quality,
                std::vector<LodRequest>& out);

    const SchedulerStats& stats() const { return stats_; }

private:
    struct Item {
        BBox3d box;
        Vec3f  center;
        f32    radius;
        bool   no_cull;   // bbox 缺失：不参与视锥剔除
        Item() : radius(1e-6f), no_cull(false) {}
    };
    std::vector<Item> items_;
    SchedulerStats    stats_;
};

} // namespace mvw