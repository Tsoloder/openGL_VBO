// 块调度实现：视锥剔除 + 屏幕空间误差选 LOD
#include "meshview/scheduler.h"

#include <cmath>

namespace mvw {

SchedulerStats::SchedulerStats() : visible(0), culled(0) {
    lod_counts[0] = lod_counts[1] = lod_counts[2] = 0;
}

// 从 view-proj 矩阵的第 0/1/2/3 行组合出 6 个裁剪平面（列主序）
Frustum frustum_from_viewproj(const Mat4& vp) {
    Frustum f;
    const float* m = vp.m;
    // 列主序矩阵的行 r 为：m[r], m[4+r], m[8+r], m[12+r]
    float rows[4][4];
    for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c)
            rows[r][c] = m[c * 4 + r];

    float planes[6][4];
    for (int c = 0; c < 4; ++c) {
        planes[0][c] = rows[3][c] + rows[0][c];   // left
        planes[1][c] = rows[3][c] - rows[0][c];   // right
        planes[2][c] = rows[3][c] + rows[1][c];   // bottom
        planes[3][c] = rows[3][c] - rows[1][c];   // top
        planes[4][c] = rows[3][c] + rows[2][c];   // near
        planes[5][c] = rows[3][c] - rows[2][c];   // far
    }

    for (int i = 0; i < 6; ++i) {
        const float a = planes[i][0], b = planes[i][1], c = planes[i][2], d = planes[i][3];
        const float len = std::sqrt(a * a + b * b + c * c);
        const float inv = len > 1e-9f ? 1.0f / len : 1.0f;
        f.n[i][0] = a * inv;
        f.n[i][1] = b * inv;
        f.n[i][2] = c * inv;
        f.d[i]    = d * inv;
    }
    return f;
}

bool frustum_contains_sphere(const Frustum& f, const Vec3f& c, f32 r) {
    for (int i = 0; i < 6; ++i) {
        const float dist = f.n[i][0] * c.x + f.n[i][1] * c.y + f.n[i][2] * c.z + f.d[i];
        if (dist < -r) return false;
    }
    return true;
}

// ---------------------------------------------------------------------------
BlockScheduler::BlockScheduler() {}

void BlockScheduler::set_blocks(const std::vector<BBox3d>& boxes) {
    items_.clear();
    items_.reserve(boxes.size());
    for (size_t i = 0; i < boxes.size(); ++i) {
        Item it;
        it.box = boxes[i];
        const Vec3d c = boxes[i].center();
        it.center = Vec3f((f32)c.x, (f32)c.y, (f32)c.z);
        // 空盒（块记录与实体表都没给 bbox）半径算 0，不能拿去剔除：
        // 包围盒缺失不等于几何缺失，剔掉就是整块消失。
        it.no_cull = boxes[i].empty();
        it.radius = (f32)boxes[i].radius();
        if (it.radius < 1e-6f) it.radius = 1e-6f;
        items_.push_back(it);
    }
}

void BlockScheduler::update(const Mat4& vp, const Vec3f& eye, int quality,
                            std::vector<LodRequest>& out) {
    out.clear();
    stats_ = SchedulerStats();
    if (items_.empty()) return;

    const Frustum fr = frustum_from_viewproj(vp);

    // LOD 阈值：块半径 / 距离。quality 越高，越倾向于用细节级。
    // 交互态（0）偏向粗，静止态（2）偏向细。
    const f32 hi[3] = { 0.55f, 0.30f, 0.18f };   // 超过即用 Full
    const f32 lo[3] = { 0.12f, 0.07f, 0.04f };   // 低于即用 Coarse

    const float q_hi = hi[quality < 0 ? 0 : (quality > 2 ? 2 : quality)];
    const float q_lo = lo[quality < 0 ? 0 : (quality > 2 ? 2 : quality)];

    out.reserve(items_.size());

    for (size_t i = 0; i < items_.size(); ++i) {
        const Item& it = items_[i];
        if (!it.no_cull && !frustum_contains_sphere(fr, it.center, it.radius)) {
            ++stats_.culled;
            continue;
        }
        ++stats_.visible;

        const float dx = it.center.x - eye.x;
        const float dy = it.center.y - eye.y;
        const float dz = it.center.z - eye.z;
        const float dist = std::sqrt(dx * dx + dy * dy + dz * dz);
        const float ratio = it.radius / (dist > 1e-6f ? dist : 1e-6f);

        LodRequest rq;
        rq.block = (u32)i;
        if (ratio >= q_hi)      rq.lod = kLodFull;
        else if (ratio >= q_lo) rq.lod = kLodMedium;
        else                    rq.lod = kLodCoarse;

        ++stats_.lod_counts[rq.lod];
        out.push_back(rq);
    }
}

} // namespace mvw