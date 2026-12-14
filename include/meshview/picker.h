// GPU ID 缓冲拾取
//
// 为什么不用 CPU 射线：射线打到的是包围盒，落到哪个三角形/线段/节点还得再加一层
// BVH；而"透过线框面拾取""单元级选择"要求的是像素级的最近图元。离屏渲染一遍 ID
// 是最直接的做法：谁最后写进这个像素，谁就是用户看到的东西。
//
// 编码（32 位，RGBA8 小端）：
//   bit 30-31  kind   1=面 2=线 3=点，0 表示空像素
//   bit 18-29  block  块号，12 位（4096 块）
//   bit  0-17  prim   块内图元号（gl_PrimitiveID），18 位
//
// 注意：
//   1. QOpenGLWidget 的默认帧缓冲不是 0，必须保存并恢复 GL_FRAMEBUFFER_BINDING。
//   2. GL_DITHER 会把 id 的字节值搅掉，渲染期间必须关掉。
#pragma once

#include "meshview/types.h"
#include "meshview/gl_api.h"
#include "meshview/render_device.h"

#include <vector>

namespace mvw {

enum PickGeomKind {
    kPickGeomNone  = 0,
    kPickGeomFace  = 1,
    kPickGeomEdge  = 2,
    kPickGeomPoint = 3
};

struct PickHitId {
    bool hit;
    int  kind;     // PickGeomKind
    u32  block;
    u32  prim;     // 块内图元序号：面=三角形号，线=线段号，点=顶点号
    f32  depth;    // 窗口坐标深度 0..1，用来与块级命中比远近
    PickHitId();
};

class Picker {
public:
    Picker();
    ~Picker();

    Status init(const gl::Api& api);
    void   destroy();
    bool   ready() const { return ready_; }
    const char* last_error() const { return err_; }

    // 开始一次拾取渲染（w/h 是像素尺寸，vp 与主渲染用同一个视图投影矩阵）
    Status begin(int w, int h, const Mat4& vp);

    // 面是否做背面剔除。必须与主渲染保持一致，否则「看到的」和「拾到的」不是同一批面。
    // 默认关闭：CFD 边界面的绕序来自求解器/CGNS 文件，并不保证统一朝外。
    void   set_cull_faces(bool on) { cull_faces_ = on; }

    // 逐对象提交。几何与主渲染共用同一批 VAO，不需要重建。
    // index_offset 必须由调用方从池里现查：池紧凑之后 handle 里的旧值会过期。
    void   submit(const GeometryHandle& h, Primitive prim, int kind, u32 block,
                  u64 index_offset);

    // 读回一个像素并解码，同时恢复帧缓冲与视口
    bool   end(int px, int py, PickHitId& out);

    // 带容差的读回：在 (2r+1)² 邻域里找离采样点最近的非空像素。
    // 中心命中就直接用中心的，容差只在落空时生效；
    // 否则点面的时候会被旁边的线抢走。
    bool   end_near(int px, int py, int r, PickHitId& out);

    // 读回一整个矩形（窗口坐标，原点左上），返回去重前的 id 列表。
    // 框选靠它：真正被框住的像素才算命中，不再是包围盒相交。
    bool   read_region(int x, int y, int w, int h, std::vector<u32>& ids);
private:
    Picker(const Picker&);
    Picker& operator=(const Picker&);

    Status ensure_target(int w, int h);
    void   release_target();
    void   restore_state();

    gl::Api    api_;
    bool       api_ok_;
    bool       ready_;
    bool       in_pass_;
    bool       cull_faces_;
    gl::GLuint fbo_;
    gl::GLuint color_tex_;
    gl::GLuint depth_rb_;
    int        width_;
    int        height_;
    gl::GLuint prog_;
    gl::GLint  u_mvp_;
    gl::GLint  u_origin_;
    gl::GLint  u_extent_;
    gl::GLint  u_kind_;
    gl::GLint  u_block_;
    gl::GLint  prev_fbo_;
    gl::GLint  prev_viewport_[4];
    char       err_[256];
};

} // namespace mvw