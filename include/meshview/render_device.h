// 渲染设备接口 + 最小矩阵数学
//
// 约定：顶点格式固定 8 字节（u16 x3 归一化位置 + u16 法线占位），
// 位置在着色器里还原为 origin + q * extent。
//
// 第三轮显示需求（需求文档 §一）在这里落地：
//   - 光照 / 非光照两种着色（法线用屏幕空间导数求，无需离线算法线）
//   - 网格点六种形状（点精灵 + gl_PointCoord 裁剪，不改几何）
//   - 网格线 / 网格面轴向双色渐变
//   - 透明度（实体 / 透明两态）
//   - 按对象临时着色与临时显示状态
#pragma once

#include "meshview/types.h"
#include "meshview/gl_api.h"

namespace mvw {

struct Mat4 {
    float m[16];   // 列主序，与 GL 一致
};

Mat4 mat4_identity();
Mat4 mat4_mul(const Mat4& a, const Mat4& b);
Mat4 mat4_perspective(f32 fov_y_deg, f32 aspect, f32 znear, f32 zfar);
Mat4 mat4_look_at(const Vec3f& eye, const Vec3f& center, const Vec3f& up);

enum Primitive {
    kPrimTriangles = 0,
    kPrimLines     = 1,
    kPrimPoints    = 2
};

// 面着色模式。线框 / 实体线框由宿主决定是否再叠一层边几何。
enum ShadeMode {
    kShadeLit  = 0,   // 光照
    kShadeFlat = 1    // 非光照（平涂）
};

// 网格点形状：圆点、三角形、四边形、圆环、十字、菱形
enum PointShape {
    kPointDot      = 0,
    kPointTriangle = 1,
    kPointSquare   = 2,
    kPointRing     = 3,
    kPointCross    = 4,
    kPointDiamond  = 5
};

// 渐变轴。0 表示不渐变。
enum GradientAxis {
    kGradientOff = 0,
    kGradientX   = 1,
    kGradientY   = 2,
    kGradientZ   = 3
};

struct DrawStyle {
    f32    color[4];
    f32    color2[4];     // 渐变终点色
    int    shade;         // ShadeMode
    int    gradient;      // GradientAxis
    f32    grad_min[3];   // 渐变起点（世界坐标）
    f32    grad_max[3];   // 渐变终点
    int    point_shape;   // PointShape
    f32    point_size;    // 点像素尺寸
    f32    line_width;    // 线宽（有效范围取决于驱动，通常只有 1）
    f32    alpha;         // 0..1，独立于 color[3]
    bool   depth_write;   // 透明物体应关掉，避免遮挡自身体积
    bool   depth_test;
    int    scalar_mode;   // 0=不用顶点标量，1=彩虹云图（场值随顶点存）
    bool   wire_tri;      // 三角形以线框绘制（非结构网格没有边几何时用）
    bool   no_cull;       // 关背面剔除（非结构网格的面绕序不一定统一）
    // 云图值域过滤（需求 §二 6）：范围外的颜色压淡，用来突出“检查指标”区间
    int    filter_on;
    f32    filter_lo;
    f32    filter_hi;

    DrawStyle();
};

struct GeometryHandle {
    gl::GLuint vao;
    gl::GLuint vbo;
    gl::GLuint ibo;
    gl::GLuint index_count;
    gl::GLenum index_type;   // GL_UNSIGNED_SHORT / GL_UNSIGNED_INT
    Vec3f      origin;
    Vec3f      extent;
    GeometryHandle();
};

class RenderDevice {
public:
    RenderDevice();
    ~RenderDevice();

    // resolver 由平台窗口层提供（wglGetProcAddress / glXGetProcAddressARB）
    Status init(gl::ProcResolver resolver);

    bool ready() const { return ready_; }
    const gl::Api& api() const { return api_; }

    // 平台信息
    const char* gl_version() const { return version_; }
    const char* gl_renderer() const { return renderer_; }

    Status create_geometry(const void* verts, u64 vertex_bytes,
                           const void* indices, u64 index_bytes,
                           gl::GLenum index_type, GeometryHandle& out);

    // 复用另一个句柄的顶点缓冲（只建 VAO + IBO）。
    // 包里边的 5 级 stride、点记录都共享面 L0 的顶点，显存里也应该共享一份。
    // 注意：这样建出来的句柄不拥有 vbo，destroy_geometry 不会删它。
    Status create_geometry_shared(const GeometryHandle& src,
                                  const void* indices, u64 index_bytes,
                                  gl::GLenum index_type, GeometryHandle& out);

    void   destroy_geometry(GeometryHandle& h);

    void begin_frame(int width, int height, const f32 bg[4]);
    void set_view_proj(const Mat4& vp);

    // 旧接口：等价于默认样式的 draw_styled
    void draw(const GeometryHandle& h, Primitive prim, const f32 rgba[4]);
    void draw_styled(const GeometryHandle& h, Primitive prim, const DrawStyle& style);

    void end_frame();

    // 耗时统计（毫秒），由宿主每帧读取
    f64 last_frame_ms() const { return last_frame_ms_; }

private:
    RenderDevice(const RenderDevice&);
    RenderDevice& operator=(const RenderDevice&);

    gl::Api  api_;
    bool     ready_;
    gl::GLuint prog_;
    gl::GLint  u_mvp_;
    gl::GLint  u_origin_;
    gl::GLint  u_extent_;
    gl::GLint  u_color_;
    gl::GLint  u_color2_;
    gl::GLint  u_gradient_;
    gl::GLint  u_grad_min_;
    gl::GLint  u_grad_max_;
    gl::GLint  u_shade_;
    gl::GLint  u_point_shape_;
    gl::GLint  u_is_point_;
    gl::GLint  u_point_size_;
    gl::GLint  u_alpha_;
    gl::GLint  u_scalar_mode_;
    gl::GLint  u_filter_on_;
    gl::GLint  u_filter_lo_;
    gl::GLint  u_filter_hi_;
    f64      last_frame_ms_;
    f64      frame_start_;
    char     version_[256];
    char     renderer_[256];
};

} // namespace mvw