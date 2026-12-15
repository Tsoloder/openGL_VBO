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
#include "meshview/geom_pool.h"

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
    // 点抽稀步长：只在 kPrimPoints 生效。GPU 端按 gl_VertexID % stride 丢弃，
    // 用于远景百万点场景，避免点云把整屏铺满（CPU 数据不动）。
    int    point_stride;
    f32    line_width;    // 线宽（有效范围取决于驱动，通常只有 1）
    f32    alpha;         // 0..1，独立于 color[3]
    bool   depth_write;   // 透明物体应关掉，避免遮挡自身体积
    bool   depth_test;
    int    scalar_mode;   // 0=不用顶点标量，1=彩虹云图
    bool   wire_tri;      // 三角形以线框绘制（非结构网格没有边几何时用）
    bool   no_cull;       // 关背面剔除（非结构网格的面绕序不一定统一）
    // 离散点线（需求 §一 7）：非点图元按屏幕像素做二维点阵裁剪。
    // dotted=0 关闭；dot_period 是点阵周期（像素），每 p×p 格只留左上 2×2。
    // 只应在 kPrimLines 上开，draw_styled 对点/面统一传 0。
    int    dotted;
    f32    dot_period;
    // 云图值域过滤（需求 §二 6）：范围外的颜色压淡，用来突出“检查指标”区间
    int    filter_on;
    f32    filter_lo;
    f32    filter_hi;
    // TBO 采样源：单元场走 gl_PrimitiveID 查三角形→单元，节点场走 gl_VertexID
    // 查顶点→节点。source=0 时回到顶点属性里烘好的标量。
    int         field_source;
    gl::GLuint  field_tex;    // R32F，场值
    gl::GLuint  cell_tex;     // R32UI，三角形→单元
    gl::GLuint  node_tex;     // R32UI，顶点→节点
    mvw::u32    cell_base;    // 本记录在三角形表里的起点
    mvw::u32    node_base;    // 本块在顶点→节点表里的起点
    f32         field_lo;
    f32         field_span;

    DrawStyle();
};

// 纹理缓冲对象。场数据与索引表都放这里，切换变量只换纹理，不动几何。
struct Tbo {
    gl::GLuint tex;
    gl::GLuint buf;
    u64        bytes;
    Tbo() : tex(0), buf(0), bytes(0) {}
    bool valid() const { return tex != 0; }
};

// 一个可绘制项。几何字节归池所有，变换（origin/extent）与索引范围属于这一项本身。
// 结构里没有"拥有"的 buffer：vbo/ibo 只是记录来源，删的时候由池释放。
struct GeometryHandle {
    gl::GLuint vao;
    gl::GLuint vbo;
    gl::GLuint ibo;
    gl::GLuint index_count;
    gl::GLenum index_type;   // GL_UNSIGNED_SHORT / GL_UNSIGNED_INT
    Vec3f      origin;
    Vec3f      extent;
    GeomSeg    seg;          // 池里的段身份
    u64        index_offset; // DrawElements 的字节偏移（索引进池后不再是 0）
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

    // 长期驻留的几何走静态池：GL_STATIC_DRAW，删除后空间进空洞链表供复用
    Status create_geometry(const void* verts, u64 vertex_bytes,
                           const void* indices, u64 index_bytes,
                           gl::GLenum index_type, GeometryHandle& out);

    // 复用另一个句柄的顶点缓冲（只建 VAO + 索引）。
    // 包里边的 5 级 stride、点记录都共享面 L0 的顶点，显存里也应该共享一份。
    Status create_geometry_shared(const GeometryHandle& src,
                                  const void* indices, u64 index_bytes,
                                  gl::GLenum index_type, GeometryHandle& out);

    // 临时几何走草稿池：GL_STREAM_DRAW，整体 reset 复用，不回收单个对象。
    // 切片 / 联动边 / 法线 / 极点这类每帧可能重建的东西放这里。
    Status create_geometry_scratch(const void* verts, u64 vertex_bytes,
                                   const void* indices, u64 index_bytes,
                                   gl::GLenum index_type, GeometryHandle& out);
    // 草稿池写指针归零。调用前要把所有草稿句柄的 VAO 删掉。
    Status reset_scratch();
    // 静态池段级紧凑（碎片回收）。低频操作。
    Status compact_static();
    // 段当前的真实索引偏移。compact 会改它，故不要拿 handle 里的旧值。
    u64    index_offset_of(const GeometryHandle& h) const;

    // 归还一段几何。按句柄里的 seg 判断归哪个池。
    void   destroy_geometry(GeometryHandle& h);

    GeomPool& pool_static()  { return pool_static_; }
    GeomPool& pool_scratch() { return pool_scratch_; }
    // 上下文还在时调用，否则池里的 buffer 泄漏在驱动里
    void   shutdown_pools();

    void begin_frame(int width, int height, const f32 bg[4]);
    void set_view_proj(const Mat4& vp);

    // 旧接口：等价于默认样式的 draw_styled
    void draw(const GeometryHandle& h, Primitive prim, const f32 rgba[4]);
    void draw_styled(const GeometryHandle& h, Primitive prim, const DrawStyle& style);

    void end_frame();

    // ---- 纹理缓冲（TBO）----
    // fmt 用 GL_R32F（场值）或 GL_R32UI（索引表）。上传后不可变，
    // 换内容就重建一个。调用时必须已有当前上下文。
    bool create_tbo(const void* data, u64 bytes, gl::GLenum fmt, Tbo& out);
    void destroy_tbo(Tbo& t);

    // 就地更新 TBO 的一段（局部改场值，不重建纹理）。
    // create_tbo 结束时缓冲是解绑的，所以这里自己重新绑定。
    // t.buf==0 / data==0 / bytes==0 / 越界 一律返回 false，不碰 GL。
    // 调用时必须已有当前上下文。
    bool update_tbo(Tbo& t, const void* data, u64 bytes, u64 offset);

    // 耗时统计（毫秒），由宿主每帧读取
    f64 last_frame_ms() const { return last_frame_ms_; }

private:
    RenderDevice(const RenderDevice&);
    RenderDevice& operator=(const RenderDevice&);

    // 两个池共用的建 VAO 流程：把池里的 slab buffer 按段偏移绑进 VAO
    Status build_vao(GeomPool& pool, const GeomSeg& seg, const SegPlace& place,
                     u64 index_count, gl::GLenum index_type, GeometryHandle& out);
    // 两个池共用的分配 + 上传 + 建 VAO
    Status create_in(GeomPool& pool, const void* verts, u64 vertex_bytes,
                     const void* indices, u64 index_bytes,
                     gl::GLenum index_type, GeometryHandle& out);

    GeomPool pool_static_;
    GeomPool pool_scratch_;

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
    gl::GLint  u_point_stride_;
    gl::GLint  u_dotted_;
    gl::GLint  u_dot_period_;
    gl::GLint  u_alpha_;
    gl::GLint  u_scalar_mode_;
    gl::GLint  u_filter_on_;
    gl::GLint  u_filter_lo_;
    gl::GLint  u_filter_hi_;
    gl::GLint  u_field_src_;
    gl::GLint  u_field_lo_;
    gl::GLint  u_field_span_;
    gl::GLint  u_cell_base_;
    gl::GLint  u_node_base_;
    f64      last_frame_ms_;
    f64      frame_start_;
    char     version_[256];
    char     renderer_[256];
};

} // namespace mvw