// GL 3.3 Core 渲染设备实现
#include "meshview/render_device.h"

#include <cmath>
#include <cstring>
#include <cstdio>

#ifndef GL_PROGRAM_POINT_SIZE
#define GL_PROGRAM_POINT_SIZE 0x8642
#endif

namespace mvw {

// ---------------------------------------------------------------------------
// 矩阵
// ---------------------------------------------------------------------------
Mat4 mat4_identity() {
    Mat4 r;
    for (int i = 0; i < 16; ++i) r.m[i] = 0.0f;
    r.m[0] = r.m[5] = r.m[10] = r.m[15] = 1.0f;
    return r;
}

Mat4 mat4_mul(const Mat4& a, const Mat4& b) {
    Mat4 r;
    for (int c = 0; c < 4; ++c) {
        for (int row = 0; row < 4; ++row) {
            float s = 0.0f;
            for (int k = 0; k < 4; ++k) s += a.m[k * 4 + row] * b.m[c * 4 + k];
            r.m[c * 4 + row] = s;
        }
    }
    return r;
}

Mat4 mat4_perspective(f32 fov_y_deg, f32 aspect, f32 znear, f32 zfar) {
    Mat4 r;
    for (int i = 0; i < 16; ++i) r.m[i] = 0.0f;
    const float f = 1.0f / std::tan(fov_y_deg * 3.14159265358979f / 360.0f);
    r.m[0]  = f / (aspect > 1e-6f ? aspect : 1.0f);
    r.m[5]  = f;
    r.m[10] = (zfar + znear) / (znear - zfar);
    r.m[11] = -1.0f;
    r.m[14] = (2.0f * zfar * znear) / (znear - zfar);
    return r;
}

Mat4 mat4_look_at(const Vec3f& eye, const Vec3f& center, const Vec3f& up) {
    float fx = center.x - eye.x, fy = center.y - eye.y, fz = center.z - eye.z;
    float fl = std::sqrt(fx * fx + fy * fy + fz * fz);
    if (fl < 1e-9f) fl = 1.0f;
    fx /= fl; fy /= fl; fz /= fl;

    float sx = fy * up.z - fz * up.y;
    float sy = fz * up.x - fx * up.z;
    float sz = fx * up.y - fy * up.x;
    float sl = std::sqrt(sx * sx + sy * sy + sz * sz);
    if (sl < 1e-9f) { sx = 1.0f; sy = 0.0f; sz = 0.0f; sl = 1.0f; }
    sx /= sl; sy /= sl; sz /= sl;

    const float ux = sy * fz - sz * fy;
    const float uy = sz * fx - sx * fz;
    const float uz = sx * fy - sy * fx;

    Mat4 r = mat4_identity();
    r.m[0] = sx;  r.m[4] = sy;  r.m[8]  = sz;
    r.m[1] = ux;  r.m[5] = uy;  r.m[9]  = uz;
    r.m[2] = -fx; r.m[6] = -fy; r.m[10] = -fz;
    r.m[12] = -(sx * eye.x + sy * eye.y + sz * eye.z);
    r.m[13] = -(ux * eye.x + uy * eye.y + uz * eye.z);
    r.m[14] =  (fx * eye.x + fy * eye.y + fz * eye.z);
    return r;
}

// ---------------------------------------------------------------------------
DrawStyle::DrawStyle()
    : shade(kShadeLit), gradient(kGradientOff), point_shape(kPointDot),
      point_size(4.0f), point_stride(1), line_width(1.0f), alpha(1.0f),
      depth_write(true), depth_test(true), scalar_mode(0), wire_tri(false), no_cull(false),
      dotted(0), dot_period(4.0f),
      filter_on(0), filter_lo(0.0f), filter_hi(1.0f),
      field_source(0), field_tex(0), cell_tex(0), node_tex(0),
      cell_base(0), node_base(0), field_lo(0.0f), field_span(1.0f) {
    color[0] = color[1] = color[2] = 0.75f; color[3] = 1.0f;
    color2[0] = color2[1] = color2[2] = 0.25f; color2[3] = 1.0f;
    grad_min[0] = grad_min[1] = grad_min[2] = 0.0f;
    grad_max[0] = grad_max[1] = grad_max[2] = 1.0f;
}

// ---------------------------------------------------------------------------
GeometryHandle::GeometryHandle()
    : vao(0), vbo(0), ibo(0), index_count(0),
      index_type(GL_UNSIGNED_INT), origin(), extent(1, 1, 1),
      seg(), index_offset(0) {}

// ---------------------------------------------------------------------------
static const char* kVS =
    "#version 330 core\n"
    "layout(location=0) in vec3 aQ;\n"          // 归一化后的 u16 位置
    "layout(location=1) in float aScalar;\n"    // 第 4 个 u16：云图用的场值（已归一化）
    "uniform mat4  uMVP;\n"
    "uniform vec3  uOrigin;\n"
    "uniform vec3  uExtent;\n"
    "uniform float uPointSize;\n"
    // 点抽稀：每 stride 个顶点只保留 1 个，其余推到裁剪空间外。
    // 1 = 不抽稀；只对点图元生效（非点图元由 draw_styled 统一传 1）。
    "uniform int   uPointStride;\n"
    // TBO 采样：节点场按 gl_VertexID（索引绘制时等于局部顶点号）查顶点→节点表
    "uniform int   uFieldSrc;\n"
    "uniform samplerBuffer  uFieldTex;\n"
    "uniform usamplerBuffer uVNodeTex;\n"
    "uniform int   uNodeBase;\n"
    "uniform float uFieldLo;\n"
    "uniform float uFieldSpan;\n"
    "out vec3 vWorld;\n"
    "out float vScalar;\n"
    "void main() {\n"
    "    if (uPointStride > 1 && (gl_VertexID % uPointStride) != 0) {\n"
    "        gl_Position = vec4(2.0, 2.0, 2.0, 1.0);\n"
    "        gl_PointSize = 0.0;\n"
    "        return;\n"
    "    }\n"
    "    vec3 p = uOrigin + aQ * uExtent;\n"
    "    vWorld = p;\n"
    "    float s = aScalar;\n"
    "    if (uFieldSrc == 2) {\n"
    "        uint gn = texelFetch(uVNodeTex, gl_VertexID + uNodeBase).r;\n"
    "        s = clamp((texelFetch(uFieldTex, int(gn)).r - uFieldLo)\n"
    "                  / max(uFieldSpan, 1e-20), 0.0, 1.0);\n"
    "    }\n"
    "    vScalar = s;\n"
    "    gl_Position = uMVP * vec4(p, 1.0);\n"
    "    gl_PointSize = uPointSize;\n"
    "}\n";

// 法线用屏幕空间导数求，等价于 flat 着色，不需要离线算法线。
// 点精灵形状在片元里按 gl_PointCoord 裁剪，几何量不变。
static const char* kFS =
    "#version 330 core\n"
    "in vec3 vWorld;\n"
    "in float vScalar;\n"
    "uniform vec4  uColor;\n"
    "uniform vec4  uColor2;\n"
    "uniform int   uGradient;\n"      // 0 off / 1 x / 2 y / 3 z
    "uniform vec3  uGradMin;\n"
    "uniform vec3  uGradMax;\n"
    "uniform int   uShade;\n"         // 0 lit / 1 flat
    "uniform int   uPointShape;\n"
    "uniform int   uIsPoint;\n"
    // 离散点线（需求 §一 7）：按屏幕像素做二维点阵裁剪，每 p×p 格只留左上 2×2。
    // 点图元由 draw_styled 统一传 uDotted=0，所以这里只走非点分支。
    "uniform int   uDotted;\n"
    "uniform float uDotPeriod;\n"
    "uniform float uAlpha;\n"
    "uniform int   uScalarMode;\n"      // 0 off / 1 rainbow
    "uniform int   uFilterOn;\n"
    "uniform float uFilterLo;\n"
    "uniform float uFilterHi;\n"
    // 单元场：gl_PrimitiveID 查三角形→单元，再查场值
    "uniform int   uFieldSrc;\n"
    "uniform samplerBuffer  uFieldTex;\n"
    "uniform usamplerBuffer uCellTex;\n"
    "uniform int   uCellBase;\n"
    "uniform float uFieldLo;\n"
    "uniform float uFieldSpan;\n"
    "out vec4 oColor;\n"
    "void main() {\n"
    "    if (uIsPoint != 0) {\n"
    "        vec2 c = gl_PointCoord * 2.0 - 1.0;\n"
    "        float r = length(c);\n"
    "        bool keep = true;\n"
    "        if (uPointShape == 0) {\n"
    "            keep = r <= 0.85;\n"
    "        } else if (uPointShape == 1) {\n"
    "            keep = (c.y <= 0.85) && (c.y >= -0.7) &&\n"
    "                   (abs(c.x) <= (0.9 - c.y) * 0.62);\n"
    "        } else if (uPointShape == 2) {\n"
    "            keep = abs(c.x) <= 0.72 && abs(c.y) <= 0.72;\n"
    "        } else if (uPointShape == 3) {\n"
    "            keep = r <= 0.92 && r >= 0.48;\n"
    "        } else if (uPointShape == 4) {\n"
    "            keep = r <= 0.95 && (abs(c.x) <= 0.22 || abs(c.y) <= 0.22);\n"
    "        } else if (uPointShape == 5) {\n"
    "            keep = abs(c.x) + abs(c.y) <= 0.95;\n"
    "        }\n"
    "        if (!keep) discard;\n"
    "    } else if (uDotted > 0) {\n"
    // 只在每个 p×p 格子的左上 2×2 保留：线变成规则点列。
    // 模运算与线方向无关，斜线上的点列会略偏斜，这是可接受的近似。
    "        float p = max(uDotPeriod, 2.0);\n"
    "        vec2 m = mod(floor(gl_FragCoord.xy), p);\n"
    "        if (m.x > 1.0 || m.y > 1.0) discard;\n"
    "    }\n"
    "    float scalar = vScalar;\n"
    "    if (uFieldSrc == 1) {\n"
    "        uint cell = texelFetch(uCellTex, uCellBase + gl_PrimitiveID).r;\n"
    "        scalar = clamp((texelFetch(uFieldTex, int(cell)).r - uFieldLo)\n"
    "                       / max(uFieldSpan, 1e-20), 0.0, 1.0);\n"
    "    }\n"
    "    vec3 base = uColor.rgb;\n"
    "    if (uGradient != 0) {\n"
    "        float v = (uGradient == 1) ? vWorld.x : ((uGradient == 2) ? vWorld.y : vWorld.z);\n"
    "        float lo = (uGradient == 1) ? uGradMin.x : ((uGradient == 2) ? uGradMin.y : uGradMin.z);\n"
    "        float hi = (uGradient == 1) ? uGradMax.x : ((uGradient == 2) ? uGradMax.y : uGradMax.z);\n"
    "        float t = (abs(hi - lo) > 1e-12) ? clamp((v - lo) / (hi - lo), 0.0, 1.0) : 0.0;\n"
    "        base = mix(uColor.rgb, uColor2.rgb, t);\n"
    "    }\n"
    "    float shade = 1.0;\n"
    "    if (uScalarMode == 1) {\n"
    "        float t = clamp(scalar, 0.0, 1.0);\n"
    "        if (t < 0.25)      base = mix(vec3(0.10,0.20,0.80), vec3(0.10,0.80,0.90), t / 0.25);\n"
    "        else if (t < 0.50) base = mix(vec3(0.10,0.80,0.90), vec3(0.20,0.85,0.25), (t - 0.25) / 0.25);\n"
    "        else if (t < 0.75) base = mix(vec3(0.20,0.85,0.25), vec3(0.98,0.85,0.15), (t - 0.50) / 0.25);\n"
    "        else               base = mix(vec3(0.98,0.85,0.15), vec3(0.90,0.15,0.10), (t - 0.75) / 0.25);\n"
    "        if (uFilterOn == 1 && (t < uFilterLo || t > uFilterHi)) {\n"
    "            base = mix(base, vec3(0.42, 0.44, 0.50), 0.85);\n"
    "        }\n"
    "    }\n"
    "    if (uShade == 0 && uIsPoint == 0) {\n"
    "        vec3 n = cross(dFdx(vWorld), dFdy(vWorld));\n"
    "        float l = length(n);\n"
    "        n = (l > 1e-20) ? n / l : vec3(0.0, 0.0, 1.0);\n"
    "        float d = abs(dot(n, normalize(vec3(0.35, 0.78, 0.52))));\n"
    "        shade = 0.28 + 0.72 * d;\n"
    "    }\n"
    "    oColor = vec4(base * shade, uColor.a * uAlpha);\n"
    "}\n";

static gl::GLuint compile_shader(const gl::Api& gl, gl::GLenum type, const char* src) {
    gl::GLuint s = gl.CreateShader(type);
    gl.ShaderSource(s, 1, &src, 0);
    gl.CompileShader(s);
    gl::GLint ok = 0;
    gl.GetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[1024] = { 0 };
        gl.GetShaderInfoLog(s, sizeof(log) - 1, 0, log);
        log_error("shader 编译失败: %s\n%s", log, src);
        gl.DeleteShader(s);
        return 0;
    }
    return s;
}

// ---------------------------------------------------------------------------
RenderDevice::RenderDevice()
    : ready_(false), prog_(0), u_mvp_(-1), u_origin_(-1), u_extent_(-1), u_color_(-1),
      u_color2_(-1), u_gradient_(-1), u_grad_min_(-1), u_grad_max_(-1), u_shade_(-1),
      u_point_shape_(-1), u_is_point_(-1), u_point_size_(-1), u_point_stride_(-1),
      u_dotted_(-1), u_dot_period_(-1),
      u_alpha_(-1),
      u_scalar_mode_(-1), u_filter_on_(-1), u_filter_lo_(-1), u_filter_hi_(-1),
      u_field_src_(-1), u_field_lo_(-1), u_field_span_(-1),
      u_cell_base_(-1), u_node_base_(-1),
      last_frame_ms_(0), frame_start_(0) {
    std::memset(&api_, 0, sizeof(api_));
    version_[0] = renderer_[0] = 0;
}

RenderDevice::~RenderDevice() {}

Status RenderDevice::init(gl::ProcResolver resolver) {
    const int missing = gl::load_api(api_, resolver);
    if (missing != 0) {
        log_error("GL 入口点缺失 %d 个，驱动可能低于 3.3", missing);
        return kUnsupported;
    }

    const gl::GLubyte* v = api_.GetString(GL_VERSION);
    const gl::GLubyte* r = api_.GetString(GL_RENDERER);
    std::snprintf(version_, sizeof(version_), "%s", v ? (const char*)v : "?");
    std::snprintf(renderer_, sizeof(renderer_), "%s", r ? (const char*)r : "?");

    gl::GLuint vs = compile_shader(api_, GL_VERTEX_SHADER, kVS);
    gl::GLuint fs = compile_shader(api_, GL_FRAGMENT_SHADER, kFS);
    if (!vs || !fs) return kUnsupported;

    prog_ = api_.CreateProgram();
    api_.AttachShader(prog_, vs);
    api_.AttachShader(prog_, fs);
    api_.LinkProgram(prog_);

    gl::GLint ok = 0;
    api_.GetProgramiv(prog_, GL_LINK_STATUS, &ok);
    if (!ok) {
        char log[1024] = { 0 };
        api_.GetProgramInfoLog(prog_, sizeof(log) - 1, 0, log);
        log_error("program 链接失败: %s", log);
        return kUnsupported;
    }

    u_mvp_         = api_.GetUniformLocation(prog_, "uMVP");
    u_origin_      = api_.GetUniformLocation(prog_, "uOrigin");
    u_extent_      = api_.GetUniformLocation(prog_, "uExtent");
    u_color_       = api_.GetUniformLocation(prog_, "uColor");
    u_color2_      = api_.GetUniformLocation(prog_, "uColor2");
    u_gradient_    = api_.GetUniformLocation(prog_, "uGradient");
    u_grad_min_    = api_.GetUniformLocation(prog_, "uGradMin");
    u_grad_max_    = api_.GetUniformLocation(prog_, "uGradMax");
    u_shade_       = api_.GetUniformLocation(prog_, "uShade");
    u_point_shape_ = api_.GetUniformLocation(prog_, "uPointShape");
    u_is_point_    = api_.GetUniformLocation(prog_, "uIsPoint");
    u_point_size_  = api_.GetUniformLocation(prog_, "uPointSize");
    u_point_stride_ = api_.GetUniformLocation(prog_, "uPointStride");
    u_dotted_      = api_.GetUniformLocation(prog_, "uDotted");
    u_dot_period_  = api_.GetUniformLocation(prog_, "uDotPeriod");
    u_alpha_       = api_.GetUniformLocation(prog_, "uAlpha");
    u_scalar_mode_ = api_.GetUniformLocation(prog_, "uScalarMode");
    u_filter_on_   = api_.GetUniformLocation(prog_, "uFilterOn");
    u_filter_lo_   = api_.GetUniformLocation(prog_, "uFilterLo");
    u_filter_hi_   = api_.GetUniformLocation(prog_, "uFilterHi");
    u_field_src_   = api_.GetUniformLocation(prog_, "uFieldSrc");
    u_field_lo_    = api_.GetUniformLocation(prog_, "uFieldLo");
    u_field_span_  = api_.GetUniformLocation(prog_, "uFieldSpan");
    u_cell_base_   = api_.GetUniformLocation(prog_, "uCellBase");
    u_node_base_   = api_.GetUniformLocation(prog_, "uNodeBase");

    // 采样器固定绑到 3/4/5 号纹理单元，绘制时只换纹理对象
    api_.UseProgram(prog_);
    api_.Uniform1i(api_.GetUniformLocation(prog_, "uFieldTex"), 3);
    api_.Uniform1i(api_.GetUniformLocation(prog_, "uCellTex"), 4);
    api_.Uniform1i(api_.GetUniformLocation(prog_, "uVNodeTex"), 5);

    api_.DeleteShader(vs);
    api_.DeleteShader(fs);

    ready_ = true;
    // 两个池分开开：静态驻留数据进显存，临时草稿走主存 pinned 映射。
    // 临时池起步小，切片这类几何量随网格规模变，按需长。
    pool_static_.init(this, kPoolStatic, 32u << 20);
    pool_scratch_.init(this, kPoolScratch, 4u << 20);
    log_info("GL ready: %s | %s", renderer_, version_);
    return kOk;
}

void RenderDevice::shutdown_pools() {
    pool_static_.shutdown();
    pool_scratch_.shutdown();
}

// ---------------------------------------------------------------------------
// 几何池化：所有几何字节落在池的 slab 里，VAO 只记录段偏移。
// 删一段就是标墓碑，不产生任何 buffer 生命周期开销。
// ---------------------------------------------------------------------------
Status RenderDevice::build_vao(GeomPool& pool, const GeomSeg& seg, const SegPlace& place,
                               u64 index_count, gl::GLenum index_type,
                               GeometryHandle& out) {
    if (!ready_) return kInvalidArg;
    const gl::GLuint vbuf = pool.vbo_of(seg);
    if (!vbuf) return kInvalidArg;

    api_.GenVertexArrays(1, &out.vao);
    api_.BindVertexArray(out.vao);

    // 顶点缓冲是池的 slab，段在里面的起始偏移进 attrib pointer
    api_.BindBuffer(GL_ARRAY_BUFFER, vbuf);
    api_.EnableVertexAttribArray(0);
    api_.VertexAttribPointer(0, 3, GL_UNSIGNED_SHORT, GL_TRUE, 8,
                             (const void*)(std::size_t)place.v_off);
    // 第 4 个 u16：归一化的场值（云图用），没有场数据时是 0
    api_.EnableVertexAttribArray(1);
    api_.VertexAttribPointer(1, 1, GL_UNSIGNED_SHORT, GL_TRUE, 8,
                             (const void*)(std::size_t)(place.v_off + 6));

    out.vbo = vbuf;
    out.ibo = 0;
    out.index_offset = 0;
    out.index_type = index_type;
    out.index_count = (gl::GLuint)index_count;
    out.seg = seg;

    if (place.i_bytes) {
        // 索引进池后，数据起点不再是 0，DrawElements 靠 index_offset 定位
        const gl::GLuint ibuf = pool.ibo_of(seg);
        api_.BindBuffer(GL_ELEMENT_ARRAY_BUFFER, ibuf);
        out.ibo = ibuf;
        out.index_offset = place.i_off;
    }

    api_.BindVertexArray(0);
    api_.BindBuffer(GL_ARRAY_BUFFER, 0);
    // 把 VAO 名字交给池：compact 改段偏移时要重新配置它
    pool.attach_vao(seg, out.vao, index_type);
    return kOk;
}

Status RenderDevice::create_in(GeomPool& pool, const void* verts, u64 vertex_bytes,
                               const void* indices, u64 index_bytes,
                               gl::GLenum index_type, GeometryHandle& out) {
    if (!ready_) return kInvalidArg;
    if (!verts || vertex_bytes == 0) return kInvalidArg;

    GeomSeg seg;
    SegPlace place;
    const Status st = pool.alloc(verts, vertex_bytes, indices, index_bytes, seg, place);
    if (st != kOk) return st;

    // 索引条数：有索引时按索引宽度算，没索引时按顶点数（DrawArrays）
    u64 count = 0;
    if (place.i_bytes) {
        const u32 esz = (index_type == GL_UNSIGNED_SHORT) ? 2u : 4u;
        count = place.i_bytes / esz;
    } else {
        count = vertex_bytes / 8;
    }

    GeometryHandle tmp;
    if (build_vao(pool, seg, place, count, index_type, tmp) != kOk) {
        pool.release(seg);
        return kOutOfMemory;
    }
    out = tmp;
    return kOk;
}

Status RenderDevice::create_geometry(const void* verts, u64 vertex_bytes,
                                     const void* indices, u64 index_bytes,
                                     gl::GLenum index_type, GeometryHandle& out) {
    return create_in(pool_static_, verts, vertex_bytes, indices, index_bytes,
                     index_type, out);
}

Status RenderDevice::create_geometry_scratch(const void* verts, u64 vertex_bytes,
                                            const void* indices, u64 index_bytes,
                                            gl::GLenum index_type, GeometryHandle& out) {
    return create_in(pool_scratch_, verts, vertex_bytes, indices, index_bytes,
                     index_type, out);
}

Status RenderDevice::reset_scratch() {
    if (!ready_) return kInvalidArg;
    return pool_scratch_.reset();
}

Status RenderDevice::compact_static() {
    if (!ready_) return kInvalidArg;
    return pool_static_.compact();
}

u64 RenderDevice::index_offset_of(const GeometryHandle& h) const {
    if (h.seg.null()) return h.index_offset;
    if (h.seg.pool == (u32)kPoolScratch) return pool_scratch_.index_offset_of(h.seg);
    return pool_static_.index_offset_of(h.seg);
}

// ---------------------------------------------------------------------------
// 纹理缓冲：场值与索引表放这里。上传后内容不变，切换变量只重新绑定纹理。
// ---------------------------------------------------------------------------
bool RenderDevice::create_tbo(const void* data, u64 bytes, gl::GLenum fmt, Tbo& out) {
    if (!ready_ || !data || bytes == 0) return false;
    gl::GLuint buf = 0, tex = 0;
    api_.GenBuffers(1, &buf);
    if (!buf) return false;
    api_.BindBuffer(GL_TEXTURE_BUFFER, buf);
    api_.BufferData(GL_TEXTURE_BUFFER, (gl::GLsizeiptr)bytes, data, GL_STATIC_DRAW);
    api_.GenTextures(1, &tex);
    if (!tex) {
        api_.DeleteBuffers(1, &buf);
        api_.BindBuffer(GL_TEXTURE_BUFFER, 0);
        return false;
    }
    api_.BindTexture(GL_TEXTURE_BUFFER, tex);
    api_.TexBuffer(GL_TEXTURE_BUFFER, fmt, buf);
    api_.BindTexture(GL_TEXTURE_BUFFER, 0);
    api_.BindBuffer(GL_TEXTURE_BUFFER, 0);
    out.tex = tex;
    out.buf = buf;
    out.bytes = bytes;
    return true;
}

bool RenderDevice::update_tbo(Tbo& t, const void* data, u64 bytes, u64 offset) {
    if (!ready_ || t.buf == 0 || !data || bytes == 0) return false;
    // 先减再比，避免 offset+bytes 在 u64 上溢出
    if (offset > t.bytes || bytes > t.bytes - offset) return false;
    api_.BindBuffer(GL_TEXTURE_BUFFER, t.buf);
    api_.BufferSubData(GL_TEXTURE_BUFFER, (gl::GLintptr)offset, (gl::GLsizeiptr)bytes, data);
    api_.BindBuffer(GL_TEXTURE_BUFFER, 0);
    return true;
}

void RenderDevice::destroy_tbo(Tbo& t) {
    if (ready_) {
        if (t.tex) api_.DeleteTextures(1, &t.tex);
        if (t.buf) api_.DeleteBuffers(1, &t.buf);
    }
    t = Tbo();
}

Status RenderDevice::create_geometry_shared(const GeometryHandle& src,
                                            const void* indices, u64 index_bytes,
                                            gl::GLenum index_type, GeometryHandle& out) {
    if (!ready_ || src.seg.null()) return kInvalidArg;

    GeomPool& pool = (src.seg.pool == (u32)kPoolScratch) ? pool_scratch_ : pool_static_;
    GeomSeg seg;
    SegPlace place;
    const Status st = pool.alloc_shared(src.seg, indices, index_bytes, seg, place);
    if (st != kOk) return st;

    u64 count = 0;
    if (place.i_bytes) {
        const u32 esz = (index_type == GL_UNSIGNED_SHORT) ? 2u : 4u;
        count = place.i_bytes / esz;
    } else {
        count = place.v_bytes / 8;
    }

    GeometryHandle tmp;
    if (build_vao(pool, seg, place, count, index_type, tmp) != kOk) {
        pool.release(seg);
        return kOutOfMemory;
    }
    out = tmp;
    return kOk;
}

void RenderDevice::destroy_geometry(GeometryHandle& h) {
    if (ready_) {
        if (h.vao) api_.DeleteVertexArrays(1, &h.vao);
        if (!h.seg.null()) {
            if (h.seg.pool == (u32)kPoolStatic) {
                pool_static_.detach_vao(h.seg);
                pool_static_.release(h.seg);
            } else if (h.seg.pool == (u32)kPoolScratch) {
                pool_scratch_.detach_vao(h.seg);
                pool_scratch_.release(h.seg);
            }
        }
    }
    h = GeometryHandle();
}

void RenderDevice::begin_frame(int width, int height, const f32 bg[4]) {
    if (!ready_) return;
    frame_start_ = now_seconds();
    api_.Viewport(0, 0, width, height);
    api_.ClearColor(bg[0], bg[1], bg[2], bg[3]);
    api_.Clear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    api_.Enable(GL_DEPTH_TEST);
    api_.DepthFunc(GL_LESS);
    api_.DepthMask(GL_TRUE);
    api_.Enable(GL_CULL_FACE);
    api_.CullFace(GL_BACK);
    api_.FrontFace(GL_CCW);
    api_.Enable(GL_PROGRAM_POINT_SIZE);   // 让 gl_PointSize 生效
    api_.UseProgram(prog_);
}

void RenderDevice::set_view_proj(const Mat4& vp) {
    if (!ready_) return;
    api_.UniformMatrix4fv(u_mvp_, 1, GL_FALSE, vp.m);
}

void RenderDevice::draw(const GeometryHandle& h, Primitive prim, const f32 rgba[4]) {
    DrawStyle st;
    st.color[0] = rgba[0]; st.color[1] = rgba[1];
    st.color[2] = rgba[2]; st.color[3] = rgba[3];
    st.alpha = rgba[3];
    draw_styled(h, prim, st);
}

void RenderDevice::draw_styled(const GeometryHandle& h, Primitive prim,
                               const DrawStyle& style) {
    if (!ready_ || h.vao == 0) return;

    api_.UseProgram(prog_);
    api_.Uniform3f(u_origin_, h.origin.x, h.origin.y, h.origin.z);
    api_.Uniform3f(u_extent_, h.extent.x, h.extent.y, h.extent.z);
    api_.Uniform4f(u_color_, style.color[0], style.color[1], style.color[2], style.color[3]);
    api_.Uniform4f(u_color2_, style.color2[0], style.color2[1], style.color2[2], style.color2[3]);
    api_.Uniform1i(u_gradient_, style.gradient);
    api_.Uniform3f(u_grad_min_, style.grad_min[0], style.grad_min[1], style.grad_min[2]);
    api_.Uniform3f(u_grad_max_, style.grad_max[0], style.grad_max[1], style.grad_max[2]);
    api_.Uniform1i(u_shade_, style.shade);
    api_.Uniform1i(u_point_shape_, style.point_shape);
    api_.Uniform1i(u_is_point_, prim == kPrimPoints ? 1 : 0);
    api_.Uniform1f(u_point_size_, style.point_size > 0.0f ? style.point_size : 4.0f);
    // 非点图元永远 stride=1，避免线框/三角形被抽稀逻辑误伤
    api_.Uniform1i(u_point_stride_,
                   (prim == kPrimPoints && style.point_stride > 1) ? style.point_stride : 1);
    // 离散点只对线生效：点有自己的形状裁剪，面不能被打洞。
    // 这里必须显式给 0，否则上一次画线留下的值会残留到面/点上。
    api_.Uniform1i(u_dotted_, (prim == kPrimLines) ? style.dotted : 0);
    api_.Uniform1f(u_dot_period_, style.dot_period > 0.0f ? style.dot_period : 4.0f);
    api_.Uniform1f(u_alpha_, style.alpha);
    api_.Uniform1i(u_scalar_mode_, style.scalar_mode);
    api_.Uniform1i(u_filter_on_, style.filter_on);
    api_.Uniform1f(u_filter_lo_, style.filter_lo);
    api_.Uniform1f(u_filter_hi_, style.filter_hi);
    api_.Uniform1i(u_field_src_, style.field_source);
    api_.Uniform1f(u_field_lo_, style.field_lo);
    api_.Uniform1f(u_field_span_, style.field_span);
    api_.Uniform1i(u_cell_base_, (gl::GLint)style.cell_base);
    api_.Uniform1i(u_node_base_, (gl::GLint)style.node_base);

    // TBO 采样：3 号场值、4 号三角形→单元、5 号顶点→节点。
    // 这里只换纹理对象，几何与顶点数据完全不动，变量切换是亚毫秒级。
    if (style.field_source != 0) {
        if (style.field_tex) {
            api_.ActiveTexture((gl::GLenum)(GL_TEXTURE0 + 3));
            api_.BindTexture(GL_TEXTURE_BUFFER, style.field_tex);
        }
        if (style.field_source == 1 && style.cell_tex) {
            api_.ActiveTexture((gl::GLenum)(GL_TEXTURE0 + 4));
            api_.BindTexture(GL_TEXTURE_BUFFER, style.cell_tex);
        }
        if (style.field_source == 2 && style.node_tex) {
            api_.ActiveTexture((gl::GLenum)(GL_TEXTURE0 + 5));
            api_.BindTexture(GL_TEXTURE_BUFFER, style.node_tex);
        }
        api_.ActiveTexture(GL_TEXTURE0);
    }

    gl::GLenum mode = GL_TRIANGLES;
    if (prim == kPrimLines)  mode = GL_LINES;
    if (prim == kPrimPoints) mode = GL_POINTS;

    // 三角形线框：非结构网格没有单独的边几何，把面本身画成线就能看到三角划分
    const bool wire = (prim == kPrimTriangles) && style.wire_tri;
    if (api_.PolygonMode) {
        api_.PolygonMode(GL_FRONT_AND_BACK, wire ? GL_LINE : GL_FILL);
    }

    if (style.depth_test) api_.Enable(GL_DEPTH_TEST);
    else                  api_.Disable(GL_DEPTH_TEST);
    api_.DepthMask(style.depth_write ? GL_TRUE : GL_FALSE);

    if (style.alpha < 0.999f) {
        api_.Enable(GL_BLEND);
        api_.BlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    } else {
        api_.Disable(GL_BLEND);
    }

    if (prim == kPrimPoints) {
        api_.Disable(GL_CULL_FACE);
        api_.PolygonOffset(0.0f, 0.0f);
    } else if (prim == kPrimLines) {
        api_.Disable(GL_CULL_FACE);
        // 线与它所在的面共面，深度值相等。用 GL_LESS 时共面的线会成段被面吃掉，
        // 表现为线条断口。线段用 GL_LEQUAL 才能稳定盖在面上。
        api_.DepthFunc(GL_LEQUAL);
        api_.Enable(GL_POLYGON_OFFSET_LINE);
        api_.PolygonOffset(-1.0f, -2.0f);
        if (style.line_width > 0.0f) api_.LineWidth(style.line_width);
    } else {
        if (style.no_cull) api_.Disable(GL_CULL_FACE);
        else               api_.Enable(GL_CULL_FACE);
        api_.Enable(GL_POLYGON_OFFSET_FILL);
        api_.PolygonOffset(1.0f, 2.0f);
    }

    api_.BindVertexArray(h.vao);
    if (h.ibo) {
        // 索引起点问池要。compact 之后 handle 里的旧值会过期。
        api_.DrawElements(mode, (gl::GLsizei)h.index_count, h.index_type,
                          (const void*)(std::size_t)index_offset_of(h));
    } else {
        api_.DrawArrays(mode, 0, (gl::GLsizei)h.index_count);
    }
    api_.BindVertexArray(0);

    // 状态复位，避免污染下一次绘制
    if (api_.PolygonMode) api_.PolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    api_.DepthFunc(GL_LESS);
    api_.DepthMask(GL_TRUE);
    api_.Disable(GL_BLEND);
}

void RenderDevice::end_frame() {
    if (!ready_) return;
    api_.Disable(GL_POLYGON_OFFSET_FILL);
    api_.Disable(GL_POLYGON_OFFSET_LINE);
    api_.Flush();
    last_frame_ms_ = (now_seconds() - frame_start_) * 1000.0;
}

} // namespace mvw