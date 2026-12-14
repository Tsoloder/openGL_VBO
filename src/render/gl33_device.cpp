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
      point_size(4.0f), line_width(1.0f), alpha(1.0f),
      depth_write(true), depth_test(true), scalar_mode(0), wire_tri(false), no_cull(false),
      filter_on(0), filter_lo(0.0f), filter_hi(1.0f) {
    color[0] = color[1] = color[2] = 0.75f; color[3] = 1.0f;
    color2[0] = color2[1] = color2[2] = 0.25f; color2[3] = 1.0f;
    grad_min[0] = grad_min[1] = grad_min[2] = 0.0f;
    grad_max[0] = grad_max[1] = grad_max[2] = 1.0f;
}

// ---------------------------------------------------------------------------
GeometryHandle::GeometryHandle()
    : vao(0), vbo(0), ibo(0), index_count(0),
      index_type(GL_UNSIGNED_INT), origin(), extent(1, 1, 1) {}

// ---------------------------------------------------------------------------
static const char* kVS =
    "#version 330 core\n"
    "layout(location=0) in vec3 aQ;\n"          // 归一化后的 u16 位置
    "layout(location=1) in float aScalar;\n"    // 第 4 个 u16：云图用的场值（已归一化）
    "uniform mat4  uMVP;\n"
    "uniform vec3  uOrigin;\n"
    "uniform vec3  uExtent;\n"
    "uniform float uPointSize;\n"
    "out vec3 vWorld;\n"
    "out float vScalar;\n"
    "void main() {\n"
    "    vec3 p = uOrigin + aQ * uExtent;\n"
    "    vWorld = p;\n"
    "    vScalar = aScalar;\n"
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
    "uniform float uAlpha;\n"
    "uniform int   uScalarMode;\n"      // 0 off / 1 rainbow
    "uniform int   uFilterOn;\n"
    "uniform float uFilterLo;\n"
    "uniform float uFilterHi;\n"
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
    "        float t = clamp(vScalar, 0.0, 1.0);\n"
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
      u_point_shape_(-1), u_is_point_(-1), u_point_size_(-1), u_alpha_(-1),
      u_scalar_mode_(-1), u_filter_on_(-1), u_filter_lo_(-1), u_filter_hi_(-1),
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
    u_alpha_       = api_.GetUniformLocation(prog_, "uAlpha");
    u_scalar_mode_ = api_.GetUniformLocation(prog_, "uScalarMode");
    u_filter_on_   = api_.GetUniformLocation(prog_, "uFilterOn");
    u_filter_lo_   = api_.GetUniformLocation(prog_, "uFilterLo");
    u_filter_hi_   = api_.GetUniformLocation(prog_, "uFilterHi");

    api_.DeleteShader(vs);
    api_.DeleteShader(fs);

    ready_ = true;
    log_info("GL ready: %s | %s", renderer_, version_);
    return kOk;
}

Status RenderDevice::create_geometry(const void* verts, u64 vertex_bytes,
                                     const void* indices, u64 index_bytes,
                                     gl::GLenum index_type, GeometryHandle& out) {
    if (!ready_) return kInvalidArg;
    if (!verts || vertex_bytes == 0) return kInvalidArg;

    api_.GenVertexArrays(1, &out.vao);
    api_.BindVertexArray(out.vao);

    api_.GenBuffers(1, &out.vbo);
    api_.BindBuffer(GL_ARRAY_BUFFER, out.vbo);
    api_.BufferData(GL_ARRAY_BUFFER, (gl::GLsizeiptr)vertex_bytes, verts, GL_STATIC_DRAW);

    // 位置：u16 x3，归一化到 [0,1]
    api_.EnableVertexAttribArray(0);
    api_.VertexAttribPointer(0, 3, GL_UNSIGNED_SHORT, GL_TRUE, 8, (const void*)0);
    // 第 4 个 u16：归一化的场值（云图用），没有场数据时是 0
    api_.EnableVertexAttribArray(1);
    api_.VertexAttribPointer(1, 1, GL_UNSIGNED_SHORT, GL_TRUE, 8, (const void*)6);

    out.index_type = index_type;
    if (indices && index_bytes) {
        api_.GenBuffers(1, &out.ibo);
        api_.BindBuffer(GL_ELEMENT_ARRAY_BUFFER, out.ibo);
        api_.BufferData(GL_ELEMENT_ARRAY_BUFFER, (gl::GLsizeiptr)index_bytes,
                        indices, GL_STATIC_DRAW);
        const u32 esz = (index_type == GL_UNSIGNED_SHORT) ? 2u : 4u;
        out.index_count = (gl::GLuint)(index_bytes / esz);
    } else {
        out.ibo = 0;
        out.index_count = (gl::GLuint)(vertex_bytes / 8);
    }

    api_.BindVertexArray(0);
    return kOk;
}

Status RenderDevice::create_geometry_shared(const GeometryHandle& src,
                                           const void* indices, u64 index_bytes,
                                           gl::GLenum index_type,
                                           GeometryHandle& out) {
    if (!ready_ || src.vbo == 0) return kInvalidArg;

    api_.GenVertexArrays(1, &out.vao);
    api_.BindVertexArray(out.vao);

    api_.BindBuffer(GL_ARRAY_BUFFER, src.vbo);
    api_.EnableVertexAttribArray(0);
    api_.VertexAttribPointer(0, 3, GL_UNSIGNED_SHORT, GL_TRUE, 8, (const void*)0);
    api_.EnableVertexAttribArray(1);
    api_.VertexAttribPointer(1, 1, GL_UNSIGNED_SHORT, GL_TRUE, 8, (const void*)6);

    out.index_type = index_type;
    out.vbo = 0;                 // 不拥有，避免被误删
    if (indices && index_bytes) {
        api_.GenBuffers(1, &out.ibo);
        api_.BindBuffer(GL_ELEMENT_ARRAY_BUFFER, out.ibo);
        api_.BufferData(GL_ELEMENT_ARRAY_BUFFER, (gl::GLsizeiptr)index_bytes,
                        indices, GL_STATIC_DRAW);
        const u32 esz = (index_type == GL_UNSIGNED_SHORT) ? 2u : 4u;
        out.index_count = (gl::GLuint)(index_bytes / esz);
    } else {
        out.ibo = 0;
        out.index_count = src.index_count;
    }

    api_.BindVertexArray(0);
    return kOk;
}

void RenderDevice::destroy_geometry(GeometryHandle& h) {
    if (!ready_) return;
    if (h.ibo) api_.DeleteBuffers(1, &h.ibo);
    if (h.vbo) api_.DeleteBuffers(1, &h.vbo);
    if (h.vao) api_.DeleteVertexArrays(1, &h.vao);
    h.vbo = h.ibo = h.vao = 0;
    h.index_count = 0;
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
    api_.Uniform1f(u_alpha_, style.alpha);
    api_.Uniform1i(u_scalar_mode_, style.scalar_mode);
    api_.Uniform1i(u_filter_on_, style.filter_on);
    api_.Uniform1f(u_filter_lo_, style.filter_lo);
    api_.Uniform1f(u_filter_hi_, style.filter_hi);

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
        api_.DrawElements(mode, (gl::GLsizei)h.index_count, h.index_type, (const void*)0);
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