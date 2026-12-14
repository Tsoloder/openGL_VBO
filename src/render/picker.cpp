#include "meshview/picker.h"

#include <cstdio>
#include <cstring>
#include <vector>

namespace mvw {

PickHitId::PickHitId() : hit(false), kind(kPickGeomNone), block(0), prim(0), depth(1.0f) {}

// ---------------------------------------------------------------------------
static const char* kPickVS =
    "#version 330 core\n"
    "layout(location=0) in vec3 aQ;\n"
    "uniform mat4 uMVP;\n"
    "uniform vec3 uOrigin;\n"
    "uniform vec3 uExtent;\n"
    "void main() {\n"
    "    vec3 p = uOrigin + aQ * uExtent;\n"
    "    gl_Position = uMVP * vec4(p, 1.0);\n"
    "}\n";

static const char* kPickFS =
    "#version 330 core\n"
    "uniform int uKind;\n"
    "uniform int uBlock;\n"
    "layout(location=0) out vec4 oLo;\n"
    "layout(location=1) out vec4 oHi;\n"
    "void main() {\n"
    "    uint lo = (uint(uKind) << 30u) | (uint(gl_PrimitiveID) & 0x3FFFFFFFu);\n"
    "    uint hi = uint(uBlock);\n"
    "    oLo = vec4(float(lo & 0xFFu), float((lo >> 8u) & 0xFFu),\n"
    "               float((lo >> 16u) & 0xFFu), float((lo >> 24u) & 0xFFu)) / 255.0;\n"
    "    oHi = vec4(float(hi & 0xFFu), float((hi >> 8u) & 0xFFu),\n"
    "               float((hi >> 16u) & 0xFFu), float((hi >> 24u) & 0xFFu)) / 255.0;\n"
    "}\n";

// 把读回的 4 个字节拼成一个 u32
static inline u32 id_word(const unsigned char* p) {
    return (u32)p[0] | ((u32)p[1] << 8) | ((u32)p[2] << 16) | ((u32)p[3] << 24);
}

static gl::GLuint pick_compile(const gl::Api& gl, gl::GLenum type, const char* src) {
    gl::GLuint s = gl.CreateShader(type);
    gl.ShaderSource(s, 1, &src, 0);
    gl.CompileShader(s);
    gl::GLint ok = 0;
    gl.GetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[1024] = { 0 };
        gl.GetShaderInfoLog(s, sizeof(log) - 1, 0, log);
        log_error("picker shader 编译失败: %s\n%s", log, src);
        gl.DeleteShader(s);
        return 0;
    }
    return s;
}

// ---------------------------------------------------------------------------
Picker::Picker()
    : api_ok_(false), ready_(false), in_pass_(false), cull_faces_(false),
      fbo_(0), color_tex_(0), color_tex2_(0), depth_rb_(0), width_(0), height_(0),
      prog_(0), u_mvp_(-1), u_origin_(-1), u_extent_(-1), u_kind_(-1), u_block_(-1),
      prev_fbo_(0) {
    std::memset(&api_, 0, sizeof(api_));
    err_[0] = 0;
    prev_viewport_[0] = prev_viewport_[1] = prev_viewport_[2] = prev_viewport_[3] = 0;
}

Picker::~Picker() {}

Status Picker::init(const gl::Api& api) {
    api_ = api;
    api_ok_ = true;

    const gl::GLuint vs = pick_compile(api_, GL_VERTEX_SHADER, kPickVS);
    const gl::GLuint fs = pick_compile(api_, GL_FRAGMENT_SHADER, kPickFS);
    if (!vs || !fs) {
        std::snprintf(err_, sizeof(err_), "拾取着色器编译失败");
        return kUnsupported;
    }

    prog_ = api_.CreateProgram();
    api_.AttachShader(prog_, vs);
    api_.AttachShader(prog_, fs);
    api_.LinkProgram(prog_);

    gl::GLint ok = 0;
    api_.GetProgramiv(prog_, GL_LINK_STATUS, &ok);
    api_.DeleteShader(vs);
    api_.DeleteShader(fs);
    if (!ok) {
        char log[1024] = { 0 };
        api_.GetProgramInfoLog(prog_, sizeof(log) - 1, 0, log);
        std::snprintf(err_, sizeof(err_), "拾取程序链接失败: %s", log);
        return kUnsupported;
    }

    u_mvp_    = api_.GetUniformLocation(prog_, "uMVP");
    u_origin_ = api_.GetUniformLocation(prog_, "uOrigin");
    u_extent_ = api_.GetUniformLocation(prog_, "uExtent");
    u_kind_   = api_.GetUniformLocation(prog_, "uKind");
    u_block_  = api_.GetUniformLocation(prog_, "uBlock");

    ready_ = true;
    return kOk;
}

void Picker::release_target() {
    if (!api_ok_) return;
    if (depth_rb_) { api_.DeleteRenderbuffers(1, &depth_rb_); depth_rb_ = 0; }
    if (color_tex2_) { api_.DeleteTextures(1, &color_tex2_); color_tex2_ = 0; }
    if (color_tex_) { api_.DeleteTextures(1, &color_tex_); color_tex_ = 0; }
    if (fbo_) { api_.DeleteFramebuffers(1, &fbo_); fbo_ = 0; }
    width_ = height_ = 0;
}

void Picker::destroy() {
    release_target();
    if (api_ok_ && prog_) { api_.DeleteProgram(prog_); prog_ = 0; }
    ready_ = false;
}

Status Picker::ensure_target(int w, int h) {
    if (!ready_) return kNotImplemented;
    if (w <= 0 || h <= 0) return kInvalidArg;
    if (fbo_ && w == width_ && h == height_) return kOk;

    release_target();
    width_ = w;
    height_ = h;

    api_.GenTextures(1, &color_tex_);
    api_.BindTexture(GL_TEXTURE_2D, color_tex_);
    api_.TexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, 0);
    api_.TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    api_.TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    api_.TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    api_.TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    api_.BindTexture(GL_TEXTURE_2D, 0);

    // 第二张同规格的附件装 64 位 ID 的高半字（块号）。
    // 为什么不用 RG32UI 整数附件：这台机器的驱动上 glTexImage2D(GL_RG32UI)
    // 直接报 GL_INVALID_OPERATION(0x502)，帧缓冲随后 INCOMPLETE_ATTACHMENT。
    // 两张 RGBA8 是 GL 3.3 里最保守的写法，代价只是多一次 ReadPixels。
    api_.GenTextures(1, &color_tex2_);
    api_.BindTexture(GL_TEXTURE_2D, color_tex2_);
    api_.TexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, 0);
    api_.TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    api_.TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    api_.TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    api_.TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    api_.BindTexture(GL_TEXTURE_2D, 0);

    api_.GenRenderbuffers(1, &depth_rb_);
    api_.BindRenderbuffer(GL_RENDERBUFFER, depth_rb_);
    api_.RenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, w, h);
    api_.BindRenderbuffer(GL_RENDERBUFFER, 0);

    api_.GenFramebuffers(1, &fbo_);
    // 注意：这里不能假定默认帧缓冲是 0，QOpenGLWidget 用的是自己的 FBO。
    // 建完立刻恢复调用方原来的绑定。
    gl::GLint prev = 0;
    api_.GetIntegerv(GL_FRAMEBUFFER_BINDING, &prev);
    api_.BindFramebuffer(GL_FRAMEBUFFER, fbo_);
    api_.FramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, color_tex_, 0);
    api_.FramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT1, GL_TEXTURE_2D, color_tex2_, 0);
    api_.FramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, depth_rb_);
    // 片元着色器写两个位置。GL 3.3 的默认绘制缓冲只有 ATTACHMENT0，
    // 不显式打开的话高半字根本不会落盘，读回来永远是 0。
    const gl::GLenum bufs[2] = { GL_COLOR_ATTACHMENT0, GL_COLOR_ATTACHMENT1 };
    api_.DrawBuffers(2, bufs);
    const gl::GLenum st = api_.CheckFramebufferStatus(GL_FRAMEBUFFER);
    api_.BindFramebuffer(GL_FRAMEBUFFER, (gl::GLuint)prev);

    if (st != GL_FRAMEBUFFER_COMPLETE) {
        std::snprintf(err_, sizeof(err_), "拾取帧缓冲不完整 (0x%x)", (unsigned)st);
        release_target();
        return kUnsupported;
    }
    return kOk;
}

Status Picker::begin(int w, int h, const Mat4& vp) {
    if (!ready_) return kNotImplemented;
    const Status st = ensure_target(w, h);
    if (st != kOk) return st;

    api_.GetIntegerv(GL_FRAMEBUFFER_BINDING, &prev_fbo_);
    api_.GetIntegerv(GL_VIEWPORT, prev_viewport_);

    api_.BindFramebuffer(GL_FRAMEBUFFER, fbo_);
    api_.Viewport(0, 0, w, h);
    api_.Disable(GL_DITHER);
    api_.Disable(GL_BLEND);
    api_.Enable(GL_DEPTH_TEST);
    // 用 GL_LEQUAL 而不是 GL_LESS：网格线与它所在的面共面，深度完全相等。
    // 用 LESS 的话线永远被面拒绝，ID 缓冲里就永远没有线，“线优先于面”无从谈起。
    // 先画面、后画线，LEQUAL 让线能盖在同深度的面上，后画者胜。
    api_.DepthFunc(GL_LEQUAL);
    api_.DepthMask(GL_TRUE);
    // 默认不剔除，理由同 submit；需要时由调用方用 set_cull_faces 打开
    if (cull_faces_) api_.Enable(GL_CULL_FACE);
    else             api_.Disable(GL_CULL_FACE);
    api_.CullFace(GL_BACK);
    api_.ClearColor(0.0f, 0.0f, 0.0f, 0.0f);
    api_.Clear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    api_.UseProgram(prog_);
    api_.UniformMatrix4fv(u_mvp_, 1, GL_FALSE, vp.m);

    in_pass_ = true;
    return kOk;
}

void Picker::submit(const GeometryHandle& h, Primitive prim, int kind, u32 block,
                    u64 index_offset) {
    if (!ready_ || !in_pass_ || h.vao == 0) return;

    api_.Uniform3f(u_origin_, h.origin.x, h.origin.y, h.origin.z);
    api_.Uniform3f(u_extent_, h.extent.x, h.extent.y, h.extent.z);
    api_.Uniform1i(u_kind_, kind);
    api_.Uniform1i(u_block_, (int)block);

    gl::GLenum mode = GL_TRIANGLES;
    if (prim == kPrimLines)  mode = GL_LINES;
    if (prim == kPrimPoints) mode = GL_POINTS;

    if (prim == kPrimPoints) {
        api_.Disable(GL_CULL_FACE);
        api_.PolygonOffset(0.0f, 0.0f);
    } else if (prim == kPrimLines) {
        api_.Disable(GL_CULL_FACE);
        api_.Enable(GL_POLYGON_OFFSET_LINE);
        api_.PolygonOffset(-1.0f, -2.0f);
    } else {
        // 与主渲染同一口径：不剔除时两个朝向的面都写 ID，才能“看得见就拾得到”
        if (cull_faces_) api_.Enable(GL_CULL_FACE);
        else             api_.Disable(GL_CULL_FACE);
        api_.Enable(GL_POLYGON_OFFSET_FILL);
        api_.PolygonOffset(1.0f, 2.0f);
    }

    api_.BindVertexArray(h.vao);
    if (h.ibo) {
        // 索引进池后数据起点不再是 0，偏移由调用方从池里现查
        api_.DrawElements(mode, (gl::GLsizei)h.index_count, h.index_type,
                          (const void*)(std::size_t)index_offset);
    } else {
        api_.DrawArrays(mode, 0, (gl::GLsizei)h.index_count);
    }
    api_.BindVertexArray(0);
}

void Picker::restore_state() {
    api_.Disable(GL_POLYGON_OFFSET_FILL);
    api_.Disable(GL_POLYGON_OFFSET_LINE);
    api_.DepthMask(GL_TRUE);
    api_.BindFramebuffer(GL_FRAMEBUFFER, (gl::GLuint)prev_fbo_);
    api_.Viewport(prev_viewport_[0], prev_viewport_[1], prev_viewport_[2], prev_viewport_[3]);
    api_.Enable(GL_DITHER);
    in_pass_ = false;
}

bool Picker::end(int px, int py, PickHitId& out) {
    out = PickHitId();
    if (!ready_ || !in_pass_) return false;

    if (px < 0 || py < 0 || px >= width_ || py >= height_) {
        restore_state();
        return false;
    }

    unsigned char lo4[4] = { 0, 0, 0, 0 };
    unsigned char hi4[4] = { 0, 0, 0, 0 };
    float depth = 1.0f;
    api_.PixelStorei(GL_PACK_ALIGNMENT, 1);
    // GL 原点在左下，窗口坐标原点在左上
    api_.ReadBuffer(GL_COLOR_ATTACHMENT0);
    api_.ReadPixels(px, height_ - 1 - py, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, lo4);
    api_.ReadBuffer(GL_COLOR_ATTACHMENT1);
    api_.ReadPixels(px, height_ - 1 - py, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, hi4);
    api_.ReadPixels(px, height_ - 1 - py, 1, 1, GL_DEPTH_COMPONENT, GL_FLOAT, &depth);
    restore_state();

    const u32 lo = id_word(lo4);
    if (lo == 0) return false;

    out.hit = true;
    out.kind = (int)((lo >> 30) & 0x3u);
    out.block = id_word(hi4);
    out.prim = lo & 0x3FFFFFFFu;
    out.depth = depth;
    return out.kind != 0;
}

// 带容差的拾取读回。
//
// 为什么要容差：网格线在 ID 缓冲里只有 1 像素宽。实测中心附近 17×17 区域里
// 只有 62 个像素是线，也就是说平均每五个像素才碰得到一条线。用户想点线，
// 精确到像素几乎不可能。没有容差时表现为“明明看到线却点不中”。
//
// 容差只在落空时生效：中心像素有东西就用中心的，否则再向外一圈圈找。
bool Picker::end_near(int px, int py, int r, PickHitId& out) {
    out = PickHitId();
    if (!ready_ || !in_pass_) return false;
    if (r < 0) r = 0;

    int x0 = px - r, y0 = py - r;
    int w = r * 2 + 1, h = r * 2 + 1;
    if (x0 < 0) { w += x0; x0 = 0; }
    if (y0 < 0) { h += y0; y0 = 0; }
    if (x0 + w > width_)  w = width_ - x0;
    if (y0 + h > height_) h = height_ - y0;
    if (w <= 0 || h <= 0) { restore_state(); return false; }

    std::vector<unsigned char> lo4;
    std::vector<unsigned char> hi4;
    std::vector<float> depth;
    try {
        lo4.assign((size_t)w * (size_t)h * 4, 0);
        hi4.assign((size_t)w * (size_t)h * 4, 0);
        depth.assign((size_t)w * (size_t)h, 1.0f);
    } catch (...) {
        restore_state();
        return false;
    }

    api_.PixelStorei(GL_PACK_ALIGNMENT, 1);
    const int gy = height_ - y0 - h;      // GL 原点在左下
    api_.ReadBuffer(GL_COLOR_ATTACHMENT0);
    api_.ReadPixels(x0, gy, w, h, GL_RGBA, GL_UNSIGNED_BYTE, &lo4[0]);
    api_.ReadBuffer(GL_COLOR_ATTACHMENT1);
    api_.ReadPixels(x0, gy, w, h, GL_RGBA, GL_UNSIGNED_BYTE, &hi4[0]);
    api_.ReadPixels(x0, gy, w, h, GL_DEPTH_COMPONENT, GL_FLOAT, &depth[0]);
    restore_state();

    const int cx = px - x0, cy = py - y0;
    // 按切比雪夫距离一圈圈向外扫，第一圈命中就是最近的
    for (int d = 0; d <= r; ++d) {
        for (int dy = -d; dy <= d; ++dy) {
            for (int dx = -d; dx <= d; ++dx) {
                const int cheb = (dx < 0 ? -dx : dx);
                const int cheb2 = (dy < 0 ? -dy : dy);
                if ((cheb > cheb2 ? cheb : cheb2) != d) continue;   // 只扫这一圈
                const int gx = cx + dx, wy = cy + dy;
                if (gx < 0 || wy < 0 || gx >= w || wy >= h) continue;

                const size_t row = (size_t)(h - 1 - wy);
                const size_t k = row * (size_t)w + (size_t)gx;
                const u32 lo = id_word(&lo4[k * 4]);
                if (lo == 0) continue;

                out.hit = true;
                out.kind = (int)((lo >> 30) & 0x3u);
                out.block = id_word(&hi4[k * 4]);
                out.prim = lo & 0x3FFFFFFFu;
                out.depth = depth[k];
                return out.kind != 0;
            }
        }
    }
    return false;
}

bool Picker::read_region(int x, int y, int w, int h, std::vector<u64>& ids) {
    ids.clear();
    if (!ready_ || !in_pass_) return false;

    // 裁到帧缓冲内（窗口坐标原点在左上，GL 在左下，读到的时候再翻）
    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x + w > width_)  w = width_ - x;
    if (y + h > height_) h = height_ - y;
    if (w <= 0 || h <= 0) { restore_state(); return false; }

    std::vector<unsigned char> lo4;
    std::vector<unsigned char> hi4;
    try {
        lo4.assign((size_t)w * (size_t)h * 4, 0);
        hi4.assign((size_t)w * (size_t)h * 4, 0);
    } catch (...) {
        restore_state();
        return false;
    }
    api_.PixelStorei(GL_PACK_ALIGNMENT, 1);
    const int gy = height_ - y - h;
    api_.ReadBuffer(GL_COLOR_ATTACHMENT0);
    api_.ReadPixels(x, gy, w, h, GL_RGBA, GL_UNSIGNED_BYTE, lo4.data());
    api_.ReadBuffer(GL_COLOR_ATTACHMENT1);
    api_.ReadPixels(x, gy, w, h, GL_RGBA, GL_UNSIGNED_BYTE, hi4.data());
    restore_state();

    ids.reserve((size_t)w * (size_t)h);
    for (size_t i = 0; i + 3 < lo4.size(); i += 4) {
        const u32 lo = id_word(&lo4[i]);
        if (lo == 0) continue;
        ids.push_back(((u64)id_word(&hi4[i]) << 32) | (u64)lo);
    }
    return true;
}

} // namespace mvw