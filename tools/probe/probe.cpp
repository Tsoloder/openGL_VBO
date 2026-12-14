// ============================================================================
//  meshview_probe —— 国产平台图形能力探针
//
//  目的：在动第一行渲染代码之前，一次性钉死五件事
//    1. 真实的 GL 版本与 profile（core / compat 两个数字分别报）
//    2. 本项目依赖的每一项 GL 能力在本驱动上到底有没有
//    3. 共享上下文 + 异步上传这条路通不通（决定 Streamer 架构）
//    4. 5.88ms 帧预算内能提交多少三角形、多少个 draw call（决定 LOD 压缩比）
//    5. 显示器当前模式与刷新率（决定 170Hz 能不能锁）
//
//  零第三方依赖：只需 libX11 + libGL，可选 libXrandr。
//  故意不用 glbinding / glad / GLFW，避免"探针本身跑不起来"这种笑话。
//
//  构建：
//    sudo apt install build-essential libx11-dev libgl1-mesa-dev libxrandr-dev
//    cmake -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j
//
//  运行：
//    ./build/meshview_probe --res 2560x1440 --json caps.json
//    ./build/meshview_probe --compat          # 强制兼容 profile 对照
//    ./build/meshview_probe --no-bench        # 只探测能力，不跑基准
// ============================================================================

#define _POSIX_C_SOURCE 199309L

#include <X11/Xlib.h>
#include <X11/Xutil.h>
#include <GL/gl.h>
#include <GL/glext.h>
#include <GL/glx.h>
#include <GL/glxext.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdint>
#include <ctime>
#include <time.h>
#include <string>
#include <vector>
#include <fstream>
#include <sstream>
#include <algorithm>

// 老 gl 头缺的常量，补上（国产发行版的 Mesa 头可能很旧）
#ifndef GL_CONTEXT_PROFILE_MASK
#define GL_CONTEXT_PROFILE_MASK            0x9126
#endif
#ifndef GL_CONTEXT_CORE_PROFILE_BIT
#define GL_CONTEXT_CORE_PROFILE_BIT        0x00000001
#endif
#ifndef GL_CONTEXT_COMPATIBILITY_PROFILE_BIT
#define GL_CONTEXT_COMPATIBILITY_PROFILE_BIT 0x00000002
#endif
#ifndef GL_NUM_EXTENSIONS
#define GL_NUM_EXTENSIONS                  0x821D
#endif
#ifndef GL_TEXTURE_BUFFER
#define GL_TEXTURE_BUFFER                  0x8C2A
#endif
#ifndef GL_SYNC_GPU_COMMANDS_COMPLETE
#define GL_SYNC_GPU_COMMANDS_COMPLETE      0x9117
#endif
#ifndef GL_SYNC_FLUSH_COMMANDS_BIT
#define GL_SYNC_FLUSH_COMMANDS_BIT         0x00000001
#endif

#ifdef HAVE_XRANDR
#include <X11/extensions/Xrandr.h>
#endif

// ---------------------------------------------------------------------------
// 现代 GL 入口点（自己加载，不依赖 loader 库）
// ---------------------------------------------------------------------------
static PFNGLGENVERTEXARRAYSPROC            pglGenVertexArrays        = 0;
static PFNGLBINDVERTEXARRAYPROC            pglBindVertexArray        = 0;
static PFNGLGENBUFFERSPROC                 pglGenBuffers             = 0;
static PFNGLBINDBUFFERPROC                 pglBindBuffer             = 0;
static PFNGLBUFFERDATAPROC                 pglBufferData             = 0;
static PFNGLGETBUFFERSUBDATAPROC           pglGetBufferSubData       = 0;
static PFNGLVERTEXATTRIBPOINTERPROC        pglVertexAttribPointer    = 0;
static PFNGLENABLEVERTEXATTRIBARRAYPROC    pglEnableVertexAttribArray= 0;
static PFNGLCREATESHADERPROC               pglCreateShader           = 0;
static PFNGLSHADERSOURCEPROC               pglShaderSource           = 0;
static PFNGLCOMPILESHADERPROC              pglCompileShader          = 0;
static PFNGLCREATEPROGRAMPROC              pglCreateProgram          = 0;
static PFNGLATTACHSHADERPROC               pglAttachShader           = 0;
static PFNGLLINKPROGRAMPROC                pglLinkProgram            = 0;
static PFNGLUSEPROGRAMPROC                 pglUseProgram             = 0;
static PFNGLGETSHADERIVPROC                pglGetShaderiv            = 0;
static PFNGLGETSHADERINFOLOGPROC           pglGetShaderInfoLog       = 0;
static PFNGLGETPROGRAMIVPROC               pglGetProgramiv           = 0;
static PFNGLGETPROGRAMINFOLOGPROC          pglGetProgramInfoLog      = 0;
static PFNGLGENFRAMEBUFFERSPROC            pglGenFramebuffers        = 0;
static PFNGLBINDFRAMEBUFFERPROC            pglBindFramebuffer        = 0;
static PFNGLCHECKFRAMEBUFFERSTATUSPROC     pglCheckFramebufferStatus = 0;
static PFNGLGENRENDERBUFFERSPROC           pglGenRenderbuffers       = 0;
static PFNGLBINDRENDERBUFFERPROC           pglBindRenderbuffer       = 0;
static PFNGLRENDERBUFFERSTORAGEPROC        pglRenderbufferStorage    = 0;
static PFNGLFRAMEBUFFERRENDERBUFFERPROC    pglFramebufferRenderbuffer= 0;
static PFNGLGENTEXTURESPROC                pglGenTextures            = 0;
static PFNGLBINDTEXTUREPROC                pglBindTexture            = 0;
static PFNGLTEXBUFFERPROC                  pglTexBuffer              = 0;
static PFNGLGENSAMPLERSPROC                pglGenSamplers            = 0;
static PFNGLFENCESYNCPROC                  pglFenceSync              = 0;
static PFNGLCLIENTWAITSYNCPROC             pglClientWaitSync         = 0;
static PFNGLDELETESYNCPROC                 pglDeleteSync             = 0;
static PFNGLDRAWELEMENTSINSTANCEDPROC      pglDrawElementsInstanced  = 0;
static PFNGLVERTEXATTRIBDIVISORPROC        pglVertexAttribDivisor    = 0;
static PFNGLMULTIDRAWELEMENTSBASEVERTEXPROC pglMultiDrawElementsBaseVertex = 0;
static PFNGLGETSTRINGIPROC                 pglGetStringi             = 0;

static void* getproc(const char* name) {
    return (void*)glXGetProcAddressARB((const GLubyte*)name);
}
#define LOAD(T, var, name) var = (T)getproc(name)

// ---------------------------------------------------------------------------
// 工具
// ---------------------------------------------------------------------------
static double now_sec() {
    timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}

static std::string json_escape(const std::string& s) {
    std::string o;
    o.reserve(s.size() + 8);
    for (size_t i = 0; i < s.size(); ++i) {
        char c = s[i];
        if (c == '"' || c == '\\') { o += '\\'; o += c; }
        else if (c == '\n') o += "\\n";
        else if ((unsigned char)c < 0x20) o += ' ';
        else o += c;
    }
    return o;
}

static std::string gl_str(GLenum e) {
    const GLubyte* p = glGetString(e);
    return p ? std::string((const char*)p) : std::string("(null)");
}

// 从 "4.1 MTT ..." 里取出 major/minor
static void parse_version(const std::string& v, int& major, int& minor) {
    major = minor = 0;
    sscanf(v.c_str(), "%d.%d", &major, &minor);
}

struct Caps {
    std::string glVendor, glRenderer, glVersion, glslVersion;
    std::string coreVersion, coreGlsl;      // 单独再建一个 core 上下文问一次
    int major = 0, minor = 0;
    std::string profile = "unknown";        // core / compat / legacy
    int extCount = 0;
    std::vector<std::string> extMatched;

    bool vao = false, fbo = false, tbo = false, instanced = false;
    bool divisor = false, samplerObject = false, multidrawBV = false;
    bool pbo = false, fenceSync = false, persistentMap = false, geomShader = false;
    bool sharedContext = false;
    std::string sharedContextNote;

    // bench
    bool benchDone = false;
    int  benchW = 0, benchH = 0;
    double triPerSec = 0.0;
    double drawCallUs = 0.0;
    double triAt588ms = 0.0;

    // display
    int dispW = 0, dispH = 0;
    double refreshHz = 0.0;
    std::vector<std::string> modes;
};

// ---------------------------------------------------------------------------
// GLX 上下文
// ---------------------------------------------------------------------------
struct Glx {
    Display*    dpy = 0;
    Window      win = 0;
    GLXContext  ctx = 0;
    GLXFBConfig fbc = 0;
    Colormap    cmap = 0;
    XVisualInfo* vi = 0;
};

static GLXFBConfig pick_fbconfig(Display* dpy) {
    int attribs[] = {
        GLX_X_RENDERABLE,  True,
        GLX_DRAWABLE_TYPE, GLX_WINDOW_BIT,
        GLX_RENDER_TYPE,   GLX_RGBA_BIT,
        GLX_X_VISUAL_TYPE, GLX_TRUE_COLOR,
        GLX_RED_SIZE,      8,
        GLX_GREEN_SIZE,    8,
        GLX_BLUE_SIZE,     8,
        GLX_ALPHA_SIZE,    8,
        GLX_DEPTH_SIZE,    24,
        GLX_STENCIL_SIZE,  8,
        GLX_DOUBLEBUFFER,  True,
        None
    };
    int n = 0;
    GLXFBConfig* fbcs = glXChooseFBConfig(dpy, DefaultScreen(dpy), attribs, &n);
    if (!fbcs || n == 0) return 0;
    GLXFBConfig best = fbcs[0];
    XFree(fbcs);
    return best;
}

typedef GLXContext (*PFN_CREATE_CTX_ARB)(Display*, GLXFBConfig, GLXContext, Bool, const int*);

static bool create_window_and_ctx(Glx& g, bool wantCore, int reqMajor, int reqMinor) {
    g.dpy = XOpenDisplay(NULL);
    if (!g.dpy) return false;

    g.fbc = pick_fbconfig(g.dpy);
    if (!g.fbc) return false;

    g.vi = glXGetVisualFromFBConfig(g.dpy, g.fbc);
    if (!g.vi) return false;

    Window root = RootWindow(g.dpy, g.vi->screen);
    XSetWindowAttributes swa;
    memset(&swa, 0, sizeof(swa));
    g.cmap = XCreateColormap(g.dpy, root, g.vi->visual, AllocNone);
    swa.colormap = g.cmap;
    swa.background_pixmap = None;
    swa.event_mask = StructureNotifyMask | ExposureMask;
    swa.border_pixel = 0;

    g.win = XCreateWindow(g.dpy, root, 0, 0, 640, 480, 0,
                          g.vi->depth, InputOutput, g.vi->visual,
                          CWBorderPixel | CWColormap | CWEventMask, &swa);
    if (!g.win) return false;
    XStoreName(g.dpy, g.win, "meshview_probe");
    XMapWindow(g.dpy, g.win);
    XFlush(g.dpy);

    PFN_CREATE_CTX_ARB createArb =
        (PFN_CREATE_CTX_ARB)getproc("glXCreateContextAttribsARB");

    if (createArb) {
        int attribs[16];
        int i = 0;
        attribs[i++] = GLX_CONTEXT_MAJOR_VERSION_ARB; attribs[i++] = reqMajor;
        attribs[i++] = GLX_CONTEXT_MINOR_VERSION_ARB; attribs[i++] = reqMinor;
        attribs[i++] = GLX_CONTEXT_PROFILE_MASK_ARB;
        attribs[i++] = wantCore ? GLX_CONTEXT_CORE_PROFILE_BIT_ARB
                                : GLX_CONTEXT_COMPATIBILITY_PROFILE_BIT_ARB;
        attribs[i++] = 0;
        g.ctx = createArb(g.dpy, g.fbc, 0, True, attribs);
    }
    if (!g.ctx) {
        // 退回老接口，拿到驱动默认给的东西
        g.ctx = glXCreateNewContext(g.dpy, g.fbc, GLX_RGBA_TYPE, 0, True);
    }
    if (!g.ctx) return false;

    // 等窗口真的能画
    XEvent ev;
    for (int guard = 0; guard < 200; ++guard) {
        if (XCheckTypedWindowEvent(g.dpy, g.win, MapNotify, &ev)) break;
        struct timespec ts = {0, 5 * 1000 * 1000};
        nanosleep(&ts, 0);
    }
    glXMakeCurrent(g.dpy, g.win, g.ctx);
    return true;
}

static void load_all() {
    LOAD(PFNGLGENVERTEXARRAYSPROC, pglGenVertexArrays, "glGenVertexArrays");
    LOAD(PFNGLBINDVERTEXARRAYPROC, pglBindVertexArray, "glBindVertexArray");
    LOAD(PFNGLGENBUFFERSPROC, pglGenBuffers, "glGenBuffers");
    LOAD(PFNGLBINDBUFFERPROC, pglBindBuffer, "glBindBuffer");
    LOAD(PFNGLBUFFERDATAPROC, pglBufferData, "glBufferData");
    LOAD(PFNGLGETBUFFERSUBDATAPROC, pglGetBufferSubData, "glGetBufferSubData");
    LOAD(PFNGLVERTEXATTRIBPOINTERPROC, pglVertexAttribPointer, "glVertexAttribPointer");
    LOAD(PFNGLENABLEVERTEXATTRIBARRAYPROC, pglEnableVertexAttribArray, "glEnableVertexAttribArray");
    LOAD(PFNGLCREATESHADERPROC, pglCreateShader, "glCreateShader");
    LOAD(PFNGLSHADERSOURCEPROC, pglShaderSource, "glShaderSource");
    LOAD(PFNGLCOMPILESHADERPROC, pglCompileShader, "glCompileShader");
    LOAD(PFNGLCREATEPROGRAMPROC, pglCreateProgram, "glCreateProgram");
    LOAD(PFNGLATTACHSHADERPROC, pglAttachShader, "glAttachShader");
    LOAD(PFNGLLINKPROGRAMPROC, pglLinkProgram, "glLinkProgram");
    LOAD(PFNGLUSEPROGRAMPROC, pglUseProgram, "glUseProgram");
    LOAD(PFNGLGETSHADERIVPROC, pglGetShaderiv, "glGetShaderiv");
    LOAD(PFNGLGETSHADERINFOLOGPROC, pglGetShaderInfoLog, "glGetShaderInfoLog");
    LOAD(PFNGLGETPROGRAMIVPROC, pglGetProgramiv, "glGetProgramiv");
    LOAD(PFNGLGETPROGRAMINFOLOGPROC, pglGetProgramInfoLog, "glGetProgramInfoLog");
    LOAD(PFNGLGENFRAMEBUFFERSPROC, pglGenFramebuffers, "glGenFramebuffers");
    LOAD(PFNGLBINDFRAMEBUFFERPROC, pglBindFramebuffer, "glBindFramebuffer");
    LOAD(PFNGLCHECKFRAMEBUFFERSTATUSPROC, pglCheckFramebufferStatus, "glCheckFramebufferStatus");
    LOAD(PFNGLGENRENDERBUFFERSPROC, pglGenRenderbuffers, "glGenRenderbuffers");
    LOAD(PFNGLBINDRENDERBUFFERPROC, pglBindRenderbuffer, "glBindRenderbuffer");
    LOAD(PFNGLRENDERBUFFERSTORAGEPROC, pglRenderbufferStorage, "glRenderbufferStorage");
    LOAD(PFNGLFRAMEBUFFERRENDERBUFFERPROC, pglFramebufferRenderbuffer, "glFramebufferRenderbuffer");
    LOAD(PFNGLGENTEXTURESPROC, pglGenTextures, "glGenTextures");
    LOAD(PFNGLBINDTEXTUREPROC, pglBindTexture, "glBindTexture");
    LOAD(PFNGLTEXBUFFERPROC, pglTexBuffer, "glTexBuffer");
    LOAD(PFNGLGENSAMPLERSPROC, pglGenSamplers, "glGenSamplers");
    LOAD(PFNGLFENCESYNCPROC, pglFenceSync, "glFenceSync");
    LOAD(PFNGLCLIENTWAITSYNCPROC, pglClientWaitSync, "glClientWaitSync");
    LOAD(PFNGLDELETESYNCPROC, pglDeleteSync, "glDeleteSync");
    LOAD(PFNGLDRAWELEMENTSINSTANCEDPROC, pglDrawElementsInstanced, "glDrawElementsInstanced");
    LOAD(PFNGLVERTEXATTRIBDIVISORPROC, pglVertexAttribDivisor, "glVertexAttribDivisor");
    LOAD(PFNGLMULTIDRAWELEMENTSBASEVERTEXPROC, pglMultiDrawElementsBaseVertex, "glMultiDrawElementsBaseVertex");
    LOAD(PFNGLGETSTRINGIPROC, pglGetStringi, "glGetStringi");
}

// ---------------------------------------------------------------------------
// 1. 版本 / 扩展
// ---------------------------------------------------------------------------
static void probe_gl_strings(Caps& c) {
    c.glVendor   = gl_str(GL_VENDOR);
    c.glRenderer = gl_str(GL_RENDERER);
    c.glVersion  = gl_str(GL_VERSION);
    c.glslVersion= gl_str(GL_SHADING_LANGUAGE_VERSION);
    parse_version(c.glVersion, c.major, c.minor);

    // profile：3.2+ 才能查 GL_CONTEXT_PROFILE_MASK
    if (c.major > 3 || (c.major == 3 && c.minor >= 2)) {
        GLint mask = 0;
        glGetIntegerv(GL_CONTEXT_PROFILE_MASK, &mask);
        if (mask & GL_CONTEXT_CORE_PROFILE_BIT) c.profile = "core";
        else if (mask & GL_CONTEXT_COMPATIBILITY_PROFILE_BIT) c.profile = "compat";
        else c.profile = "unknown";
    } else {
        c.profile = "legacy";
    }
}

static void probe_extensions(Caps& c) {
    std::vector<std::string> all;
    if (c.major >= 3 && pglGetStringi) {
        GLint n = 0;
        glGetIntegerv(GL_NUM_EXTENSIONS, &n);
        for (GLint i = 0; i < n; ++i) {
            const GLubyte* s = pglGetStringi(GL_EXTENSIONS, (GLuint)i);
            if (s) all.push_back(std::string((const char*)s));
        }
    } else {
        std::string s = gl_str(GL_EXTENSIONS);
        std::stringstream ss(s);
        std::string tok;
        while (std::getline(ss, tok, ' ')) if (!tok.empty()) all.push_back(tok);
    }
    c.extCount = (int)all.size();

    const char* watch[] = {
        "GL_ARB_texture_buffer_object", "GL_ARB_instanced_arrays",
        "GL_ARB_vertex_array_object",   "GL_ARB_sync",
        "GL_ARB_pixel_buffer_object",   "GL_ARB_draw_elements_base_vertex",
        "GL_ARB_multi_draw_indirect",   "GL_ARB_buffer_storage",
        "GL_ARB_geometry_shader4",      "GL_ARB_debug_output",
        "GL_KHR_debug",                 "GL_ARB_sampler_objects",
        "GL_ARB_shader_image_load_store","GL_ARB_compute_shader",
        "GL_ARB_vertex_buffer_object",  "GL_EXT_framebuffer_object"
    };
    for (size_t i = 0; i < sizeof(watch)/sizeof(watch[0]); ++i) {
        if (std::find(all.begin(), all.end(), std::string(watch[i])) != all.end())
            c.extMatched.push_back(watch[i]);
    }
}

static bool has_ext(const Caps& c, const char* e) {
    return std::find(c.extMatched.begin(), c.extMatched.end(), std::string(e))
           != c.extMatched.end();
}

// ---------------------------------------------------------------------------
// 2. 能力矩阵
// ---------------------------------------------------------------------------
static void probe_features(Caps& c) {
    bool v33 = (c.major > 3) || (c.major == 3 && c.minor >= 3);
    bool v32 = (c.major > 3) || (c.major == 3 && c.minor >= 2);
    bool v30 = (c.major >= 3);
    bool v31 = (c.major > 3) || (c.major == 3 && c.minor >= 1);

    c.vao            = v30 && pglGenVertexArrays && pglBindVertexArray;
    c.fbo            = v30 && pglGenFramebuffers;
    c.tbo            = v31 && pglTexBuffer;
    c.instanced      = v31 && pglDrawElementsInstanced;
    c.divisor        = v33 && pglVertexAttribDivisor;
    c.samplerObject  = v33 && pglGenSamplers;
    c.multidrawBV    = v32 && pglMultiDrawElementsBaseVertex;
    c.fenceSync      = v32 && pglFenceSync;
    c.geomShader     = v32;
    c.pbo            = (c.major >= 2) && (c.minor >= 1 || c.major > 2);
    c.persistentMap  = has_ext(c, "GL_ARB_buffer_storage");
}

// ---------------------------------------------------------------------------
// 3. 共享上下文实测
//    在 ctx2 写 VBO，在 ctx1 读回并比对。这是 Streamer 架构的地基。
// ---------------------------------------------------------------------------
static void probe_shared_context(Glx& g, Caps& c) {
    PFN_CREATE_CTX_ARB createArb =
        (PFN_CREATE_CTX_ARB)getproc("glXCreateContextAttribsARB");
    if (!createArb) { c.sharedContext = false; c.sharedContextNote = "no glXCreateContextAttribsARB"; return; }

    int attribs[16];
    int i = 0;
    attribs[i++] = GLX_CONTEXT_MAJOR_VERSION_ARB; attribs[i++] = 3;
    attribs[i++] = GLX_CONTEXT_MINOR_VERSION_ARB; attribs[i++] = 3;
    attribs[i++] = GLX_CONTEXT_PROFILE_MASK_ARB;  attribs[i++] = GLX_CONTEXT_CORE_PROFILE_BIT_ARB;
    attribs[i++] = 0;
    GLXContext ctx2 = createArb(g.dpy, g.fbc, g.ctx, True, attribs);
    if (!ctx2) {
        ctx2 = glXCreateNewContext(g.dpy, g.fbc, GLX_RGBA_TYPE, g.ctx, True);
    }
    if (!ctx2) { c.sharedContext = false; c.sharedContextNote = "second context creation failed"; return; }

    const int N = 1024;
    std::vector<float> src(N), got(N, 0.0f);
    for (int k = 0; k < N; ++k) src[k] = (float)k * 0.5f;

    // ctx1 建 buffer
    glXMakeCurrent(g.dpy, g.win, g.ctx);
    GLuint buf = 0;
    pglGenBuffers(1, &buf);
    pglBindBuffer(GL_ARRAY_BUFFER, buf);
    pglBufferData(GL_ARRAY_BUFFER, N * sizeof(float), 0, GL_DYNAMIC_DRAW);

    // ctx2 写入
    glXMakeCurrent(g.dpy, g.win, ctx2);
    pglBindBuffer(GL_ARRAY_BUFFER, buf);
    pglBufferData(GL_ARRAY_BUFFER, N * sizeof(float), src.data(), GL_DYNAMIC_DRAW);
    GLsync sync = pglFenceSync ? pglFenceSync(GL_SYNC_GPU_COMMANDS_COMPLETE, 0) : 0;
    glFlush();

    // ctx1 等并读回
    glXMakeCurrent(g.dpy, g.win, g.ctx);
    if (sync && pglClientWaitSync) {
        pglClientWaitSync(sync, GL_SYNC_FLUSH_COMMANDS_BIT, 2000000000ull); // 2s
        pglDeleteSync(sync);
    }
    pglBindBuffer(GL_ARRAY_BUFFER, buf);
    pglGetBufferSubData(GL_ARRAY_BUFFER, 0, N * sizeof(float), got.data());

    int diff = 0;
    for (int k = 0; k < N; ++k) if (got[k] != src[k]) ++diff;

    c.sharedContext = (diff == 0);
    std::ostringstream oss;
    oss << (diff == 0 ? "verified write-in-ctx2/read-in-ctx1"
                      : ("mismatch bytes=" + std::to_string(diff)));
    c.sharedContextNote = oss.str();

    glXDestroyContext(g.dpy, ctx2);
}

// ---------------------------------------------------------------------------
// 4. 着色器
// ---------------------------------------------------------------------------
static GLuint make_program(const char* vs, const char* fs) {
    if (!pglCreateProgram) return 0;
    GLuint v = pglCreateShader(GL_VERTEX_SHADER);
    pglShaderSource(v, 1, &vs, 0);
    pglCompileShader(v);
    GLint ok = 0;
    pglGetShaderiv(v, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[1024] = {0};
        pglGetShaderInfoLog(v, sizeof(log), 0, log);
        printf("  [shader] VS 编译失败: %s\n", log);
        return 0;
    }
    GLuint f = pglCreateShader(GL_FRAGMENT_SHADER);
    pglShaderSource(f, 1, &fs, 0);
    pglCompileShader(f);
    pglGetShaderiv(f, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[1024] = {0};
        pglGetShaderInfoLog(f, sizeof(log), 0, log);
        printf("  [shader] FS 编译失败: %s\n", log);
        return 0;
    }
    GLuint p = pglCreateProgram();
    pglAttachShader(p, v);
    pglAttachShader(p, f);
    pglLinkProgram(p);
    pglGetProgramiv(p, GL_LINK_STATUS, &ok);
    if (!ok) {
        char log[1024] = {0};
        pglGetProgramInfoLog(p, sizeof(log), 0, log);
        printf("  [shader] LINK 失败: %s\n", log);
        return 0;
    }
    return p;
}

// ---------------------------------------------------------------------------
// 5. 三角形吞吐基准
// ---------------------------------------------------------------------------
static const char* VS_SRC =
    "#version 330 core\n"
    "layout(location=0) in vec2 aPos;\n"
    "void main(){ gl_Position = vec4(aPos, 0.0, 1.0); }\n";

static const char* FS_SRC =
    "#version 330 core\n"
    "out vec4 oColor;\n"
    "void main(){ oColor = vec4(0.2, 0.6, 0.9, 1.0); }\n";

static void bench_throughput(Glx& g, Caps& c, int w, int h, double frameBudgetMs) {
    GLuint prog = make_program(VS_SRC, FS_SRC);
    if (!prog) { printf("  [bench] 着色器不可用，跳过\n"); return; }

    // 建一张 S×S 的网格，2*S*S 个三角形
    const int S = 128;                    // 32768 triangles
    const GLsizei gridTris = 2 * S * S;
    std::vector<float>    pos;
    std::vector<uint32_t> idx;
    pos.reserve((S + 1) * (S + 1) * 2);
    idx.reserve(gridTris * 3);
    for (int y = 0; y <= S; ++y)
        for (int x = 0; x <= S; ++x) {
            pos.push_back(-1.0f + 2.0f * x / S);
            pos.push_back(-1.0f + 2.0f * y / S);
        }
    for (int y = 0; y < S; ++y)
        for (int x = 0; x < S; ++x) {
            uint32_t a = y * (S + 1) + x, b = a + 1, d = a + (S + 1), e = d + 1;
            idx.push_back(a); idx.push_back(b); idx.push_back(e);
            idx.push_back(a); idx.push_back(e); idx.push_back(d);
        }

    GLuint vao = 0, vbo = 0, ibo = 0;
    pglGenVertexArrays(1, &vao);
    pglBindVertexArray(vao);
    pglGenBuffers(1, &vbo);
    pglBindBuffer(GL_ARRAY_BUFFER, vbo);
    pglBufferData(GL_ARRAY_BUFFER, pos.size() * sizeof(float), pos.data(), GL_STATIC_DRAW);
    pglGenBuffers(1, &ibo);
    pglBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ibo);
    pglBufferData(GL_ELEMENT_ARRAY_BUFFER, idx.size() * sizeof(uint32_t), idx.data(), GL_STATIC_DRAW);
    pglVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 2 * sizeof(float), (void*)0);
    pglEnableVertexAttribArray(0);
    pglUseProgram(prog);

    glViewport(0, 0, w, h);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);

    // 旁路 vsync
    typedef void (*PFNSWAPINT)(Display*, GLXDrawable, int);
    PFNSWAPINT swapInt = (PFNSWAPINT)getproc("glXSwapIntervalEXT");
    if (swapInt) swapInt(g.dpy, g.win, 0);
    else {
        typedef int (*PFNSWAPINTM)(int);
        PFNSWAPINTM m = (PFNSWAPINTM)getproc("glXSwapIntervalMESA");
        if (m) m(0);
    }

    // 每次 draw 32768 个三角形，重复 rep 次
    auto run = [&](int rep, int frames) -> double {
        double t0 = now_sec();
        for (int f = 0; f < frames; ++f) {
            glClearColor(0.1f, 0.1f, 0.12f, 1.0f);
            glClear(GL_COLOR_BUFFER_BIT);
            for (int r = 0; r < rep; ++r)
                glDrawElements(GL_TRIANGLES, gridTris * 3, GL_UNSIGNED_INT, 0);
            glXSwapBuffers(g.dpy, g.win);
        }
        glFinish();
        double t1 = now_sec();
        return (t1 - t0) / frames;   // 秒/帧
    };

    // 预热
    run(1, 3);

    // 逐级加压，找到大约落在 5ms 附近的档位
    int bestRep = 1;
    double bestPerFrame = 0.0;
    for (int rep = 1; rep <= 512; rep *= 2) {
        double per = run(rep, 8);
        bestRep = rep;
        bestPerFrame = per;
        if (per > 0.005) break;
    }

    double trisPerFrame = (double)gridTris * bestRep;
    c.triPerSec  = trisPerFrame / bestPerFrame;
    c.triAt588ms = c.triPerSec * (frameBudgetMs / 1000.0);
    c.benchW = w; c.benchH = h;
    c.benchDone = true;

    printf("  [bench] %dx%d  rep=%d  tris/frame=%.0f  ms/frame=%.3f  tris/s=%.0f\n",
           w, h, bestRep, trisPerFrame, bestPerFrame * 1000.0, c.triPerSec);
    printf("  [bench] %.2f ms 预算内可提交约 %.2f 万三角形\n",
           frameBudgetMs, c.triAt588ms / 10000.0);

    // draw call 提交成本：200 个小 draw
    {
        const int DRAWS = 200;
        double t0 = now_sec();
        for (int f = 0; f < 20; ++f) {
            glClear(GL_COLOR_BUFFER_BIT);
            for (int d = 0; d < DRAWS; ++d)
                glDrawElements(GL_TRIANGLES, gridTris * 3, GL_UNSIGNED_INT, 0);
            glXSwapBuffers(g.dpy, g.win);
        }
        glFinish();
        double t1 = now_sec();
        c.drawCallUs = (t1 - t0) / 20.0 / DRAWS * 1e6;
        printf("  [bench] 单次 draw call 提交成本 ≈ %.2f us（含 GPU 开销）\n", c.drawCallUs);
    }
}

// ---------------------------------------------------------------------------
// 6. 显示模式
// ---------------------------------------------------------------------------
static void probe_display(Glx& g, Caps& c) {
#ifdef HAVE_XRANDR
    int evBase = 0, errBase = 0;
    if (!XRRQueryExtension(g.dpy, &evBase, &errBase)) {
        c.modes.push_back("XRandR unavailable");
        return;
    }
    Window root = DefaultRootWindow(g.dpy);
    XRRScreenResources* res = XRRGetScreenResourcesCurrent(g.dpy, root);
    if (!res) return;
    if (res->ncrtc > 0) {
        XRRCrtcInfo* crtc = XRRGetCrtcInfo(g.dpy, res, res->crtcs[0]);
        if (crtc) {
            c.dispW = (int)crtc->width;
            c.dispH = (int)crtc->height;
            for (int m = 0; m < res->nmode; ++m) {
                XRRModeInfo& mi = res->modes[m];
                if (mi.id == crtc->mode && mi.hTotal && mi.vTotal) {
                    c.refreshHz = (double)mi.dotClock / ((double)mi.hTotal * (double)mi.vTotal);
                }
            }
            XRRFreeCrtcInfo(crtc);
        }
    }
    for (int m = 0; m < res->nmode && (int)c.modes.size() < 40; ++m) {
        XRRModeInfo& mi = res->modes[m];
        if (!mi.hTotal || !mi.vTotal) continue;
        double hz = (double)mi.dotClock / ((double)mi.hTotal * (double)mi.vTotal);
        char buf[96];
        snprintf(buf, sizeof(buf), "%ux%u@%.1f", mi.width, mi.height, hz);
        c.modes.push_back(buf);
    }
    XRRFreeScreenResources(res);
#else
    (void)g; (void)c;
    c.modes.push_back("built without XRandR");
#endif
}

// ---------------------------------------------------------------------------
// 7. 另建一个 core 上下文，单独报告 core profile 版本
//    国产驱动常见现象：兼容 profile 报 4.1，core profile 只有 3.3 甚至 3.1
// ---------------------------------------------------------------------------
static void probe_core_context(Caps& c) {
    Glx g2;
    if (!create_window_and_ctx(g2, true, 3, 3)) return;
    c.coreVersion = gl_str(GL_VERSION);
    c.coreGlsl    = gl_str(GL_SHADING_LANGUAGE_VERSION);

    if (pglGetStringi == 0) { LOAD(PFNGLGETSTRINGIPROC, pglGetStringi, "glGetStringi"); }

    glXMakeCurrent(g2.dpy, None, 0);
    glXDestroyContext(g2.dpy, g2.ctx);
    XDestroyWindow(g2.dpy, g2.win);
    XFree(g2.vi);
    XCloseDisplay(g2.dpy);
}

// ---------------------------------------------------------------------------
// main
// ---------------------------------------------------------------------------
int main(int argc, char** argv) {
    int  width  = 1920;
    int  height = 1080;
    bool wantCore = true;
    bool doBench  = true;
    std::string jsonPath = "caps.json";
    double budgetMs = 5.88;

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--res" && i + 1 < argc) { sscanf(argv[++i], "%dx%d", &width, &height); }
        else if (a == "--compat") wantCore = false;
        else if (a == "--no-bench") doBench = false;
        else if (a == "--json" && i + 1 < argc) jsonPath = argv[++i];
        else if (a == "--budget" && i + 1 < argc) budgetMs = atof(argv[++i]);
        else if (a == "--help") {
            printf("用法: %s [--res 2560x1440] [--compat] [--no-bench] [--json caps.json] [--budget 5.88]\n", argv[0]);
            return 0;
        }
    }

    printf("=== meshview_probe ===\n");

    Glx g;
    if (!create_window_and_ctx(g, wantCore, 3, 3)) {
        printf("FATAL: 无法创建 GLX 上下文。检查 DISPLAY、显卡驱动、glxinfo -B\n");
        return 1;
    }
    load_all();

    Caps c;
    probe_gl_strings(c);
    probe_extensions(c);
    probe_features(c);

    printf("  vendor   : %s\n", c.glVendor.c_str());
    printf("  renderer : %s\n", c.glRenderer.c_str());
    printf("  version  : %s   (%s)\n", c.glVersion.c_str(), c.profile.c_str());
    printf("  glsl     : %s\n", c.glslVersion.c_str());
    printf("  扩展数   : %d\n", c.extCount);

    probe_shared_context(g, c);
    printf("  共享上下文: %s (%s)\n", c.sharedContext ? "可用" : "不可用", c.sharedContextNote.c_str());

    probe_core_context(c);
    if (!c.coreVersion.empty())
        printf("  core 上下文: %s\n", c.coreVersion.c_str());

    probe_display(g, c);
    if (c.dispW)
        printf("  当前模式 : %dx%d @ %.1f Hz\n", c.dispW, c.dispH, c.refreshHz);

    if (doBench) bench_throughput(g, c, width, height, budgetMs);

    // ---- 写 JSON ----
    {
        std::ofstream o(jsonPath.c_str());
        o << "{\n";
        o << "  \"gl\": {\"vendor\":\"" << json_escape(c.glVendor)
          << "\",\"renderer\":\"" << json_escape(c.glRenderer)
          << "\",\"version\":\"" << json_escape(c.glVersion)
          << "\",\"glsl\":\"" << json_escape(c.glslVersion)
          << "\",\"profile\":\"" << c.profile
          << "\",\"major\":" << c.major << ",\"minor\":" << c.minor
          << ",\"core_context_version\":\"" << json_escape(c.coreVersion) << "\"},\n";
        o << "  \"extensions\": {\"count\":" << c.extCount << ",\"matched\":[";
        for (size_t i = 0; i < c.extMatched.size(); ++i)
            o << (i ? "," : "") << "\"" << json_escape(c.extMatched[i]) << "\"";
        o << "]},\n";
        o << "  \"features\": {"
          << "\"vao\":"         << (c.vao ? "true" : "false") << ","
          << "\"fbo\":"         << (c.fbo ? "true" : "false") << ","
          << "\"tbo\":"         << (c.tbo ? "true" : "false") << ","
          << "\"instanced\":"   << (c.instanced ? "true" : "false") << ","
          << "\"divisor\":"     << (c.divisor ? "true" : "false") << ","
          << "\"sampler_object\":" << (c.samplerObject ? "true" : "false") << ","
          << "\"multidraw_basevertex\":" << (c.multidrawBV ? "true" : "false") << ","
          << "\"pbo\":"         << (c.pbo ? "true" : "false") << ","
          << "\"fence_sync\":"  << (c.fenceSync ? "true" : "false") << ","
          << "\"persistent_map\":" << (c.persistentMap ? "true" : "false") << ","
          << "\"geometry_shader\":" << (c.geomShader ? "true" : "false") << ","
          << "\"shared_context\":" << (c.sharedContext ? "true" : "false")
          << "},\n";
        o << "  \"shared_context_note\": \"" << json_escape(c.sharedContextNote) << "\",\n";
        o << "  \"display\": {\"width\":" << c.dispW << ",\"height\":" << c.dispH
          << ",\"refresh_hz\":" << c.refreshHz << ",\"modes\":[";
        for (size_t i = 0; i < c.modes.size(); ++i)
            o << (i ? "," : "") << "\"" << json_escape(c.modes[i]) << "\"";
        o << "]},\n";
        o << "  \"bench\": {\"done\":" << (c.benchDone ? "true" : "false")
          << ",\"width\":" << c.benchW << ",\"height\":" << c.benchH
          << ",\"tri_per_sec\":" << c.triPerSec
          << ",\"tri_at_budget\":" << c.triAt588ms
          << ",\"budget_ms\":" << budgetMs
          << ",\"drawcall_us\":" << c.drawCallUs << "},\n";
        o << "  \"verdict\": {"
          << "\"supports_3_3_core\":"
          << (((c.major > 3) || (c.major == 3 && c.minor >= 3)) ? "true" : "false") << ","
          << "\"meets_2m_tris_170hz\":" << ((c.triAt588ms >= 2000000.0) ? "true" : "false") << "}\n";
        o << "}\n";
    }

    printf("--- 能力矩阵 ---\n");
    printf("  VAO %d | FBO %d | TBO %d | instanced %d | divisor %d | sampler %d\n",
           c.vao, c.fbo, c.tbo, c.instanced, c.divisor, c.samplerObject);
    printf("  multidrawBV %d | PBO %d | fenceSync %d | persistentMap %d | geomShader %d\n",
           c.multidrawBV, c.pbo, c.fenceSync, c.persistentMap, c.geomShader);
    printf("--- 判定 ---\n");
    printf("  支持 GL 3.3 Core : %s\n",
           ((c.major > 3) || (c.major == 3 && c.minor >= 3)) ? "是" : "否");
    if (c.benchDone) {
        printf("  170Hz 可提交三角形: %.0f 万（目标 200 万）: %s\n",
               c.triAt588ms / 10000.0,
               (c.triAt588ms >= 2000000.0) ? "达标" : "不达标，需下调 LOD 或分辨率");
    }
    printf("已写出 %s\n", jsonPath.c_str());

    glXMakeCurrent(g.dpy, None, 0);
    glXDestroyContext(g.dpy, g.ctx);
    XDestroyWindow(g.dpy, g.win);
    XFree(g.vi);
    XCloseDisplay(g.dpy);
    return 0;
}