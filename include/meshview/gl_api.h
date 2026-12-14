// 自绘 GL 3.3 Core 子集头文件
//
// 为什么不用 glbinding / glad / glext.h：
//   1. 国产化环境里多一个需要编译的依赖就多一处失败点
//   2. 麒麟上的 GL 头版本可能很旧，缺 3.3 的枚举
//   3. 我们只需要 40 来个函数，自己声明比引框架干净
// 加载方式：Windows 走 wglGetProcAddress，Linux 走 glXGetProcAddressARB。
#pragma once

#include <cstddef>

namespace mvw {
namespace gl {

typedef unsigned int   GLenum;
typedef unsigned char  GLboolean;
typedef unsigned int   GLbitfield;
typedef void           GLvoid;
typedef signed char    GLbyte;
typedef short          GLshort;
typedef int            GLint;
typedef unsigned char  GLubyte;
typedef unsigned short GLushort;
typedef unsigned int   GLuint;
typedef int            GLsizei;
typedef float          GLfloat;
typedef double         GLdouble;
typedef char           GLchar;
typedef std::ptrdiff_t GLintptr;
typedef std::ptrdiff_t GLsizeiptr;

// ---- 常量（只列用到的）----
// 注意：Windows 的 GL/gl.h 与 Qt 会预先定义同名宏，
// 这里每个都加 #ifndef 保护，避免重定义冲突。
#ifndef GL_FALSE
#define GL_FALSE 0
#endif
#ifndef GL_TRUE
#define GL_TRUE 1
#endif
#ifndef GL_TRIANGLES
#define GL_TRIANGLES 0x0004
#endif
#ifndef GL_LINES
#define GL_LINES 0x0001
#endif
#ifndef GL_POINTS
#define GL_POINTS 0x0000
#endif
#ifndef GL_DEPTH_TEST
#define GL_DEPTH_TEST 0x0B71
#endif
#ifndef GL_CULL_FACE
#define GL_CULL_FACE 0x0B44
#endif
#ifndef GL_BLEND
#define GL_BLEND 0x0BE2
#endif
#ifndef GL_BACK
#define GL_BACK 0x0405
#endif
#ifndef GL_FRONT
#define GL_FRONT 0x0404
#endif
#ifndef GL_CCW
#define GL_CCW 0x0901
#endif
#ifndef GL_CW
#define GL_CW 0x0900
#endif
#ifndef GL_LEQUAL
#define GL_LEQUAL 0x0203
#endif
#ifndef GL_LESS
#define GL_LESS 0x0201
#endif
#ifndef GL_SRC_ALPHA
#define GL_SRC_ALPHA 0x0302
#endif
#ifndef GL_ONE_MINUS_SRC_ALPHA
#define GL_ONE_MINUS_SRC_ALPHA 0x0303
#endif
#ifndef GL_PROGRAM_POINT_SIZE
#define GL_PROGRAM_POINT_SIZE 0x8642
#endif

#ifndef GL_COLOR_BUFFER_BIT
#define GL_COLOR_BUFFER_BIT 0x00004000
#endif
#ifndef GL_DEPTH_BUFFER_BIT
#define GL_DEPTH_BUFFER_BIT 0x00000100
#endif

#ifndef GL_ARRAY_BUFFER
#define GL_ARRAY_BUFFER 0x8892
#endif
#ifndef GL_ELEMENT_ARRAY_BUFFER
#define GL_ELEMENT_ARRAY_BUFFER 0x8893
#endif
#ifndef GL_PIXEL_PACK_BUFFER
#define GL_PIXEL_PACK_BUFFER 0x88EB
#endif
#ifndef GL_STATIC_DRAW
#define GL_STATIC_DRAW 0x88E4
#endif
#ifndef GL_DYNAMIC_DRAW
#define GL_DYNAMIC_DRAW 0x88E8
#endif
#ifndef GL_STREAM_DRAW
#define GL_STREAM_DRAW 0x88E0
#endif
#ifndef GL_COPY_READ_BUFFER
#define GL_COPY_READ_BUFFER 0x8F36
#endif
#ifndef GL_COPY_WRITE_BUFFER
#define GL_COPY_WRITE_BUFFER 0x8F37
#endif

#ifndef GL_VERTEX_SHADER
#define GL_VERTEX_SHADER 0x8B31
#endif
#ifndef GL_FRAGMENT_SHADER
#define GL_FRAGMENT_SHADER 0x8B30
#endif
#ifndef GL_COMPILE_STATUS
#define GL_COMPILE_STATUS 0x8B81
#endif
#ifndef GL_LINK_STATUS
#define GL_LINK_STATUS 0x8B82
#endif
#ifndef GL_INFO_LOG_LENGTH
#define GL_INFO_LOG_LENGTH 0x8B84
#endif
#ifndef GL_FLOAT
#define GL_FLOAT 0x1406
#endif
#ifndef GL_UNSIGNED_SHORT
#define GL_UNSIGNED_SHORT 0x1403
#endif
#ifndef GL_UNSIGNED_INT
#define GL_UNSIGNED_INT 0x1405
#endif
#ifndef GL_UNSIGNED_BYTE
#define GL_UNSIGNED_BYTE 0x1401
#endif

#ifndef GL_FRAMEBUFFER
#define GL_FRAMEBUFFER 0x8D40
#endif
#ifndef GL_RENDERBUFFER
#define GL_RENDERBUFFER 0x8D41
#endif
#ifndef GL_COLOR_ATTACHMENT0
#define GL_COLOR_ATTACHMENT0 0x8CE0
#endif
#ifndef GL_COLOR_ATTACHMENT1
#define GL_COLOR_ATTACHMENT1 0x8CE1
#endif
#ifndef GL_DEPTH_ATTACHMENT
#define GL_DEPTH_ATTACHMENT 0x8D00
#endif
#ifndef GL_FRAMEBUFFER_COMPLETE
#define GL_FRAMEBUFFER_COMPLETE 0x8CD5
#endif
#ifndef GL_DEPTH_COMPONENT24
#define GL_DEPTH_COMPONENT24 0x81A6
#endif
#ifndef GL_DEPTH_COMPONENT
#define GL_DEPTH_COMPONENT 0x1902
#endif
#ifndef GL_RGBA8
#define GL_RGBA8 0x8058
#endif
#ifndef GL_R32UI
#define GL_R32UI 0x8236
#endif
#ifndef GL_RG32UI
#define GL_RG32UI 0x823B
#endif
#ifndef GL_RG_INTEGER
#define GL_RG_INTEGER 0x8227
#endif
#ifndef GL_R32F
#define GL_R32F 0x822E
#endif

#ifndef GL_TEXTURE_2D
#define GL_TEXTURE_2D 0x0DE1
#endif
#ifndef GL_TEXTURE_BUFFER
#define GL_TEXTURE_BUFFER 0x8C2A
#endif
#ifndef GL_TEXTURE_1D
#define GL_TEXTURE_1D 0x0DE0
#endif
#ifndef GL_TEXTURE0
#define GL_TEXTURE0 0x84C0
#endif
#ifndef GL_RGBA
#define GL_RGBA 0x1908
#endif
#ifndef GL_RED
#define GL_RED 0x1903
#endif
#ifndef GL_LINEAR
#define GL_LINEAR 0x2601
#endif
#ifndef GL_NEAREST
#define GL_NEAREST 0x2600
#endif
#ifndef GL_CLAMP_TO_EDGE
#define GL_CLAMP_TO_EDGE 0x812F
#endif

#ifndef GL_VENDOR
#define GL_VENDOR 0x1F00
#endif
#ifndef GL_RENDERER
#define GL_RENDERER 0x1F01
#endif
#ifndef GL_VERSION
#define GL_VERSION 0x1F02
#endif
#ifndef GL_EXTENSIONS
#define GL_EXTENSIONS 0x1F03
#endif

#ifndef GL_LINE_WIDTH
#define GL_LINE_WIDTH 0x0B21
#endif
#ifndef GL_POLYGON_OFFSET_FILL
#define GL_POLYGON_OFFSET_FILL 0x8037
#endif
#ifndef GL_POLYGON_OFFSET_LINE
#define GL_POLYGON_OFFSET_LINE 0x2A02
#endif
#ifndef GL_FILL
#define GL_FILL 0x1B02
#endif
#ifndef GL_LINE
#define GL_LINE 0x1B01
#endif
#ifndef GL_FRONT_AND_BACK
#define GL_FRONT_AND_BACK 0x0408
#endif
#ifndef GL_MAX_TEXTURE_SIZE
#define GL_MAX_TEXTURE_SIZE 0x0D33
#endif
#ifndef GL_VIEWPORT
#define GL_VIEWPORT 0x0BA2
#endif
#ifndef GL_DITHER
#define GL_DITHER 0x0BD0
#endif
#ifndef GL_TEXTURE_WRAP_S
#define GL_TEXTURE_WRAP_S 0x2802
#endif
#ifndef GL_TEXTURE_WRAP_T
#define GL_TEXTURE_WRAP_T 0x2803
#endif
#ifndef GL_TEXTURE_MIN_FILTER
#define GL_TEXTURE_MIN_FILTER 0x2801
#endif
#ifndef GL_TEXTURE_MAG_FILTER
#define GL_TEXTURE_MAG_FILTER 0x2800
#endif
#ifndef GL_FRAMEBUFFER_BINDING
#define GL_FRAMEBUFFER_BINDING 0x8CA6
#endif
#ifndef GL_SCISSOR_TEST
#define GL_SCISSOR_TEST 0x0C11
#endif
#ifndef GL_PACK_ALIGNMENT
#define GL_PACK_ALIGNMENT 0x0D05
#endif

// ---- 函数指针 ----
typedef void      (*PFN_GL_CLEARCOLOR)(GLfloat, GLfloat, GLfloat, GLfloat);
typedef void      (*PFN_GL_CLEAR)(GLbitfield);
typedef void      (*PFN_GL_CLEAR_DEPTH)(GLdouble);
typedef void      (*PFN_GL_VIEWPORT)(GLint, GLint, GLsizei, GLsizei);
typedef void      (*PFN_GL_ENABLE)(GLenum);
typedef void      (*PFN_GL_DISABLE)(GLenum);
typedef void      (*PFN_GL_DEPTHFUNC)(GLenum);
typedef void      (*PFN_GL_DEPTHMASK)(GLboolean);
typedef void      (*PFN_GL_BLENDFUNC)(GLenum, GLenum);
typedef void      (*PFN_GL_CULLFACE)(GLenum);
typedef void      (*PFN_GL_FRONTFACE)(GLenum);
typedef void      (*PFN_GL_LINEWIDTH)(GLfloat);
typedef void      (*PFN_GL_POLYGONOFFSET)(GLfloat, GLfloat);
typedef void      (*PFN_GL_POLYGONMODE)(GLenum, GLenum);
typedef GLenum    (*PFN_GL_GETERROR)(void);
typedef const GLubyte* (*PFN_GL_GETSTRING)(GLenum);
typedef void      (*PFN_GL_GETINTEGERV)(GLenum, GLint*);
typedef void      (*PFN_GL_READPIXELS)(GLint, GLint, GLsizei, GLsizei, GLenum, GLenum, void*);
typedef void      (*PFN_GL_PIXELSTOREI)(GLenum, GLint);
typedef void      (*PFN_GL_HINT)(GLenum, GLenum);
typedef void      (*PFN_GL_FINISH)(void);
typedef void      (*PFN_GL_FLUSH)(void);

typedef void      (*PFN_GL_GENBUFFERS)(GLsizei, GLuint*);
typedef void      (*PFN_GL_DELETEBUFFERS)(GLsizei, const GLuint*);
typedef void      (*PFN_GL_BINDBUFFER)(GLenum, GLuint);
typedef void      (*PFN_GL_BUFFERDATA)(GLenum, GLsizeiptr, const void*, GLenum);
typedef void      (*PFN_GL_BUFFERSUBDATA)(GLenum, GLintptr, GLsizeiptr, const void*);
// GL 3.1 core：同一 buffer 内重叠拷贝是未定义的，只用于跨 buffer 搬数据
typedef void      (*PFN_GL_COPYBUFFERSUBDATA)(GLenum, GLenum, GLintptr, GLintptr, GLsizeiptr);

typedef void      (*PFN_GL_GENVERTEXARRAYS)(GLsizei, GLuint*);
typedef void      (*PFN_GL_DELETEVERTEXARRAYS)(GLsizei, const GLuint*);
typedef void      (*PFN_GL_BINDVERTEXARRAY)(GLuint);
typedef void      (*PFN_GL_ENABLEVERTEXATTRIBARRAY)(GLuint);
typedef void      (*PFN_GL_VERTEXATTRIBPOINTER)(GLuint, GLint, GLenum, GLboolean, GLsizei, const void*);
typedef void      (*PFN_GL_VERTEXATTRIBDIVISOR)(GLuint, GLuint);

typedef GLuint    (*PFN_GL_CREATESHADER)(GLenum);
typedef void      (*PFN_GL_SHADERSOURCE)(GLuint, GLsizei, const GLchar* const*, const GLint*);
typedef void      (*PFN_GL_COMPILESHADER)(GLuint);
typedef void      (*PFN_GL_GETSHADERIV)(GLuint, GLenum, GLint*);
typedef void      (*PFN_GL_GETSHADERINFOLOG)(GLuint, GLsizei, GLsizei*, GLchar*);
typedef void      (*PFN_GL_DELETESHADER)(GLuint);
typedef GLuint    (*PFN_GL_CREATEPROGRAM)(void);
typedef void      (*PFN_GL_ATTACHSHADER)(GLuint, GLuint);
typedef void      (*PFN_GL_LINKPROGRAM)(GLuint);
typedef void      (*PFN_GL_GETPROGRAMIV)(GLuint, GLenum, GLint*);
typedef void      (*PFN_GL_GETPROGRAMINFOLOG)(GLuint, GLsizei, GLsizei*, GLchar*);
typedef void      (*PFN_GL_USEPROGRAM)(GLuint);
typedef void      (*PFN_GL_DELETEPROGRAM)(GLuint);
typedef GLint     (*PFN_GL_GETUNIFORMLOCATION)(GLuint, const GLchar*);
typedef void      (*PFN_GL_UNIFORM1I)(GLint, GLint);
typedef void      (*PFN_GL_UNIFORM1F)(GLint, GLfloat);
typedef void      (*PFN_GL_UNIFORM3F)(GLint, GLfloat, GLfloat, GLfloat);
typedef void      (*PFN_GL_UNIFORM4F)(GLint, GLfloat, GLfloat, GLfloat, GLfloat);
typedef void      (*PFN_GL_UNIFORMMATRIX4FV)(GLint, GLsizei, GLboolean, const GLfloat*);

typedef void      (*PFN_GL_DRAWELEMENTS)(GLenum, GLsizei, GLenum, const void*);
typedef void      (*PFN_GL_DRAWELEMENTSINSTANCED)(GLenum, GLsizei, GLenum, const void*, GLsizei);
typedef void      (*PFN_GL_DRAWARRAYS)(GLenum, GLint, GLsizei);
typedef void      (*PFN_GL_MULTIDRAWELEMENTSBASEVERTEX)(GLenum, const GLsizei*, GLenum, const void* const*, const GLint*);

typedef void      (*PFN_GL_GENFRAMEBUFFERS)(GLsizei, GLuint*);
typedef void      (*PFN_GL_DELETEFRAMEBUFFERS)(GLsizei, const GLuint*);
typedef void      (*PFN_GL_BINDFRAMEBUFFER)(GLenum, GLuint);
typedef void      (*PFN_GL_FRAMEBUFFERTEXTURE2D)(GLenum, GLenum, GLenum, GLuint, GLint);
typedef void      (*PFN_GL_FRAMEBUFFERRENDERBUFFER)(GLenum, GLenum, GLenum, GLuint);
typedef GLenum    (*PFN_GL_CHECKFRAMEBUFFERSTATUS)(GLenum);
typedef void      (*PFN_GL_DRAWBUFFERS)(GLsizei, const GLenum*);
typedef void      (*PFN_GL_READBUFFER)(GLenum);
typedef void      (*PFN_GL_GENRENDERBUFFERS)(GLsizei, GLuint*);
typedef void      (*PFN_GL_DELETERENDERBUFFERS)(GLsizei, const GLuint*);
typedef void      (*PFN_GL_BINDRENDERBUFFER)(GLenum, GLuint);
typedef void      (*PFN_GL_RENDERBUFFERSTORAGE)(GLenum, GLenum, GLsizei, GLsizei);

typedef void      (*PFN_GL_GENTEXTURES)(GLsizei, GLuint*);
typedef void      (*PFN_GL_DELETETEXTURES)(GLsizei, const GLuint*);
typedef void      (*PFN_GL_BINDTEXTURE)(GLenum, GLuint);
typedef void      (*PFN_GL_TEXIMAGE2D)(GLenum, GLint, GLint, GLsizei, GLsizei, GLint, GLenum, GLenum, const void*);
typedef void      (*PFN_GL_TEXPARAMETERI)(GLenum, GLenum, GLint);
typedef void      (*PFN_GL_ACTIVETEXTURE)(GLenum);
typedef void      (*PFN_GL_TEXBUFFER)(GLenum, GLenum, GLuint);

struct Api {
    PFN_GL_CLEARCOLOR            ClearColor;
    PFN_GL_CLEAR                 Clear;
    PFN_GL_CLEAR_DEPTH           ClearDepth;
    PFN_GL_VIEWPORT              Viewport;
    PFN_GL_ENABLE                Enable;
    PFN_GL_DISABLE               Disable;
    PFN_GL_DEPTHFUNC             DepthFunc;
    PFN_GL_DEPTHMASK             DepthMask;
    PFN_GL_BLENDFUNC             BlendFunc;
    PFN_GL_CULLFACE              CullFace;
    PFN_GL_FRONTFACE             FrontFace;
    PFN_GL_LINEWIDTH             LineWidth;
    PFN_GL_POLYGONOFFSET         PolygonOffset;
    PFN_GL_POLYGONMODE           PolygonMode;
    PFN_GL_GETERROR              GetError;
    PFN_GL_GETSTRING             GetString;
    PFN_GL_GETINTEGERV           GetIntegerv;
    PFN_GL_READPIXELS            ReadPixels;
    PFN_GL_PIXELSTOREI           PixelStorei;
    PFN_GL_HINT                  Hint;
    PFN_GL_FINISH                Finish;
    PFN_GL_FLUSH                 Flush;

    PFN_GL_GENBUFFERS            GenBuffers;
    PFN_GL_DELETEBUFFERS         DeleteBuffers;
    PFN_GL_BINDBUFFER            BindBuffer;
    PFN_GL_BUFFERDATA            BufferData;
    PFN_GL_BUFFERSUBDATA         BufferSubData;
    PFN_GL_COPYBUFFERSUBDATA     CopyBufferSubData;

    PFN_GL_GENVERTEXARRAYS       GenVertexArrays;
    PFN_GL_DELETEVERTEXARRAYS    DeleteVertexArrays;
    PFN_GL_BINDVERTEXARRAY       BindVertexArray;
    PFN_GL_ENABLEVERTEXATTRIBARRAY EnableVertexAttribArray;
    PFN_GL_VERTEXATTRIBPOINTER   VertexAttribPointer;
    PFN_GL_VERTEXATTRIBDIVISOR   VertexAttribDivisor;

    PFN_GL_CREATESHADER          CreateShader;
    PFN_GL_SHADERSOURCE          ShaderSource;
    PFN_GL_COMPILESHADER         CompileShader;
    PFN_GL_GETSHADERIV           GetShaderiv;
    PFN_GL_GETSHADERINFOLOG      GetShaderInfoLog;
    PFN_GL_DELETESHADER          DeleteShader;
    PFN_GL_CREATEPROGRAM         CreateProgram;
    PFN_GL_ATTACHSHADER          AttachShader;
    PFN_GL_LINKPROGRAM           LinkProgram;
    PFN_GL_GETPROGRAMIV          GetProgramiv;
    PFN_GL_GETPROGRAMINFOLOG     GetProgramInfoLog;
    PFN_GL_USEPROGRAM            UseProgram;
    PFN_GL_DELETEPROGRAM         DeleteProgram;
    PFN_GL_GETUNIFORMLOCATION    GetUniformLocation;
    PFN_GL_UNIFORM1I             Uniform1i;
    PFN_GL_UNIFORM1F             Uniform1f;
    PFN_GL_UNIFORM3F             Uniform3f;
    PFN_GL_UNIFORM4F             Uniform4f;
    PFN_GL_UNIFORMMATRIX4FV      UniformMatrix4fv;

    PFN_GL_DRAWELEMENTS          DrawElements;
    PFN_GL_DRAWELEMENTSINSTANCED DrawElementsInstanced;
    PFN_GL_DRAWARRAYS            DrawArrays;
    PFN_GL_MULTIDRAWELEMENTSBASEVERTEX MultiDrawElementsBaseVertex;

    PFN_GL_GENFRAMEBUFFERS       GenFramebuffers;
    PFN_GL_DELETEFRAMEBUFFERS    DeleteFramebuffers;
    PFN_GL_BINDFRAMEBUFFER       BindFramebuffer;
    PFN_GL_FRAMEBUFFERTEXTURE2D  FramebufferTexture2D;
    PFN_GL_FRAMEBUFFERRENDERBUFFER FramebufferRenderbuffer;
    PFN_GL_CHECKFRAMEBUFFERSTATUS CheckFramebufferStatus;
    PFN_GL_DRAWBUFFERS           DrawBuffers;
    PFN_GL_READBUFFER            ReadBuffer;
    PFN_GL_GENRENDERBUFFERS      GenRenderbuffers;
    PFN_GL_DELETERENDERBUFFERS   DeleteRenderbuffers;
    PFN_GL_BINDRENDERBUFFER      BindRenderbuffer;
    PFN_GL_RENDERBUFFERSTORAGE   RenderbufferStorage;

    PFN_GL_GENTEXTURES           GenTextures;
    PFN_GL_DELETETEXTURES        DeleteTextures;
    PFN_GL_BINDTEXTURE           BindTexture;
    PFN_GL_TEXIMAGE2D            TexImage2D;
    PFN_GL_TEXPARAMETERI         TexParameteri;
    PFN_GL_ACTIVETEXTURE         ActiveTexture;
    PFN_GL_TEXBUFFER             TexBuffer;
};

// 平台取函数地址（由调用方平台的窗口层提供）
typedef void* (*ProcResolver)(const char* name);

// 加载全部入口点。返回缺失的函数个数，0 表示齐了。
int load_api(Api& api, ProcResolver resolver);

} // namespace gl
} // namespace mvw