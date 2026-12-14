// GL 入口点加载
#include "meshview/gl_api.h"

#include <cstring>

namespace mvw {
namespace gl {

int load_api(Api& api, ProcResolver resolver) {
    std::memset(&api, 0, sizeof(api));
    if (!resolver) return 999;

    int missing = 0;

#define MVW_GET(field, type, name)                                  \
    do {                                                            \
        api.field = (type)resolver(name);                           \
        if (!api.field) ++missing;                                  \
    } while (0)

    MVW_GET(ClearColor, PFN_GL_CLEARCOLOR, "glClearColor");
    MVW_GET(Clear, PFN_GL_CLEAR, "glClear");
    MVW_GET(ClearDepth, PFN_GL_CLEAR_DEPTH, "glClearDepth");
    MVW_GET(Viewport, PFN_GL_VIEWPORT, "glViewport");
    MVW_GET(Enable, PFN_GL_ENABLE, "glEnable");
    MVW_GET(Disable, PFN_GL_DISABLE, "glDisable");
    MVW_GET(DepthFunc, PFN_GL_DEPTHFUNC, "glDepthFunc");
    MVW_GET(DepthMask, PFN_GL_DEPTHMASK, "glDepthMask");
    MVW_GET(BlendFunc, PFN_GL_BLENDFUNC, "glBlendFunc");
    MVW_GET(CullFace, PFN_GL_CULLFACE, "glCullFace");
    MVW_GET(FrontFace, PFN_GL_FRONTFACE, "glFrontFace");
    MVW_GET(LineWidth, PFN_GL_LINEWIDTH, "glLineWidth");
    MVW_GET(PolygonOffset, PFN_GL_POLYGONOFFSET, "glPolygonOffset");
    MVW_GET(PolygonMode, PFN_GL_POLYGONMODE, "glPolygonMode");
    MVW_GET(GetError, PFN_GL_GETERROR, "glGetError");
    MVW_GET(GetString, PFN_GL_GETSTRING, "glGetString");
    MVW_GET(GetIntegerv, PFN_GL_GETINTEGERV, "glGetIntegerv");
    MVW_GET(ReadPixels, PFN_GL_READPIXELS, "glReadPixels");
    MVW_GET(PixelStorei, PFN_GL_PIXELSTOREI, "glPixelStorei");
    MVW_GET(Hint, PFN_GL_HINT, "glHint");
    MVW_GET(Finish, PFN_GL_FINISH, "glFinish");
    MVW_GET(Flush, PFN_GL_FLUSH, "glFlush");

    MVW_GET(GenBuffers, PFN_GL_GENBUFFERS, "glGenBuffers");
    MVW_GET(DeleteBuffers, PFN_GL_DELETEBUFFERS, "glDeleteBuffers");
    MVW_GET(BindBuffer, PFN_GL_BINDBUFFER, "glBindBuffer");
    MVW_GET(BufferData, PFN_GL_BUFFERDATA, "glBufferData");
    MVW_GET(BufferSubData, PFN_GL_BUFFERSUBDATA, "glBufferSubData");
    MVW_GET(CopyBufferSubData, PFN_GL_COPYBUFFERSUBDATA, "glCopyBufferSubData");

    MVW_GET(GenVertexArrays, PFN_GL_GENVERTEXARRAYS, "glGenVertexArrays");
    MVW_GET(DeleteVertexArrays, PFN_GL_DELETEVERTEXARRAYS, "glDeleteVertexArrays");
    MVW_GET(BindVertexArray, PFN_GL_BINDVERTEXARRAY, "glBindVertexArray");
    MVW_GET(EnableVertexAttribArray, PFN_GL_ENABLEVERTEXATTRIBARRAY, "glEnableVertexAttribArray");
    MVW_GET(VertexAttribPointer, PFN_GL_VERTEXATTRIBPOINTER, "glVertexAttribPointer");
    MVW_GET(VertexAttribDivisor, PFN_GL_VERTEXATTRIBDIVISOR, "glVertexAttribDivisor");

    MVW_GET(CreateShader, PFN_GL_CREATESHADER, "glCreateShader");
    MVW_GET(ShaderSource, PFN_GL_SHADERSOURCE, "glShaderSource");
    MVW_GET(CompileShader, PFN_GL_COMPILESHADER, "glCompileShader");
    MVW_GET(GetShaderiv, PFN_GL_GETSHADERIV, "glGetShaderiv");
    MVW_GET(GetShaderInfoLog, PFN_GL_GETSHADERINFOLOG, "glGetShaderInfoLog");
    MVW_GET(DeleteShader, PFN_GL_DELETESHADER, "glDeleteShader");
    MVW_GET(CreateProgram, PFN_GL_CREATEPROGRAM, "glCreateProgram");
    MVW_GET(LinkProgram, PFN_GL_LINKPROGRAM, "glLinkProgram");
    MVW_GET(GetProgramiv, PFN_GL_GETPROGRAMIV, "glGetProgramiv");
    MVW_GET(GetProgramInfoLog, PFN_GL_GETPROGRAMINFOLOG, "glGetProgramInfoLog");
    MVW_GET(UseProgram, PFN_GL_USEPROGRAM, "glUseProgram");
    MVW_GET(DeleteProgram, PFN_GL_DELETEPROGRAM, "glDeleteProgram");
    MVW_GET(GetUniformLocation, PFN_GL_GETUNIFORMLOCATION, "glGetUniformLocation");
    MVW_GET(Uniform1i, PFN_GL_UNIFORM1I, "glUniform1i");
    MVW_GET(Uniform1f, PFN_GL_UNIFORM1F, "glUniform1f");
    MVW_GET(Uniform3f, PFN_GL_UNIFORM3F, "glUniform3f");
    MVW_GET(Uniform4f, PFN_GL_UNIFORM4F, "glUniform4f");
    MVW_GET(UniformMatrix4fv, PFN_GL_UNIFORMMATRIX4FV, "glUniformMatrix4fv");

    MVW_GET(DrawElements, PFN_GL_DRAWELEMENTS, "glDrawElements");
    MVW_GET(DrawElementsInstanced, PFN_GL_DRAWELEMENTSINSTANCED, "glDrawElementsInstanced");
    MVW_GET(DrawArrays, PFN_GL_DRAWARRAYS, "glDrawArrays");
    MVW_GET(MultiDrawElementsBaseVertex, PFN_GL_MULTIDRAWELEMENTSBASEVERTEX, "glMultiDrawElementsBaseVertex");

    MVW_GET(GenFramebuffers, PFN_GL_GENFRAMEBUFFERS, "glGenFramebuffers");
    MVW_GET(DeleteFramebuffers, PFN_GL_DELETEFRAMEBUFFERS, "glDeleteFramebuffers");
    MVW_GET(BindFramebuffer, PFN_GL_BINDFRAMEBUFFER, "glBindFramebuffer");
    MVW_GET(FramebufferTexture2D, PFN_GL_FRAMEBUFFERTEXTURE2D, "glFramebufferTexture2D");
    MVW_GET(FramebufferRenderbuffer, PFN_GL_FRAMEBUFFERRENDERBUFFER, "glFramebufferRenderbuffer");
    MVW_GET(CheckFramebufferStatus, PFN_GL_CHECKFRAMEBUFFERSTATUS, "glCheckFramebufferStatus");
    MVW_GET(DrawBuffers, PFN_GL_DRAWBUFFERS, "glDrawBuffers");
    MVW_GET(ReadBuffer, PFN_GL_READBUFFER, "glReadBuffer");
    MVW_GET(GenRenderbuffers, PFN_GL_GENRENDERBUFFERS, "glGenRenderbuffers");
    MVW_GET(DeleteRenderbuffers, PFN_GL_DELETERENDERBUFFERS, "glDeleteRenderbuffers");
    MVW_GET(BindRenderbuffer, PFN_GL_BINDRENDERBUFFER, "glBindRenderbuffer");
    MVW_GET(RenderbufferStorage, PFN_GL_RENDERBUFFERSTORAGE, "glRenderbufferStorage");

    MVW_GET(GenTextures, PFN_GL_GENTEXTURES, "glGenTextures");
    MVW_GET(DeleteTextures, PFN_GL_DELETETEXTURES, "glDeleteTextures");
    MVW_GET(BindTexture, PFN_GL_BINDTEXTURE, "glBindTexture");
    MVW_GET(TexImage2D, PFN_GL_TEXIMAGE2D, "glTexImage2D");
    MVW_GET(TexParameteri, PFN_GL_TEXPARAMETERI, "glTexParameteri");
    MVW_GET(ActiveTexture, PFN_GL_ACTIVETEXTURE, "glActiveTexture");
    MVW_GET(TexBuffer, PFN_GL_TEXBUFFER, "glTexBuffer");

#undef MVW_GET

    // glAttachShader 的 typedef 名与宏拼出来的不一致，单独补一次
    api.AttachShader = (PFN_GL_ATTACHSHADER)resolver("glAttachShader");
    if (!api.AttachShader) ++missing;

    return missing;
}

} // namespace gl
} // namespace mvw