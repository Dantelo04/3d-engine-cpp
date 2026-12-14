// Cargador mínimo de OpenGL 4.3: sólo las funciones que usa este proyecto.
// Así no dependemos de GLAD/GLEW (menos cosas que instalar).
#pragma once
#include <cstddef>
#include <cstdint>

#if defined(_WIN32) && !defined(_WIN64)
#define MOTOR_GLAPI __stdcall
#else
#define MOTOR_GLAPI
#endif

using GLenum = unsigned int;
using GLuint = unsigned int;
using GLint = int;
using GLsizei = int;
using GLboolean = unsigned char;
using GLbitfield = unsigned int;
using GLfloat = float;
using GLchar = char;
using GLubyte = unsigned char;
using GLsizeiptr = std::ptrdiff_t;
using GLintptr = std::ptrdiff_t;

constexpr GLenum GL_COMPUTE_SHADER = 0x91B9;
constexpr GLenum GL_VERTEX_SHADER = 0x8B31;
constexpr GLenum GL_FRAGMENT_SHADER = 0x8B30;
constexpr GLenum GL_COMPILE_STATUS = 0x8B81;
constexpr GLenum GL_LINK_STATUS = 0x8B82;
constexpr GLenum GL_INFO_LOG_LENGTH = 0x8B84;
constexpr GLenum GL_SHADER_STORAGE_BUFFER = 0x90D2;
constexpr GLenum GL_DYNAMIC_DRAW = 0x88E8;
constexpr GLenum GL_TEXTURE_2D = 0x0DE1;
constexpr GLenum GL_TEXTURE0 = 0x84C0;
constexpr GLenum GL_RGBA32F = 0x8814;
constexpr GLenum GL_RGBA = 0x1908;
constexpr GLenum GL_RGB = 0x1907;
constexpr GLenum GL_FLOAT = 0x1406;
constexpr GLenum GL_UNSIGNED_BYTE = 0x1401;
constexpr GLenum GL_TEXTURE_MIN_FILTER = 0x2801;
constexpr GLenum GL_TEXTURE_MAG_FILTER = 0x2800;
constexpr GLenum GL_TEXTURE_WRAP_S = 0x2802;
constexpr GLenum GL_TEXTURE_WRAP_T = 0x2803;
constexpr GLenum GL_CLAMP_TO_EDGE = 0x812F;
constexpr GLenum GL_LINEAR = 0x2601;
constexpr GLenum GL_READ_WRITE = 0x88BA;
constexpr GLenum GL_TRIANGLES = 0x0004;
constexpr GLenum GL_COLOR_BUFFER_BIT = 0x4000;
constexpr GLenum GL_VENDOR = 0x1F00;
constexpr GLenum GL_RENDERER = 0x1F01;
constexpr GLenum GL_VERSION = 0x1F02;
constexpr GLenum GL_PACK_ALIGNMENT = 0x0D05;
constexpr GLbitfield GL_SHADER_IMAGE_ACCESS_BARRIER_BIT = 0x00000020;
constexpr GLbitfield GL_TEXTURE_FETCH_BARRIER_BIT = 0x00000008;

namespace gl {
#define GL_FUNCS(X)                                                                                  \
    X(GLuint, CreateShader, (GLenum type))                                                           \
    X(void, ShaderSource, (GLuint s, GLsizei n, const GLchar* const* str, const GLint* len))         \
    X(void, CompileShader, (GLuint s))                                                               \
    X(void, GetShaderiv, (GLuint s, GLenum p, GLint* v))                                             \
    X(void, GetShaderInfoLog, (GLuint s, GLsizei max, GLsizei* len, GLchar* log))                    \
    X(void, DeleteShader, (GLuint s))                                                                \
    X(GLuint, CreateProgram, ())                                                                     \
    X(void, AttachShader, (GLuint p, GLuint s))                                                      \
    X(void, LinkProgram, (GLuint p))                                                                 \
    X(void, GetProgramiv, (GLuint p, GLenum e, GLint* v))                                            \
    X(void, GetProgramInfoLog, (GLuint p, GLsizei max, GLsizei* len, GLchar* log))                   \
    X(void, DeleteProgram, (GLuint p))                                                               \
    X(void, UseProgram, (GLuint p))                                                                  \
    X(GLint, GetUniformLocation, (GLuint p, const GLchar* name))                                     \
    X(void, Uniform1i, (GLint l, GLint v))                                                           \
    X(void, Uniform1f, (GLint l, GLfloat v))                                                         \
    X(void, Uniform2f, (GLint l, GLfloat a, GLfloat b))                                              \
    X(void, Uniform3f, (GLint l, GLfloat a, GLfloat b, GLfloat c))                                   \
    X(void, GenBuffers, (GLsizei n, GLuint* b))                                                      \
    X(void, DeleteBuffers, (GLsizei n, const GLuint* b))                                             \
    X(void, BindBuffer, (GLenum t, GLuint b))                                                        \
    X(void, BufferData, (GLenum t, GLsizeiptr size, const void* data, GLenum usage))                 \
    X(void, BindBufferBase, (GLenum t, GLuint index, GLuint b))                                      \
    X(void, GenVertexArrays, (GLsizei n, GLuint* a))                                                 \
    X(void, DeleteVertexArrays, (GLsizei n, const GLuint* a))                                        \
    X(void, BindVertexArray, (GLuint a))                                                             \
    X(void, DrawArrays, (GLenum mode, GLint first, GLsizei count))                                   \
    X(void, DispatchCompute, (GLuint x, GLuint y, GLuint z))                                         \
    X(void, MemoryBarrier, (GLbitfield b))                                                           \
    X(void, BindImageTexture, (GLuint unit, GLuint tex, GLint level, GLboolean layered, GLint layer, \
                               GLenum access, GLenum format))                                        \
    X(void, GenTextures, (GLsizei n, GLuint* t))                                                     \
    X(void, DeleteTextures, (GLsizei n, const GLuint* t))                                            \
    X(void, BindTexture, (GLenum t, GLuint tex))                                                     \
    X(void, ActiveTexture, (GLenum t))                                                               \
    X(void, TexParameteri, (GLenum t, GLenum p, GLint v))                                            \
    X(void, TexImage2D, (GLenum t, GLint lvl, GLint ifmt, GLsizei w, GLsizei h, GLint b, GLenum fmt, \
                         GLenum type, const void* data))                                             \
    X(void, Viewport, (GLint x, GLint y, GLsizei w, GLsizei h))                                      \
    X(void, ClearColor, (GLfloat r, GLfloat g, GLfloat b, GLfloat a))                                \
    X(void, Clear, (GLbitfield m))                                                                   \
    X(void, Finish, ())                                                                              \
    X(void, PixelStorei, (GLenum p, GLint v))                                                        \
    X(void, ReadPixels, (GLint x, GLint y, GLsizei w, GLsizei h, GLenum fmt, GLenum type, void* d))  \
    X(const GLubyte*, GetString, (GLenum name))

#define GL_DECLARE(ret, name, args) \
    using PFN_##name = ret(MOTOR_GLAPI*) args; \
    extern PFN_##name name;
GL_FUNCS(GL_DECLARE)
#undef GL_DECLARE

using LoaderFn = void* (*)(const char* name);
// Carga todas las funciones. Devuelve el nombre de la primera que falte, o nullptr si todo bien.
const char* load(LoaderFn loader);
}  // namespace gl
