#include "Renderer.h"
#include <cstdio>
#include "Shaders.h"

namespace {
bool checkShader(GLuint s, std::string& error, const char* what) {
    GLint ok = 0;
    gl::GetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (ok) return true;
    GLint len = 0;
    gl::GetShaderiv(s, GL_INFO_LOG_LENGTH, &len);
    std::string log(size_t(len > 1 ? len : 1), '\0');
    gl::GetShaderInfoLog(s, len, nullptr, log.data());
    error = std::string("Error compilando ") + what + ":\n" + log;
    return false;
}
}  // namespace

GLuint Renderer::compileProgram(const char* vs, const char* fs, const char* cs, std::string& error) {
    GLuint prog = gl::CreateProgram();
    GLuint shaders[3] = {0, 0, 0};
    const char* srcs[3] = {vs, fs, cs};
    const GLenum types[3] = {GL_VERTEX_SHADER, GL_FRAGMENT_SHADER, GL_COMPUTE_SHADER};
    const char* names[3] = {"vertex shader", "fragment shader", "compute shader (ray tracer)"};
    for (int i = 0; i < 3; ++i) {
        if (!srcs[i]) continue;
        shaders[i] = gl::CreateShader(types[i]);
        gl::ShaderSource(shaders[i], 1, &srcs[i], nullptr);
        gl::CompileShader(shaders[i]);
        if (!checkShader(shaders[i], error, names[i])) return 0;
        gl::AttachShader(prog, shaders[i]);
    }
    gl::LinkProgram(prog);
    for (GLuint s : shaders)
        if (s) gl::DeleteShader(s);
    GLint ok = 0;
    gl::GetProgramiv(prog, GL_LINK_STATUS, &ok);
    if (!ok) {
        GLint len = 0;
        gl::GetProgramiv(prog, GL_INFO_LOG_LENGTH, &len);
        std::string log(size_t(len > 1 ? len : 1), '\0');
        gl::GetProgramInfoLog(prog, len, nullptr, log.data());
        error = "Error enlazando shaders:\n" + log;
        return 0;
    }
    return prog;
}

bool Renderer::init(std::string& error) {
    traceProgram_ = compileProgram(nullptr, nullptr, kRayTraceCS, error);
    if (!traceProgram_) return false;
    displayProgram_ = compileProgram(kDisplayVS, kDisplayFS, nullptr, error);
    if (!displayProgram_) return false;
    gl::GenBuffers(1, &objBuffer_);
    gl::GenBuffers(1, &nodeBuffer_);
    gl::GenVertexArrays(1, &vao_);
    return true;
}

void Renderer::shutdown() {
    if (accumTex_) gl::DeleteTextures(1, &accumTex_);
    if (objBuffer_) gl::DeleteBuffers(1, &objBuffer_);
    if (nodeBuffer_) gl::DeleteBuffers(1, &nodeBuffer_);
    if (vao_) gl::DeleteVertexArrays(1, &vao_);
    if (traceProgram_) gl::DeleteProgram(traceProgram_);
    if (displayProgram_) gl::DeleteProgram(displayProgram_);
}

void Renderer::resize(int w, int h) {
    fbW_ = w > 1 ? w : 1;
    fbH_ = h > 1 ? h : 1;
    appliedScale_ = -1;  // fuerza recrear la textura
}

void Renderer::createTexture() {
    renderScale = std::clamp(renderScale, 0.25f, 1.0f);
    texW_ = std::max(1, int(fbW_ * renderScale));
    texH_ = std::max(1, int(fbH_ * renderScale));
    if (accumTex_) gl::DeleteTextures(1, &accumTex_);
    gl::GenTextures(1, &accumTex_);
    gl::BindTexture(GL_TEXTURE_2D, accumTex_);
    gl::TexImage2D(GL_TEXTURE_2D, 0, GL_RGBA32F, texW_, texH_, 0, GL_RGBA, GL_FLOAT, nullptr);
    gl::TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    gl::TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    gl::TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    gl::TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    appliedScale_ = renderScale;
    frame_ = 0;
}

void Renderer::render(const std::vector<RigidBody>& bodies, const Camera& cam, bool sceneChanged, bool showCrosshair,
                      bool grabbing) {
    if (appliedScale_ != renderScale) createTexture();
    if (sceneChanged) frame_ = 0;

    // Sólo trazamos si la imagen aún no está terminada (ahorra GPU con la escena quieta).
    if (frame_ < maxAccumFrames) {
        // 1) Subir escena: objetos ordenados por la BVH + nodos
        bvh_.build(bodies, gpuObjects_);
        const auto& nodes = bvh_.nodes();
        gl::BindBuffer(GL_SHADER_STORAGE_BUFFER, objBuffer_);
        gl::BufferData(GL_SHADER_STORAGE_BUFFER, GLsizeiptr(std::max<size_t>(1, gpuObjects_.size()) * sizeof(GpuObject)),
                       gpuObjects_.empty() ? nullptr : gpuObjects_.data(), GL_DYNAMIC_DRAW);
        gl::BindBuffer(GL_SHADER_STORAGE_BUFFER, nodeBuffer_);
        gl::BufferData(GL_SHADER_STORAGE_BUFFER, GLsizeiptr(std::max<size_t>(1, nodes.size()) * sizeof(GpuNode)),
                       nodes.empty() ? nullptr : nodes.data(), GL_DYNAMIC_DRAW);
        gl::BindBufferBase(GL_SHADER_STORAGE_BUFFER, 1, objBuffer_);
        gl::BindBufferBase(GL_SHADER_STORAGE_BUFFER, 2, nodeBuffer_);

        // 2) Lanzar el compute shader
        gl::UseProgram(traceProgram_);
        auto loc = [&](const char* n) { return gl::GetUniformLocation(traceProgram_, n); };
        Vec3 f = cam.forward(), r = cam.right(), u = cam.up();
        Vec3 sun = normalize(Vec3(0.45f, 0.8f, 0.35f));
        gl::Uniform3f(loc("uCamPos"), cam.position.x, cam.position.y, cam.position.z);
        gl::Uniform3f(loc("uCamFwd"), f.x, f.y, f.z);
        gl::Uniform3f(loc("uCamRight"), r.x, r.y, r.z);
        gl::Uniform3f(loc("uCamUp"), u.x, u.y, u.z);
        gl::Uniform1f(loc("uTanHalfFov"), std::tan(cam.fovY * 0.5f * kPi / 180.0f));
        gl::Uniform1f(loc("uAspect"), float(texW_) / float(texH_));
        gl::Uniform1i(loc("uFrame"), frame_);
        gl::Uniform1i(loc("uNumNodes"), int(nodes.size()));
        gl::Uniform1i(loc("uMaxBounces"), maxBounces);
        gl::Uniform3f(loc("uSunDir"), sun.x, sun.y, sun.z);
        gl::BindImageTexture(0, accumTex_, 0, 0, 0, GL_READ_WRITE, GL_RGBA32F);
        gl::DispatchCompute(GLuint((texW_ + 7) / 8), GLuint((texH_ + 7) / 8), 1);
        gl::MemoryBarrier(GL_SHADER_IMAGE_ACCESS_BARRIER_BIT | GL_TEXTURE_FETCH_BARRIER_BIT);
        ++frame_;
    }

    // 3) Mostrar en pantalla
    gl::Viewport(0, 0, fbW_, fbH_);
    gl::UseProgram(displayProgram_);
    gl::ActiveTexture(GL_TEXTURE0);
    gl::BindTexture(GL_TEXTURE_2D, accumTex_);
    gl::Uniform1i(gl::GetUniformLocation(displayProgram_, "uTex"), 0);
    gl::Uniform2f(gl::GetUniformLocation(displayProgram_, "uScreen"), float(fbW_), float(fbH_));
    gl::Uniform1i(gl::GetUniformLocation(displayProgram_, "uCrosshair"), showCrosshair ? 1 : 0);
    gl::Uniform1i(gl::GetUniformLocation(displayProgram_, "uGrabbing"), grabbing ? 1 : 0);
    gl::BindVertexArray(vao_);
    gl::DrawArrays(GL_TRIANGLES, 0, 3);
}

bool Renderer::saveScreenshotBMP(const std::string& path) {
    int w = fbW_, h = fbH_;
    int rowSize = (w * 3 + 3) & ~3;
    std::vector<unsigned char> rgb(size_t(w) * h * 3);
    gl::PixelStorei(GL_PACK_ALIGNMENT, 1);
    gl::ReadPixels(0, 0, w, h, GL_RGB, GL_UNSIGNED_BYTE, rgb.data());
    FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) return false;
    unsigned int dataSize = unsigned(rowSize * h), fileSize = 54 + dataSize;
    unsigned char header[54] = {'B', 'M'};
    auto put32 = [&](int off, unsigned v) {
        for (int i = 0; i < 4; ++i) header[off + i] = (unsigned char)(v >> (8 * i));
    };
    put32(2, fileSize);
    put32(10, 54);
    put32(14, 40);
    put32(18, unsigned(w));
    put32(22, unsigned(h));
    header[26] = 1;
    header[28] = 24;
    put32(34, dataSize);
    std::fwrite(header, 1, 54, f);
    std::vector<unsigned char> row(size_t(rowSize), 0);
    for (int y = 0; y < h; ++y) {  // BMP va de abajo hacia arriba, igual que OpenGL
        for (int x = 0; x < w; ++x) {
            const unsigned char* p = &rgb[(size_t(y) * w + x) * 3];
            row[x * 3 + 0] = p[2];
            row[x * 3 + 1] = p[1];
            row[x * 3 + 2] = p[0];
        }
        std::fwrite(row.data(), 1, row.size(), f);
    }
    std::fclose(f);
    return true;
}
