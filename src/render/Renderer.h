// Renderizador por ray tracing en GPU (compute shader OpenGL 4.3).
#pragma once
#include <string>
#include <vector>
#include "../app/Camera.h"
#include "Bvh.h"
#include "GL.h"

class Renderer {
public:
    int maxBounces = 4;        // rebotes de luz (reflejos/vidrio)
    float renderScale = 1.0f;  // 1 = resolución completa; menos = más rápido
    int maxAccumFrames = 512;  // al llegar aquí la imagen está "terminada" y se deja de trazar

    bool init(std::string& error);
    void shutdown();
    void resize(int framebufferW, int framebufferH);

    // sceneChanged = algo se movió (reinicia el refinado progresivo).
    void render(const std::vector<RigidBody>& bodies, const Camera& cam, bool sceneChanged, bool showCrosshair,
                bool grabbing);

    bool saveScreenshotBMP(const std::string& path);
    int accumulatedFrames() const { return frame_; }
    int traceWidth() const { return texW_; }
    int traceHeight() const { return texH_; }

private:
    GLuint compileProgram(const char* vs, const char* fs, const char* cs, std::string& error);
    void createTexture();

    GLuint traceProgram_ = 0, displayProgram_ = 0;
    GLuint objBuffer_ = 0, nodeBuffer_ = 0, vao_ = 0, accumTex_ = 0;
    int fbW_ = 1, fbH_ = 1, texW_ = 1, texH_ = 1;
    float appliedScale_ = -1;
    int frame_ = 0;

    Bvh bvh_;
    std::vector<GpuObject> gpuObjects_;
};
