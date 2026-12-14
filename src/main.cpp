// Motor de físicas 3D + ray tracing en tiempo real (OpenGL 4.3 compute shaders).
// Punto de entrada: ventana, controles y bucle principal.

#ifdef _WIN32
#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
// En portátiles con gráfica integrada + NVIDIA, esto pide usar la NVIDIA (tu GTX 1650).
extern "C" {
__declspec(dllexport) DWORD NvOptimusEnablement = 0x00000001;
__declspec(dllexport) int AmdPowerXpressRequestHighPerformance = 1;
}
#endif

#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <string>

#include "app/Camera.h"
#include "app/Scenes.h"
#include "physics/World.h"
#include "render/GL.h"
#include "render/Renderer.h"

namespace {

void showError(const std::string& msg) {
    std::fprintf(stderr, "\n[ERROR] %s\n", msg.c_str());
#ifdef _WIN32
    MessageBoxA(nullptr, msg.c_str(), "Motor de Fisicas RT - Error", MB_OK | MB_ICONERROR);
#endif
}

const char* kHelp =
    "\n"
    "=================== MOTOR DE FISICAS 3D + RAY TRACING ===================\n"
    "  Mouse ............ mirar alrededor\n"
    "  W A S D .......... moverse     |  E / Espacio: subir   Q / Ctrl: bajar\n"
    "  Shift ............ moverse rapido\n"
    "  Clic izquierdo ... disparar (o LANZAR el objeto que tienes agarrado)\n"
    "  Clic derecho ..... mantener para AGARRAR un objeto, soltar para dejarlo\n"
    "  Rueda del mouse .. acercar / alejar el objeto agarrado\n"
    "  B ................ alternar proyectil: esfera / caja\n"
    "  1 2 3 4 .......... cambiar de escena      R ... reiniciar escena\n"
    "  P ................ pausar / reanudar fisica\n"
    "  + / - ............ calidad (resolucion del ray tracing)\n"
    "  G ................ cambiar numero de rebotes de luz (1-6)\n"
    "  V ................ activar / desactivar V-Sync\n"
    "  F12 .............. guardar captura de pantalla (.bmp)\n"
    "  Esc .............. liberar / capturar el mouse\n"
    "  H ................ mostrar esta ayuda\n"
    "  Consejo: deja la camara quieta y la imagen se refina sola (sombras suaves, antialiasing).\n"
    "==========================================================================\n";

struct App {
    GLFWwindow* window = nullptr;
    World world;
    Camera cam;
    Renderer renderer;
    int scene = 0;
    bool paused = false;
    bool captured = true;
    bool vsync = true;
    int projectileType = 0;  // 0 esfera, 1 caja
    int shotCounter = 0;
    std::deque<int> shots;
    float grabDistance = 5.0f;
    int hovered = -1;
    bool forceReset = true;
    double lastMouseX = 0, lastMouseY = 0;
    bool firstMouse = true;
    int screenshotCounter = 0;

    void loadCurrentScene() {
        world.release();
        loadScene(scene, world, cam.position, cam.yaw, cam.pitch);
        shots.clear();
        hovered = -1;
        forceReset = true;
        std::printf("Escena %d: %s (%zu cuerpos)\n", scene + 1, sceneName(scene), world.bodies.size());
    }

    void setCaptured(bool c) {
        captured = c;
        glfwSetInputMode(window, GLFW_CURSOR, c ? GLFW_CURSOR_DISABLED : GLFW_CURSOR_NORMAL);
        if (c && glfwRawMouseMotionSupported()) glfwSetInputMode(window, GLFW_RAW_MOUSE_MOTION, GLFW_TRUE);
        firstMouse = true;
    }

    void shoot() {
        static const Vec3 colors[] = {{0.95f, 0.35f, 0.3f}, {0.3f, 0.7f, 0.95f}, {0.4f, 0.85f, 0.45f},
                                      {0.95f, 0.8f, 0.3f},  {0.8f, 0.45f, 0.9f}};
        Vec3 f = cam.forward();
        Vec3 pos = cam.position + f * 0.8f;
        Vec3 color = colors[shotCounter % 5];
        RigidBody b = projectileType == 0
                          ? makeSphere(pos, 0.3f, color, 3.0f)
                          : makeBox(pos, {0.3f, 0.3f, 0.3f}, color, 3.0f,
                                    Quat::fromAxisAngle({0.3f, 1.0f, 0.2f}, float(shotCounter) * 0.7f));
        if (shotCounter % 4 == 3) b.material = Material::Metal;
        b.linearVelocity = f * 25.0f;
        ++shotCounter;

        int index;
        if (shots.size() >= 120) {  // reciclar el proyectil más viejo
            index = shots.front();
            shots.pop_front();
            if (world.grabbedBody() == index) world.release();
            world.bodies[index] = b;
            world.bodies[index].updateDerived();
        } else {
            index = world.addBody(b);
        }
        shots.push_back(index);
    }

    void startGrab() {
        float t;
        int hit = world.raycast(cam.position, cam.forward(), t);
        if (hit >= 0 && !world.bodies[hit].isStatic) {
            grabDistance = t;
            world.grab(hit, cam.position + cam.forward() * t);
        }
    }

    void throwGrabbed() {
        int g = world.grabbedBody();
        world.release();
        if (g >= 0) {
            world.bodies[g].wake();
            world.bodies[g].linearVelocity = cam.forward() * 18.0f;
        }
    }

    void onKey(int key, int action, int mods) {
        (void)mods;
        if (action != GLFW_PRESS) return;
        switch (key) {
            case GLFW_KEY_ESCAPE: setCaptured(!captured); break;
            case GLFW_KEY_1: case GLFW_KEY_2: case GLFW_KEY_3: case GLFW_KEY_4:
                scene = key - GLFW_KEY_1;
                loadCurrentScene();
                break;
            case GLFW_KEY_R: loadCurrentScene(); break;
            case GLFW_KEY_P:
                paused = !paused;
                std::printf(paused ? "Fisica en PAUSA\n" : "Fisica reanudada\n");
                break;
            case GLFW_KEY_B:
                projectileType ^= 1;
                std::printf("Proyectil: %s\n", projectileType ? "caja" : "esfera");
                break;
            case GLFW_KEY_EQUAL: case GLFW_KEY_KP_ADD:
                renderer.renderScale = std::min(1.0f, renderer.renderScale + 0.125f);
                std::printf("Calidad: %d%%\n", int(renderer.renderScale * 100));
                break;
            case GLFW_KEY_MINUS: case GLFW_KEY_KP_SUBTRACT:
                renderer.renderScale = std::max(0.25f, renderer.renderScale - 0.125f);
                std::printf("Calidad: %d%%\n", int(renderer.renderScale * 100));
                break;
            case GLFW_KEY_G:
                renderer.maxBounces = renderer.maxBounces % 6 + 1;
                forceReset = true;
                std::printf("Rebotes de luz: %d\n", renderer.maxBounces);
                break;
            case GLFW_KEY_V:
                vsync = !vsync;
                glfwSwapInterval(vsync ? 1 : 0);
                std::printf("V-Sync: %s\n", vsync ? "activado" : "desactivado");
                break;
            case GLFW_KEY_F12: {
                char name[64];
                std::snprintf(name, sizeof(name), "captura_%03d.bmp", screenshotCounter++);
                if (renderer.saveScreenshotBMP(name)) std::printf("Captura guardada: %s\n", name);
                break;
            }
            case GLFW_KEY_H: std::printf("%s", kHelp); break;
            default: break;
        }
    }

    void onMouseButton(int button, int action) {
        if (!captured) {
            if (action == GLFW_PRESS) setCaptured(true);
            return;
        }
        if (button == GLFW_MOUSE_BUTTON_LEFT && action == GLFW_PRESS) {
            if (world.grabbedBody() >= 0) throwGrabbed();
            else shoot();
        } else if (button == GLFW_MOUSE_BUTTON_RIGHT) {
            if (action == GLFW_PRESS) startGrab();
            else if (action == GLFW_RELEASE) world.release();
        }
    }

    void onCursor(double x, double y) {
        if (!captured) return;
        if (firstMouse) {
            lastMouseX = x;
            lastMouseY = y;
            firstMouse = false;
            return;
        }
        const float sensitivity = 0.1f;
        cam.rotate(float(x - lastMouseX) * sensitivity, float(lastMouseY - y) * sensitivity);
        lastMouseX = x;
        lastMouseY = y;
    }

    void onScroll(double dy) {
        grabDistance = std::clamp(grabDistance + float(dy) * 0.5f, 1.5f, 40.0f);
    }

    void moveCamera(float dt) {
        if (!captured) return;
        auto down = [&](int k) { return glfwGetKey(window, k) == GLFW_PRESS; };
        float speed = (down(GLFW_KEY_LEFT_SHIFT) || down(GLFW_KEY_RIGHT_SHIFT)) ? 18.0f : 6.0f;
        Vec3 f = cam.forward(), r = cam.right();
        Vec3 flat = normalize(Vec3(f.x, 0, f.z));
        Vec3 move;
        if (down(GLFW_KEY_W)) move += flat;
        if (down(GLFW_KEY_S)) move -= flat;
        if (down(GLFW_KEY_D)) move += r;
        if (down(GLFW_KEY_A)) move -= r;
        if (down(GLFW_KEY_E) || down(GLFW_KEY_SPACE)) move.y += 1;
        if (down(GLFW_KEY_Q) || down(GLFW_KEY_LEFT_CONTROL)) move.y -= 1;
        if (lengthSq(move) > 0) cam.position += normalize(move) * speed * dt;
        cam.position.y = std::max(cam.position.y, 0.2f);
    }

    // Marca el objeto bajo la mira (o el agarrado) para resaltarlo. Devuelve true si cambió.
    bool updateHighlight() {
        int target = world.grabbedBody();
        if (target < 0 && captured) {
            float t;
            target = world.raycast(cam.position, cam.forward(), t);
            if (target >= 0 && world.bodies[target].isStatic) target = -1;
        }
        if (target == hovered) return false;
        if (hovered >= 0 && hovered < int(world.bodies.size())) world.bodies[hovered].highlighted = false;
        if (target >= 0) world.bodies[target].highlighted = true;
        hovered = target;
        return true;
    }
};

struct Options {
    int scene = 0;
    int width = 1280, height = 720;
    float scale = 1.0f;
    std::string screenshot;  // modo automático: simula N frames, guarda imagen y sale
    int frames = 120;
    int accum = 0;
};

Options parseArgs(int argc, char** argv) {
    Options o;
    for (int i = 1; i < argc; ++i) {
        auto next = [&]() { return i + 1 < argc ? argv[++i] : ""; };
        if (!std::strcmp(argv[i], "--scene")) o.scene = std::atoi(next()) - 1;
        else if (!std::strcmp(argv[i], "--width")) o.width = std::atoi(next());
        else if (!std::strcmp(argv[i], "--height")) o.height = std::atoi(next());
        else if (!std::strcmp(argv[i], "--scale")) o.scale = float(std::atof(next()));
        else if (!std::strcmp(argv[i], "--screenshot")) o.screenshot = next();
        else if (!std::strcmp(argv[i], "--frames")) o.frames = std::atoi(next());
        else if (!std::strcmp(argv[i], "--accum")) o.accum = std::atoi(next());
    }
    o.scene = std::clamp(o.scene, 0, kSceneCount - 1);
    return o;
}

App* appFrom(GLFWwindow* w) { return static_cast<App*>(glfwGetWindowUserPointer(w)); }

}  // namespace

int main(int argc, char** argv) {
    Options opt = parseArgs(argc, argv);
    const bool autoMode = !opt.screenshot.empty();

    glfwSetErrorCallback([](int code, const char* desc) { std::fprintf(stderr, "GLFW error %d: %s\n", code, desc); });
    if (!glfwInit()) {
        showError("No se pudo inicializar GLFW (sistema de ventanas).");
        return 1;
    }
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 4);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);

    App app;
    app.window = glfwCreateWindow(opt.width, opt.height, "Motor de Fisicas RT", nullptr, nullptr);
    if (!app.window) {
        showError("No se pudo crear una ventana con OpenGL 4.3.\n\n"
                  "Solucion: actualiza el driver de NVIDIA desde nvidia.com/drivers o GeForce Experience.\n"
                  "Si es un portatil, ejecuta el programa con la grafica NVIDIA (clic derecho > "
                  "Ejecutar con procesador grafico > NVIDIA).");
        glfwTerminate();
        return 1;
    }
    glfwMakeContextCurrent(app.window);
    if (const char* missing = gl::load([](const char* n) { return reinterpret_cast<void*>(glfwGetProcAddress(n)); })) {
        showError(std::string("Falta la funcion OpenGL ") + missing + ". Actualiza el driver de la tarjeta de video.");
        return 1;
    }
    glfwSwapInterval(autoMode ? 0 : 1);

    std::string gpu = reinterpret_cast<const char*>(gl::GetString(GL_RENDERER));
    std::printf("GPU: %s\nOpenGL: %s\n", gpu.c_str(), reinterpret_cast<const char*>(gl::GetString(GL_VERSION)));
    if (gpu.find("Intel") != std::string::npos || gpu.find("Microsoft") != std::string::npos)
        std::printf("AVISO: no se esta usando la NVIDIA. En el Panel de control de NVIDIA > Administrar configuracion 3D,\n"
                    "       elige 'Procesador NVIDIA de alto rendimiento' para MotorFisicasRT.exe\n");

    std::string err;
    if (!app.renderer.init(err)) {
        showError(err);
        return 1;
    }
    app.renderer.renderScale = opt.scale;
    int fbw, fbh;
    glfwGetFramebufferSize(app.window, &fbw, &fbh);
    app.renderer.resize(fbw, fbh);

    glfwSetWindowUserPointer(app.window, &app);
    glfwSetKeyCallback(app.window, [](GLFWwindow* w, int k, int, int a, int m) { appFrom(w)->onKey(k, a, m); });
    glfwSetMouseButtonCallback(app.window, [](GLFWwindow* w, int b, int a, int) { appFrom(w)->onMouseButton(b, a); });
    glfwSetCursorPosCallback(app.window, [](GLFWwindow* w, double x, double y) { appFrom(w)->onCursor(x, y); });
    glfwSetScrollCallback(app.window, [](GLFWwindow* w, double, double dy) { appFrom(w)->onScroll(dy); });
    glfwSetFramebufferSizeCallback(app.window, [](GLFWwindow* w, int width, int height) {
        appFrom(w)->renderer.resize(width, height);
    });

    app.scene = opt.scene;
    app.loadCurrentScene();
    if (!autoMode) {
        app.setCaptured(true);
        std::printf("%s", kHelp);
    } else {
        app.captured = false;
    }

    const float fixedDt = 1.0f / 60.0f;
    float accumulator = 0;
    auto last = std::chrono::steady_clock::now();
    double titleTimer = 0;
    int framesSinceTitle = 0;
    Vec3 lastCamPos = app.cam.position;
    float lastYaw = app.cam.yaw, lastPitch = app.cam.pitch;
    int autoFrame = 0;

    while (!glfwWindowShouldClose(app.window)) {
        glfwPollEvents();
        auto now = std::chrono::steady_clock::now();
        float dt = std::chrono::duration<float>(now - last).count();
        last = now;
        dt = std::min(dt, 0.1f);

        app.moveCamera(dt);
        if (app.world.grabbedBody() >= 0)
            app.world.setGrabTarget(app.cam.position + app.cam.forward() * app.grabDistance);

        // Física con paso fijo (independiente de los FPS)
        bool physicsMoved = false;
        bool simulate = autoMode ? (autoFrame < opt.frames) : !app.paused;
        if (simulate) {
            accumulator += autoMode ? fixedDt : dt;
            int steps = 0;
            while (accumulator >= fixedDt && steps < 3) {
                bool anyAwake = app.world.awakeCount() > 0;
                app.world.step(fixedDt);
                physicsMoved |= anyAwake;
                accumulator -= fixedDt;
                ++steps;
            }
            if (steps == 3) accumulator = 0;  // la PC no da abasto: ralentizar en vez de congelar
        }

        bool highlightChanged = app.updateHighlight();
        bool camMoved = lengthSq(app.cam.position - lastCamPos) > 1e-10f || app.cam.yaw != lastYaw ||
                        app.cam.pitch != lastPitch;
        lastCamPos = app.cam.position;
        lastYaw = app.cam.yaw;
        lastPitch = app.cam.pitch;

        bool changed = physicsMoved || camMoved || highlightChanged || app.forceReset;
        app.forceReset = false;
        app.renderer.render(app.world.bodies, app.cam, changed, app.captured, app.world.grabbedBody() >= 0);

        if (autoMode) {
            ++autoFrame;
            if (autoFrame >= opt.frames + opt.accum) {
                gl::Finish();
                bool ok = app.renderer.saveScreenshotBMP(opt.screenshot);
                std::printf("%s %s (escena %d, %d frames, %d acumulados)\n", ok ? "Captura guardada:" : "Fallo al guardar",
                            opt.screenshot.c_str(), app.scene + 1, opt.frames, app.renderer.accumulatedFrames());
                break;
            }
        }
        glfwSwapBuffers(app.window);

        // Título de la ventana con estadísticas
        ++framesSinceTitle;
        titleTimer += dt;
        if (titleTimer > 0.5) {
            char title[256];
            int acc = app.renderer.accumulatedFrames();
            std::snprintf(title, sizeof(title),
                          "Motor de Fisicas RT | %s | %.0f FPS | %zu cuerpos (%d activos) | calidad %d%% | rebotes %d%s%s",
                          sceneName(app.scene), framesSinceTitle / titleTimer, app.world.bodies.size(),
                          app.world.awakeCount(), int(app.renderer.renderScale * 100), app.renderer.maxBounces,
                          app.paused ? " | PAUSA" : "",
                          acc >= app.renderer.maxAccumFrames ? " | imagen final" : (acc > 1 ? " | refinando..." : ""));
            glfwSetWindowTitle(app.window, title);
            titleTimer = 0;
            framesSinceTitle = 0;
        }
    }

    app.renderer.shutdown();
    glfwDestroyWindow(app.window);
    glfwTerminate();
    return 0;
}
