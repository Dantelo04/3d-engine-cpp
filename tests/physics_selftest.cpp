// Prueba automática del motor de físicas, sin ventana ni GPU.
// Simula cada escena y verifica que nada atraviese el suelo, que no haya NaN
// y que las pilas de cajas se mantengan de pie.
#include <cstdio>
#include <cmath>
#include "app/Scenes.h"

static bool finite(const Vec3& v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }

int main() {
    int failures = 0;
    for (int s = 0; s < kSceneCount; ++s) {
        World world;
        Vec3 cam;
        float yaw, pitch;
        loadScene(s, world, cam, yaw, pitch);
        std::vector<Vec3> start;
        for (auto& b : world.bodies) start.push_back(b.position);

        const float dt = 1.0f / 60.0f;
        float minY = 1e9f;
        bool nan = false;
        for (int frame = 0; frame < 60 * 12; ++frame) {
            world.step(dt);
            for (auto& b : world.bodies) {
                if (b.isStatic) continue;
                if (!finite(b.position)) nan = true;
                Vec3 lo, hi;
                b.aabb(lo, hi);  // para cajas: la esquina más baja
                minY = std::min(minY, lo.y);
            }
        }
        // Cuánto se movieron las cajas en promedio (para la escena de la torre)
        float drift = 0;
        int boxes = 0;
        for (size_t i = 0; i < world.bodies.size(); ++i)
            if (world.bodies[i].shape == Shape::Box && !world.bodies[i].isStatic) {
                drift += length(world.bodies[i].position - start[i]);
                ++boxes;
            }
        drift = boxes ? drift / boxes : 0;

        bool ok = !nan && minY > -0.25f;
        if (s == 0 && drift > 0.15f) ok = false;  // la torre/pirámide debe quedar en pie
        if (s == 1 && drift < 0.2f) ok = false;   // los dominós deben caer
        std::printf("Escena %d (%-22s): cuerpos=%3zu despiertos=%3d contactos=%4d minY=%6.3f desplazamiento medio=%.3f -> %s\n",
                    s, sceneName(s), world.bodies.size(), world.awakeCount(), world.contactCount(), minY, drift,
                    ok ? "OK" : "FALLO");
        if (!ok) ++failures;
    }
    // Prueba de "agarrar con el mouse": el objeto debe seguir al objetivo.
    {
        World world;
        Vec3 cam;
        float yaw, pitch;
        loadScene(0, world, cam, yaw, pitch);
        for (int i = 0; i < 60; ++i) world.step(1.0f / 60.0f);
        int box = int(world.bodies.size()) - 1;  // la esfera espejo, libre
        world.grab(box, world.bodies[box].position);
        Vec3 target = world.bodies[box].position + Vec3(0, 4, 2);
        world.setGrabTarget(target);
        for (int i = 0; i < 120; ++i) world.step(1.0f / 60.0f);
        float err = length(world.grabAnchorWorld() - target);
        world.release();
        bool ok = err < 0.3f && std::isfinite(err);
        std::printf("Agarrar objeto con el mouse: error al objetivo = %.3f m -> %s\n", err, ok ? "OK" : "FALLO");
        if (!ok) ++failures;
    }
    std::printf(failures ? "\nHay %d fallos\n" : "\nTodas las pruebas pasaron\n", failures);
    return failures ? 1 : 0;
}
