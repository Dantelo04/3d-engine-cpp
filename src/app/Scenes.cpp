#include "Scenes.h"
#include <cstdint>

namespace {

// Paleta de colores agradable
const Vec3 kPalette[] = {
    {0.90f, 0.30f, 0.25f}, {0.95f, 0.65f, 0.20f}, {0.95f, 0.85f, 0.30f}, {0.35f, 0.75f, 0.40f},
    {0.25f, 0.60f, 0.90f}, {0.55f, 0.40f, 0.85f}, {0.90f, 0.45f, 0.70f}, {0.85f, 0.85f, 0.85f},
};
constexpr int kPaletteSize = sizeof(kPalette) / sizeof(kPalette[0]);

// Generador pseudoaleatorio simple y determinista
struct Rng {
    uint32_t s = 12345;
    float next() {
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        return float(s & 0xFFFFFF) / float(0x1000000);
    }
    float range(float a, float b) { return a + (b - a) * next(); }
};

RigidBody makeStatic(const Vec3& pos, const Vec3& halfExtents, const Vec3& color, const Quat& rot = Quat()) {
    RigidBody b = makeBox(pos, halfExtents, color, 0.0f, rot);
    b.isStatic = true;
    b.setMassFromDensity(0.0f);
    return b;
}

void sceneTower(World& w, Vec3& cam, float& yaw, float& pitch) {
    // Pirámide de cajas
    const float s = 0.5f;
    int base = 7;
    for (int row = 0; row < base; ++row) {
        int n = base - row;
        for (int i = 0; i < n; ++i) {
            float x = (i - (n - 1) * 0.5f) * (2 * s + 0.02f) - 3.0f;
            float y = s + row * 2 * s;
            w.addBody(makeBox({x, y, 0}, {s, s, s}, kPalette[(row + i) % kPaletteSize]));
        }
    }
    // Torre alta de cajas alternadas
    for (int i = 0; i < 10; ++i) {
        Quat r = Quat::fromAxisAngle({0, 1, 0}, (i % 2) * 0.785f);
        w.addBody(makeBox({4.0f, 0.4f + i * 0.8f, 0}, {0.4f, 0.4f, 0.4f}, kPalette[(i + 3) % kPaletteSize], 1.0f, r));
    }
    // Una esfera espejo para ver reflejos
    RigidBody mirror = makeSphere({1.0f, 1.0f, 3.0f}, 1.0f, {0.95f, 0.95f, 0.95f});
    mirror.material = Material::Metal;
    w.addBody(mirror);
    cam = {0, 4, 14};
    yaw = -90.0f;
    pitch = -10.0f;
}

void sceneDominoes(World& w, Vec3& cam, float& yaw, float& pitch) {
    // Fila de dominós en espiral
    const Vec3 half(0.08f, 0.5f, 0.25f);
    int count = 70;
    for (int i = 0; i < count; ++i) {
        float t = float(i) / count;
        float angle = t * 2.2f * kPi;
        float radius = 7.0f - t * 4.5f;
        Vec3 pos(std::cos(angle) * radius, half.y, std::sin(angle) * radius);
        // Orientar el dominó perpendicular al recorrido
        Quat rot = Quat::fromAxisAngle({0, 1, 0}, kPi * 0.5f - angle);
        RigidBody d = makeBox(pos, half, kPalette[i % kPaletteSize], 1.0f, rot);
        d.friction = 0.5f;
        w.addBody(d);
    }
    // Rampa estática + bola que la baja para iniciar la reacción
    Quat ramp = Quat::fromAxisAngle({1, 0, 0}, 0.45f);
    w.addBody(makeStatic({7.0f, 1.2f, -3.2f}, {0.6f, 0.1f, 2.8f}, {0.6f, 0.6f, 0.65f}, ramp));
    RigidBody ball = makeSphere({7.0f, 2.8f, -5.3f}, 0.35f, {0.95f, 0.95f, 0.95f}, 4.0f);
    ball.material = Material::Metal;
    w.addBody(ball);
    cam = {0, 9, 14};
    yaw = -90.0f;
    pitch = -32.0f;
}

void sceneRain(World& w, Vec3& cam, float& yaw, float& pitch) {
    // Contenedor de paredes estáticas
    const Vec3 wallColor(0.55f, 0.6f, 0.7f);
    w.addBody(makeStatic({0, 2.0f, -5}, {5.2f, 2.0f, 0.2f}, wallColor));
    w.addBody(makeStatic({0, 2.0f, 5}, {5.2f, 2.0f, 0.2f}, wallColor));
    w.addBody(makeStatic({-5, 2.0f, 0}, {0.2f, 2.0f, 5.0f}, wallColor));
    w.addBody(makeStatic({5, 2.0f, 0}, {0.2f, 2.0f, 5.0f}, wallColor));
    // Lluvia de esferas de distintos materiales
    Rng rng;
    for (int i = 0; i < 160; ++i) {
        int gx = i % 8, gz = (i / 8) % 5, gy = i / 40;
        Vec3 pos(-3.5f + gx * 1.0f + rng.range(-0.04f, 0.04f), 4.0f + gy * 1.6f + rng.range(0, 0.5f),
                 -2.4f + gz * 1.2f + rng.range(-0.04f, 0.04f));
        float r = rng.range(0.25f, 0.45f);
        RigidBody s = makeSphere(pos, r, kPalette[i % kPaletteSize]);
        s.restitution = 0.35f;
        float m = rng.next();
        if (m < 0.15f) {
            s.material = Material::Metal;
            s.roughness = rng.range(0.0f, 0.3f);
        } else if (m < 0.25f) {
            s.material = Material::Glass;
            s.color = {0.95f, 0.98f, 1.0f};
        }
        w.addBody(s);
    }
    cam = {0, 9, 13};
    yaw = -90.0f;
    pitch = -35.0f;
}

void sceneGallery(World& w, Vec3& cam, float& yaw, float& pitch) {
    // Esferas grandes: vidrio, espejo, metal rugoso, difusa
    RigidBody glass = makeSphere({-3.0f, 1.2f, 0}, 1.2f, {1, 1, 1});
    glass.material = Material::Glass;
    w.addBody(glass);
    RigidBody mirror = makeSphere({0.0f, 1.2f, -1.5f}, 1.2f, {0.95f, 0.95f, 0.95f});
    mirror.material = Material::Metal;
    w.addBody(mirror);
    RigidBody gold = makeSphere({3.0f, 1.2f, 0}, 1.2f, {1.0f, 0.78f, 0.35f});
    gold.material = Material::Metal;
    gold.roughness = 0.25f;
    w.addBody(gold);
    // Cajas apiladas detrás
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4 - i; ++j)
            w.addBody(makeBox({-1.5f + j * 1.02f + i * 0.51f, 0.5f + i * 1.0f, -5.0f}, {0.5f, 0.5f, 0.5f},
                              kPalette[(i * 3 + j) % kPaletteSize]));
    // Cajas de metal y vidrio
    RigidBody mbox = makeBox({5.5f, 0.6f, -3.0f}, {0.6f, 0.6f, 0.6f}, {0.8f, 0.85f, 0.9f}, 1.0f,
                             Quat::fromAxisAngle({0, 1, 0}, 0.5f));
    mbox.material = Material::Metal;
    mbox.roughness = 0.1f;
    w.addBody(mbox);
    RigidBody gbox = makeBox({-5.5f, 0.6f, -2.5f}, {0.6f, 0.6f, 0.6f}, {0.9f, 1.0f, 0.95f}, 1.0f,
                             Quat::fromAxisAngle({0, 1, 0}, -0.4f));
    gbox.material = Material::Glass;
    w.addBody(gbox);
    cam = {0, 3.0f, 9.0f};
    yaw = -90.0f;
    pitch = -12.0f;
}

}  // namespace

RigidBody makeSphere(const Vec3& pos, float radius, const Vec3& color, float density) {
    RigidBody b;
    b.shape = Shape::Sphere;
    b.radius = radius;
    b.position = pos;
    b.color = color;
    b.restitution = 0.3f;
    b.friction = 0.5f;
    b.setMassFromDensity(density);
    return b;
}

RigidBody makeBox(const Vec3& pos, const Vec3& halfExtents, const Vec3& color, float density, const Quat& rot) {
    RigidBody b;
    b.shape = Shape::Box;
    b.halfExtents = halfExtents;
    b.position = pos;
    b.orientation = rot;
    b.color = color;
    b.restitution = 0.1f;
    b.friction = 0.6f;
    if (density > 0) b.setMassFromDensity(density);
    else b.updateDerived();
    return b;
}

const char* sceneName(int index) {
    static const char* names[kSceneCount] = {"Torre y piramide", "Dominos", "Lluvia de pelotas", "Galeria de materiales"};
    return names[index % kSceneCount];
}

void loadScene(int index, World& world, Vec3& camPos, float& camYaw, float& camPitch) {
    world.clear();
    switch (index % kSceneCount) {
        case 0: sceneTower(world, camPos, camYaw, camPitch); break;
        case 1: sceneDominoes(world, camPos, camYaw, camPitch); break;
        case 2: sceneRain(world, camPos, camYaw, camPitch); break;
        default: sceneGallery(world, camPos, camYaw, camPitch); break;
    }
}
