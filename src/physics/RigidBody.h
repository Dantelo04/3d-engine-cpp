// Cuerpo rígido: forma, masa, inercia, estado de movimiento y material (para el render).
#pragma once
#include "../math/Math.h"

enum class Shape { Sphere = 0, Box = 1 };

// Tipo de material para el ray tracer.
enum class Material { Diffuse = 0, Metal = 1, Glass = 2 };

struct RigidBody {
    Shape shape = Shape::Sphere;
    Vec3 halfExtents = {0.5f, 0.5f, 0.5f};  // cajas
    float radius = 0.5f;                     // esferas

    // Estado
    Vec3 position;
    Quat orientation;
    Vec3 linearVelocity;
    Vec3 angularVelocity;

    // Propiedades de masa (inversas: 0 = masa infinita / estático)
    float invMass = 1.0f;
    Vec3 invInertiaLocal = {1, 1, 1};
    Mat3 invInertiaWorld;
    Mat3 rotation;  // caché de orientation.toMat3()

    float restitution = 0.2f;  // rebote 0..1
    float friction = 0.6f;     // coeficiente de Coulomb

    bool isStatic = false;
    bool awake = true;
    float sleepTimer = 0.0f;

    // Render
    Vec3 color = {0.8f, 0.8f, 0.8f};
    Material material = Material::Diffuse;
    float roughness = 0.0f;  // sólo metal
    bool highlighted = false;

    bool isDynamic() const { return !isStatic && awake; }

    // Calcula masa e inercia a partir de la forma y la densidad.
    void setMassFromDensity(float density) {
        if (isStatic || density <= 0.0f) {
            invMass = 0.0f;
            invInertiaLocal = {0, 0, 0};
            isStatic = true;
            awake = false;
            updateDerived();
            return;
        }
        float mass;
        Vec3 inertia;
        if (shape == Shape::Sphere) {
            mass = density * (4.0f / 3.0f) * kPi * radius * radius * radius;
            float i = 0.4f * mass * radius * radius;
            inertia = {i, i, i};
        } else {
            Vec3 s = halfExtents * 2.0f;
            mass = density * s.x * s.y * s.z;
            inertia = Vec3(s.y * s.y + s.z * s.z, s.x * s.x + s.z * s.z, s.x * s.x + s.y * s.y) * (mass / 12.0f);
        }
        invMass = 1.0f / mass;
        invInertiaLocal = {1.0f / inertia.x, 1.0f / inertia.y, 1.0f / inertia.z};
        updateDerived();
    }

    // Recalcula matriz de rotación e inercia en espacio mundo.
    void updateDerived() {
        rotation = orientation.toMat3();
        invInertiaWorld = rotation * Mat3::diagonal(invInertiaLocal) * rotation.transposed();
    }

    // Caja envolvente alineada a los ejes (AABB).
    void aabb(Vec3& outMin, Vec3& outMax) const {
        Vec3 e;
        if (shape == Shape::Sphere) {
            e = {radius, radius, radius};
        } else {
            for (int i = 0; i < 3; ++i)
                e[i] = dot(vabs(rotation.r[i]), halfExtents);
        }
        outMin = position - e;
        outMax = position + e;
    }

    Vec3 velocityAt(const Vec3& worldPoint) const {
        return linearVelocity + cross(angularVelocity, worldPoint - position);
    }

    void applyImpulse(const Vec3& impulse, const Vec3& r) {
        linearVelocity += impulse * invMass;
        angularVelocity += invInertiaWorld * cross(r, impulse);
    }

    void wake() {
        if (isStatic) return;
        awake = true;
        sleepTimer = 0.0f;
    }
};
