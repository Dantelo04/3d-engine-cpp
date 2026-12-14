// Mundo de físicas: guarda los cuerpos, detecta colisiones y resuelve contactos.
#pragma once
#include <cstdint>
#include <unordered_map>
#include <vector>
#include "Collision.h"
#include "RigidBody.h"

struct WorldSettings {
    Vec3 gravity = {0.0f, -9.81f, 0.0f};
    int substeps = 4;            // sub-pasos por paso fijo
    int velocityIterations = 10; // iteraciones del solver por sub-paso
    float baumgarte = 0.2f;      // corrección de penetración
    float linearSlop = 0.005f;   // penetración permitida (evita temblor)
    float maxCorrectionSpeed = 3.0f;
    float linearDamping = 0.01f;
    float angularDamping = 0.08f;
    bool enableSleeping = true;
    bool groundEnabled = true;
};

class World {
public:
    WorldSettings settings;
    std::vector<RigidBody> bodies;

    int addBody(const RigidBody& body);
    void clear();

    // Avanza la simulación dt segundos (se divide en sub-pasos).
    void step(float dt);

    // Devuelve el índice del cuerpo más cercano que toca el rayo, o -1.
    int raycast(const Vec3& origin, const Vec3& dir, float& tOut) const;

    // "Mano" del mouse: arrastra un punto del cuerpo hacia un objetivo.
    void grab(int body, const Vec3& worldPoint);
    void setGrabTarget(const Vec3& target) { grabTarget_ = target; }
    void release();
    int grabbedBody() const { return grabBody_; }
    Vec3 grabAnchorWorld() const;

    // Estadísticas
    int contactCount() const { return lastContactCount_; }
    int awakeCount() const;

private:
    struct ContactConstraint {
        Vec3 rA, rB;              // del centro de masa al punto de contacto
        Vec3 localA;              // punto en espacio local de A (para warm starting)
        float depth;
        float normalMass, tangentMass[2];
        float normalImpulse = 0, tangentImpulse[2] = {0, 0};
        float targetVelocity = 0; // velocidad normal mínima deseada (rebote + corrección)
        float relaxVelocity = 0;  // igual pero sin corrección de penetración
    };
    struct ContactManifold {
        int a, b;  // b = -1 => suelo
        Vec3 normal, tangent[2];
        float friction, restitution;
        ContactConstraint points[kMaxContacts];
        int count;
    };
    struct CachedPoint {
        Vec3 localA;
        float normalImpulse, tangentImpulse[2];
    };
    struct CachedManifold {
        CachedPoint points[kMaxContacts];
        int count;
    };

    void substep(float h);
    void findContacts();
    void addManifold(int a, int b, const Manifold& m);
    void prepareContacts(float h);
    void solveContacts(bool useBias);
    void solveGrab(float h);
    void updateSleep(float h);

    static uint64_t pairKey(int a, int b) { return (uint64_t(uint32_t(a)) << 32) | uint32_t(b); }

    std::vector<ContactManifold> manifolds_;
    std::unordered_map<uint64_t, CachedManifold> cache_;
    std::vector<int> order_;  // para el sweep-and-prune
    std::vector<Vec3> aabbMin_, aabbMax_;
    int lastContactCount_ = 0;

    int grabBody_ = -1;
    Vec3 grabLocal_, grabTarget_;
    Vec3 grabImpulse_;
};
