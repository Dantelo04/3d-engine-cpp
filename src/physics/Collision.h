// Detección de colisiones (narrowphase): genera puntos de contacto entre pares de formas.
#pragma once
#include "RigidBody.h"

constexpr int kMaxContacts = 4;

struct ContactPoint {
    Vec3 position;     // punto de contacto en mundo
    float depth = 0;   // penetración (>0 penetrando, <0 separados por un margen pequeño)
};

// Convención: la normal apunta DESDE el cuerpo A HACIA el cuerpo B.
struct Manifold {
    Vec3 normal;
    ContactPoint points[kMaxContacts];
    int count = 0;
};

// Margen especulativo: se generan contactos un poco antes de tocarse para más estabilidad.
constexpr float kContactMargin = 0.02f;

bool collideSphereSphere(const RigidBody& a, const RigidBody& b, Manifold& m);
bool collideSphereBox(const RigidBody& sphere, const RigidBody& box, Manifold& m);
bool collideBoxBox(const RigidBody& a, const RigidBody& b, Manifold& m);

// Contra el suelo infinito y = 0 (B = suelo, normal (0,-1,0)).
bool collideWithGround(const RigidBody& a, Manifold& m);

// Despacha según el tipo de forma. Requiere que si hay esfera y caja, la esfera sea A.
bool collide(const RigidBody& a, const RigidBody& b, Manifold& m);

// Raycast contra un cuerpo. Devuelve distancia t >= 0 si hay impacto.
bool raycastBody(const RigidBody& b, const Vec3& origin, const Vec3& dir, float& tOut);
