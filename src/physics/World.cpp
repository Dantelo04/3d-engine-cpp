#include "World.h"
#include <cfloat>

namespace {
const Mat3 kZeroMat = Mat3::diagonal({0, 0, 0});
constexpr float kGroundFriction = 0.7f;
constexpr float kGroundRestitution = 0.3f;
constexpr float kMaxLinearSpeed = 80.0f;
constexpr float kMaxAngularSpeed = 60.0f;
}  // namespace

int World::addBody(const RigidBody& body) {
    bodies.push_back(body);
    bodies.back().updateDerived();
    return int(bodies.size()) - 1;
}

void World::clear() {
    bodies.clear();
    manifolds_.clear();
    cache_.clear();
    grabBody_ = -1;
}

int World::awakeCount() const {
    int n = 0;
    for (const auto& b : bodies) n += b.isDynamic() ? 1 : 0;
    return n;
}

void World::step(float dt) {
    float h = dt / float(settings.substeps);
    for (int i = 0; i < settings.substeps; ++i) substep(h);
    updateSleep(dt);
}

// Un sub-paso: el esquema es el de un solver de impulsos secuenciales con
// "relajación" final (elimina la velocidad extra que introduce la corrección de penetración).
void World::substep(float h) {
    // 1) Fuerzas externas (gravedad) y amortiguamiento
    for (auto& b : bodies) {
        if (!b.isDynamic()) continue;
        b.linearVelocity += settings.gravity * h;
        b.linearVelocity *= 1.0f / (1.0f + h * settings.linearDamping);
        b.angularVelocity *= 1.0f / (1.0f + h * settings.angularDamping);
    }

    // 2) Detección de colisiones y 3) preparación + warm starting
    findContacts();
    prepareContacts(h);

    // 4) Resolver restricciones de velocidad
    if (grabBody_ >= 0) bodies[grabBody_].wake();
    grabImpulse_ = {0, 0, 0};
    for (int it = 0; it < settings.velocityIterations; ++it) {
        if (grabBody_ >= 0) solveGrab(h);
        solveContacts(true);
    }

    // Resistencia a la rodadura: las esferas en contacto pierden giro poco a poco
    for (const auto& m : manifolds_) {
        RigidBody* pair[2] = {&bodies[m.a], m.b >= 0 ? &bodies[m.b] : nullptr};
        for (RigidBody* b : pair)
            if (b && b->isDynamic() && b->shape == Shape::Sphere) b->angularVelocity *= 1.0f / (1.0f + h * 1.5f);
    }

    // 5) Integrar posiciones y orientaciones
    for (auto& b : bodies) {
        if (!b.isDynamic()) continue;
        float ls = length(b.linearVelocity);
        if (ls > kMaxLinearSpeed) b.linearVelocity *= kMaxLinearSpeed / ls;
        float as = length(b.angularVelocity);
        if (as > kMaxAngularSpeed) b.angularVelocity *= kMaxAngularSpeed / as;

        b.position += b.linearVelocity * h;
        const Vec3& w = b.angularVelocity;
        Quat dq = Quat(0, w.x, w.y, w.z) * b.orientation;
        b.orientation.w += 0.5f * h * dq.w;
        b.orientation.x += 0.5f * h * dq.x;
        b.orientation.y += 0.5f * h * dq.y;
        b.orientation.z += 0.5f * h * dq.z;
        b.orientation.normalize();
        b.updateDerived();
    }

    // 6) Relajación: sin sesgo de posición, quita la energía añadida por la corrección
    for (int it = 0; it < 3; ++it) solveContacts(false);

    // 7) Guardar impulsos para el warm starting del siguiente sub-paso
    cache_.clear();
    int total = 0;
    for (const auto& m : manifolds_) {
        CachedManifold cm;
        cm.count = m.count;
        for (int i = 0; i < m.count; ++i) {
            cm.points[i].localA = m.points[i].localA;
            cm.points[i].normalImpulse = m.points[i].normalImpulse;
            cm.points[i].tangentImpulse[0] = m.points[i].tangentImpulse[0];
            cm.points[i].tangentImpulse[1] = m.points[i].tangentImpulse[1];
        }
        cache_[pairKey(m.a, m.b)] = cm;
        total += m.count;
    }
    lastContactCount_ = total;
}

// Broadphase "sweep and prune" en el eje X + narrowphase.
void World::findContacts() {
    manifolds_.clear();
    const int n = int(bodies.size());
    aabbMin_.resize(n);
    aabbMax_.resize(n);
    order_.resize(n);
    const Vec3 margin(kContactMargin, kContactMargin, kContactMargin);
    for (int i = 0; i < n; ++i) {
        bodies[i].aabb(aabbMin_[i], aabbMax_[i]);
        aabbMin_[i] -= margin;
        aabbMax_[i] += margin;
        order_[i] = i;
    }
    std::sort(order_.begin(), order_.end(), [&](int a, int b) { return aabbMin_[a].x < aabbMin_[b].x; });

    Manifold m;
    for (int oi = 0; oi < n; ++oi) {
        int i = order_[oi];
        for (int oj = oi + 1; oj < n; ++oj) {
            int j = order_[oj];
            if (aabbMin_[j].x > aabbMax_[i].x) break;
            if (aabbMin_[j].y > aabbMax_[i].y || aabbMax_[j].y < aabbMin_[i].y) continue;
            if (aabbMin_[j].z > aabbMax_[i].z || aabbMax_[j].z < aabbMin_[i].z) continue;
            RigidBody& bi = bodies[i];
            RigidBody& bj = bodies[j];
            if (!bi.isDynamic() && !bj.isDynamic()) continue;

            int a = i, b = j;
            if (bodies[a].shape == Shape::Box && bodies[b].shape == Shape::Sphere) std::swap(a, b);
            if (!collide(bodies[a], bodies[b], m)) continue;

            // Despertar cuerpos dormidos golpeados por algo que se mueve
            RigidBody& A = bodies[a];
            RigidBody& B = bodies[b];
            auto moving = [](const RigidBody& r) {
                return r.isDynamic() && (lengthSq(r.linearVelocity) > 0.09f || lengthSq(r.angularVelocity) > 0.25f);
            };
            if (!A.awake && !A.isStatic && moving(B)) A.wake();
            if (!B.awake && !B.isStatic && moving(A)) B.wake();
            addManifold(a, b, m);
        }
    }

    if (settings.groundEnabled) {
        for (int i = 0; i < n; ++i) {
            if (!bodies[i].isDynamic() || aabbMin_[i].y > 0.0f) continue;
            if (collideWithGround(bodies[i], m)) addManifold(i, -1, m);
        }
    }
}

void World::addManifold(int a, int b, const Manifold& m) {
    const RigidBody& A = bodies[a];
    ContactManifold cm;
    cm.a = a;
    cm.b = b;
    cm.normal = m.normal;
    tangentBasis(m.normal, cm.tangent[0], cm.tangent[1]);
    if (b >= 0) {
        cm.friction = std::sqrt(A.friction * bodies[b].friction);
        cm.restitution = std::max(A.restitution, bodies[b].restitution);
    } else {
        cm.friction = std::sqrt(A.friction * kGroundFriction);
        cm.restitution = std::max(A.restitution, kGroundRestitution);
    }
    cm.count = m.count;

    auto it = cache_.find(pairKey(a, b));
    for (int i = 0; i < m.count; ++i) {
        ContactConstraint& c = cm.points[i];
        c.rA = m.points[i].position - A.position;
        c.rB = b >= 0 ? m.points[i].position - bodies[b].position : m.points[i].position;
        c.localA = A.rotation.mulT(c.rA);
        c.depth = m.points[i].depth;
        // Warm starting: reutilizar el impulso del mismo punto en el paso anterior
        if (it != cache_.end()) {
            float bestD = 0.04f * 0.04f;
            for (int k = 0; k < it->second.count; ++k) {
                float d = lengthSq(it->second.points[k].localA - c.localA);
                if (d < bestD) {
                    bestD = d;
                    c.normalImpulse = it->second.points[k].normalImpulse;
                    c.tangentImpulse[0] = it->second.points[k].tangentImpulse[0];
                    c.tangentImpulse[1] = it->second.points[k].tangentImpulse[1];
                }
            }
        }
    }
    manifolds_.push_back(cm);
}

void World::prepareContacts(float h) {
    for (auto& m : manifolds_) {
        RigidBody& A = bodies[m.a];
        RigidBody* B = m.b >= 0 ? &bodies[m.b] : nullptr;
        bool dynA = A.isDynamic(), dynB = B && B->isDynamic();
        float mA = dynA ? A.invMass : 0.0f, mB = dynB ? B->invMass : 0.0f;
        const Mat3& IA = dynA ? A.invInertiaWorld : kZeroMat;
        const Mat3& IB = dynB ? B->invInertiaWorld : kZeroMat;

        for (int i = 0; i < m.count; ++i) {
            ContactConstraint& c = m.points[i];
            auto effMass = [&](const Vec3& dir) {
                Vec3 ra = cross(c.rA, dir), rb = cross(c.rB, dir);
                float k = mA + mB + dot(ra, IA * ra) + dot(rb, IB * rb);
                return k > 0 ? 1.0f / k : 0.0f;
            };
            c.normalMass = effMass(m.normal);
            c.tangentMass[0] = effMass(m.tangent[0]);
            c.tangentMass[1] = effMass(m.tangent[1]);

            Vec3 vA = A.velocityAt(A.position + c.rA);
            Vec3 vB = B ? B->velocityAt(B->position + c.rB) : Vec3();
            float vn = dot(vB - vA, m.normal);

            if (c.depth > 0) {
                c.targetVelocity = std::min(settings.baumgarte * std::max(c.depth - settings.linearSlop, 0.0f) / h,
                                            settings.maxCorrectionSpeed);
            } else {
                c.targetVelocity = c.depth / h;  // contacto especulativo: puede acercarse hasta tocar
            }
            float bounce = vn < -1.0f ? -m.restitution * vn : 0.0f;
            c.targetVelocity = std::max(c.targetVelocity, bounce);
            c.relaxVelocity = c.depth > 0 ? bounce : c.targetVelocity;

            // Aplicar el impulso del paso anterior
            Vec3 P = m.normal * c.normalImpulse + m.tangent[0] * c.tangentImpulse[0] + m.tangent[1] * c.tangentImpulse[1];
            if (dynA) A.applyImpulse(-P, c.rA);
            if (dynB) B->applyImpulse(P, c.rB);
        }
    }
}

void World::solveContacts(bool useBias) {
    for (auto& m : manifolds_) {
        RigidBody& A = bodies[m.a];
        RigidBody* B = m.b >= 0 ? &bodies[m.b] : nullptr;
        bool dynA = A.isDynamic(), dynB = B && B->isDynamic();

        auto relVel = [&](const ContactConstraint& c) {
            Vec3 vA = A.velocityAt(A.position + c.rA);
            Vec3 vB = B ? B->velocityAt(B->position + c.rB) : Vec3();
            return vB - vA;
        };
        auto apply = [&](const Vec3& P, const ContactConstraint& c) {
            if (dynA) A.applyImpulse(-P, c.rA);
            if (dynB) B->applyImpulse(P, c.rB);
        };

        for (int i = 0; i < m.count; ++i) {
            ContactConstraint& c = m.points[i];
            // Fricción (Coulomb): |impulso tangente| <= mu * impulso normal
            float maxF = m.friction * c.normalImpulse;
            for (int t = 0; t < 2; ++t) {
                float vt = dot(relVel(c), m.tangent[t]);
                float lambda = -vt * c.tangentMass[t];
                float old = c.tangentImpulse[t];
                c.tangentImpulse[t] = std::clamp(old + lambda, -maxF, maxF);
                apply(m.tangent[t] * (c.tangentImpulse[t] - old), c);
            }
            // Normal: no penetrar (impulso acumulado >= 0)
            float vn = dot(relVel(c), m.normal);
            float target = useBias ? c.targetVelocity : c.relaxVelocity;
            float lambda = (target - vn) * c.normalMass;
            float old = c.normalImpulse;
            c.normalImpulse = std::max(old + lambda, 0.0f);
            apply(m.normal * (c.normalImpulse - old), c);
        }
    }
}

// Restricción suave tipo "resorte crítico" que lleva el punto agarrado al objetivo.
void World::solveGrab(float h) {
    RigidBody& b = bodies[grabBody_];
    if (b.isStatic) return;
    float mass = 1.0f / b.invMass;
    const float hz = 6.0f, zeta = 0.9f;
    float omega = 2.0f * kPi * hz;
    float k = mass * omega * omega, c = 2.0f * mass * zeta * omega;
    float gamma = 1.0f / (h * (c + h * k));
    float beta = h * k * gamma;

    Vec3 anchor = b.position + b.rotation * grabLocal_;
    Vec3 r = anchor - b.position;
    Vec3 C = anchor - grabTarget_;
    Vec3 v = b.velocityAt(anchor);
    float maxImpulse = 400.0f * mass * h;
    for (int ax = 0; ax < 3; ++ax) {
        Vec3 e(0, 0, 0);
        e[ax] = 1.0f;
        Vec3 rn = cross(r, e);
        float K = b.invMass + dot(rn, b.invInertiaWorld * rn) + gamma;
        float lambda = -(v[ax] + beta * C[ax] + gamma * grabImpulse_[ax]) / K;
        float old = grabImpulse_[ax];
        grabImpulse_[ax] = std::clamp(old + lambda, -maxImpulse, maxImpulse);
        b.applyImpulse(e * (grabImpulse_[ax] - old), r);
        v = b.velocityAt(anchor);
    }
    b.angularVelocity *= 0.98f;  // evita que gire como trompo mientras lo sostienes
}

void World::updateSleep(float dt) {
    if (!settings.enableSleeping) return;
    for (int i = 0; i < int(bodies.size()); ++i) {
        RigidBody& b = bodies[i];
        if (!b.isDynamic()) continue;
        if (i == grabBody_ || lengthSq(b.linearVelocity) > 0.01f || lengthSq(b.angularVelocity) > 0.03f) {
            b.sleepTimer = 0;
            continue;
        }
        b.sleepTimer += dt;
        if (b.sleepTimer > 0.6f) {
            b.awake = false;
            b.linearVelocity = {0, 0, 0};
            b.angularVelocity = {0, 0, 0};
        }
    }
}

int World::raycast(const Vec3& origin, const Vec3& dir, float& tOut) const {
    int best = -1;
    float bestT = FLT_MAX;
    for (int i = 0; i < int(bodies.size()); ++i) {
        float t;
        if (raycastBody(bodies[i], origin, dir, t) && t < bestT) {
            bestT = t;
            best = i;
        }
    }
    tOut = bestT;
    return best;
}

void World::grab(int body, const Vec3& worldPoint) {
    if (body < 0 || bodies[body].isStatic) return;
    grabBody_ = body;
    RigidBody& b = bodies[body];
    b.wake();
    grabLocal_ = b.rotation.mulT(worldPoint - b.position);
    grabTarget_ = worldPoint;
}

void World::release() { grabBody_ = -1; }

Vec3 World::grabAnchorWorld() const {
    if (grabBody_ < 0) return {};
    const RigidBody& b = bodies[grabBody_];
    return b.position + b.rotation * grabLocal_;
}
