#include "Collision.h"
#include <cfloat>

// ---------------------------------------------------------------------------
// Esfera vs esfera
// ---------------------------------------------------------------------------
bool collideSphereSphere(const RigidBody& a, const RigidBody& b, Manifold& m) {
    Vec3 d = b.position - a.position;
    float distSq = lengthSq(d);
    float rSum = a.radius + b.radius;
    if (distSq > (rSum + kContactMargin) * (rSum + kContactMargin)) return false;
    float dist = std::sqrt(distSq);
    m.normal = dist > 1e-6f ? d / dist : Vec3(0, 1, 0);
    m.count = 1;
    m.points[0].depth = rSum - dist;
    // Punto medio entre las dos superficies
    m.points[0].position = a.position + m.normal * (a.radius - m.points[0].depth * 0.5f);
    return true;
}

// ---------------------------------------------------------------------------
// Esfera (A) vs caja (B)
// ---------------------------------------------------------------------------
bool collideSphereBox(const RigidBody& s, const RigidBody& box, Manifold& m) {
    // Centro de la esfera en el espacio local de la caja
    Vec3 local = box.rotation.mulT(s.position - box.position);
    const Vec3& e = box.halfExtents;
    Vec3 closest = vmax(vmin(local, e), -e);
    Vec3 diff = local - closest;
    float distSq = lengthSq(diff);

    Vec3 nLocal;  // de la caja hacia la esfera (local)
    float depth;
    if (distSq > 1e-10f) {
        // Centro fuera de la caja
        if (distSq > (s.radius + kContactMargin) * (s.radius + kContactMargin)) return false;
        float dist = std::sqrt(distSq);
        nLocal = diff / dist;
        depth = s.radius - dist;
    } else {
        // Centro dentro de la caja: salir por la cara más cercana
        int axis = 0;
        float minDist = FLT_MAX;
        for (int i = 0; i < 3; ++i) {
            float dd = e[i] - std::fabs(local[i]);
            if (dd < minDist) { minDist = dd; axis = i; }
        }
        nLocal = {0, 0, 0};
        nLocal[axis] = local[axis] >= 0 ? 1.0f : -1.0f;
        closest[axis] = e[axis] * nLocal[axis];
        depth = s.radius + minDist;
    }
    Vec3 nWorld = box.rotation * nLocal;  // caja -> esfera
    m.normal = -nWorld;                    // esfera (A) -> caja (B)
    m.count = 1;
    m.points[0].depth = depth;
    Vec3 surfacePoint = box.position + box.rotation * closest;
    m.points[0].position = surfacePoint + nWorld * (depth * 0.5f);
    return true;
}

// ---------------------------------------------------------------------------
// Caja vs caja: Teorema de Ejes Separadores (15 ejes) + recorte de caras
// ---------------------------------------------------------------------------
namespace {

struct Poly {
    Vec3 v[16];
    int n = 0;
};

// Sutherland–Hodgman: conserva la parte del polígono con dot(plane, x) <= offset.
void clipPolygon(const Poly& in, const Vec3& plane, float offset, Poly& out) {
    out.n = 0;
    if (in.n == 0) return;
    for (int i = 0; i < in.n; ++i) {
        const Vec3& a = in.v[i];
        const Vec3& b = in.v[(i + 1) % in.n];
        float da = dot(plane, a) - offset;
        float db = dot(plane, b) - offset;
        if (da <= 0) out.v[out.n++] = a;
        if ((da <= 0) != (db <= 0)) {
            float t = da / (da - db);
            out.v[out.n++] = a + (b - a) * t;
        }
        if (out.n >= 15) break;
    }
}

// Reduce el manifold a 4 puntos bien repartidos (más estable para el solver).
void reduceContacts(ContactPoint* pts, int count, Manifold& m) {
    if (count <= kMaxContacts) {
        for (int i = 0; i < count; ++i) m.points[i] = pts[i];
        m.count = count;
        return;
    }
    int chosen[4];
    // 1) el más profundo
    int best = 0;
    for (int i = 1; i < count; ++i)
        if (pts[i].depth > pts[best].depth) best = i;
    chosen[0] = best;
    // 2) el más lejano al primero
    float bestD = -1;
    for (int i = 0; i < count; ++i) {
        float d = lengthSq(pts[i].position - pts[chosen[0]].position);
        if (d > bestD) { bestD = d; best = i; }
    }
    chosen[1] = best;
    // 3) el que forma el triángulo de mayor área
    Vec3 p0 = pts[chosen[0]].position, p1 = pts[chosen[1]].position;
    Vec3 triN;
    float bestA = -1;
    for (int i = 0; i < count; ++i) {
        Vec3 c = cross(p1 - p0, pts[i].position - p0);
        float a = lengthSq(c);
        if (a > bestA) { bestA = a; best = i; triN = c; }
    }
    chosen[2] = best;
    // 4) el que más área agrega fuera del triángulo
    Vec3 p2 = pts[chosen[2]].position;
    bestA = -FLT_MAX;
    best = -1;
    for (int i = 0; i < count; ++i) {
        if (i == chosen[0] || i == chosen[1] || i == chosen[2]) continue;
        Vec3 q = pts[i].position;
        // Área (negativa = fuera) respecto a cada arista
        float a0 = -dot(cross(p1 - p0, q - p0), triN);
        float a1 = -dot(cross(p2 - p1, q - p1), triN);
        float a2 = -dot(cross(p0 - p2, q - p2), triN);
        float a = std::max(a0, std::max(a1, a2));
        if (a > bestA) { bestA = a; best = i; }
    }
    int n = 3;
    if (best >= 0) chosen[n++] = best;
    for (int i = 0; i < n; ++i) m.points[i] = pts[chosen[i]];
    m.count = n;
}

// Contacto cara-algo: "ref" aporta la cara de referencia (eje refAxis, normal nRef apuntando a "inc").
void faceContact(const RigidBody& ref, const RigidBody& inc, int refAxis, const Vec3& nRef, bool flip, Manifold& m) {
    // Cara incidente: la de "inc" más anti-paralela a nRef
    int incAxis = 0;
    float maxAbs = -1, sign = 1;
    for (int j = 0; j < 3; ++j) {
        float d = dot(inc.rotation.col(j), nRef);
        if (std::fabs(d) > maxAbs) {
            maxAbs = std::fabs(d);
            incAxis = j;
            sign = d > 0 ? -1.0f : 1.0f;
        }
    }
    Vec3 incN = inc.rotation.col(incAxis) * sign;
    Vec3 incCenter = inc.position + incN * inc.halfExtents[incAxis];
    int p = (incAxis + 1) % 3, q = (incAxis + 2) % 3;
    Vec3 P = inc.rotation.col(p) * inc.halfExtents[p];
    Vec3 Q = inc.rotation.col(q) * inc.halfExtents[q];

    Poly poly, tmp;
    poly.n = 4;
    poly.v[0] = incCenter + P + Q;
    poly.v[1] = incCenter - P + Q;
    poly.v[2] = incCenter - P - Q;
    poly.v[3] = incCenter + P - Q;

    // Recortar contra los 4 planos laterales de la cara de referencia
    int u = (refAxis + 1) % 3, v = (refAxis + 2) % 3;
    Vec3 U = ref.rotation.col(u), V = ref.rotation.col(v);
    float eu = ref.halfExtents[u], ev = ref.halfExtents[v];
    float cu = dot(U, ref.position), cv = dot(V, ref.position);
    clipPolygon(poly, U, cu + eu, tmp);
    clipPolygon(tmp, -U, -cu + eu, poly);
    clipPolygon(poly, V, cv + ev, tmp);
    clipPolygon(tmp, -V, -cv + ev, poly);

    Vec3 refCenter = ref.position + nRef * ref.halfExtents[refAxis];
    ContactPoint pts[16];
    int count = 0;
    for (int i = 0; i < poly.n; ++i) {
        float sep = dot(poly.v[i] - refCenter, nRef);
        if (sep <= kContactMargin) {
            pts[count].depth = -sep;
            pts[count].position = poly.v[i] - nRef * (sep * 0.5f);
            ++count;
        }
    }
    m.normal = flip ? -nRef : nRef;
    reduceContacts(pts, count, m);
}

}  // namespace

bool collideBoxBox(const RigidBody& a, const RigidBody& b, Manifold& m) {
    Vec3 A[3] = {a.rotation.col(0), a.rotation.col(1), a.rotation.col(2)};
    Vec3 B[3] = {b.rotation.col(0), b.rotation.col(1), b.rotation.col(2)};
    const Vec3& eA = a.halfExtents;
    const Vec3& eB = b.halfExtents;
    Vec3 d = b.position - a.position;

    float C[3][3], absC[3][3];
    bool parallel = false;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) {
            C[i][j] = dot(A[i], B[j]);
            absC[i][j] = std::fabs(C[i][j]) + 1e-6f;
            if (absC[i][j] > 0.9999f) parallel = true;
        }

    // Ejes de las caras de A
    float aMax = -FLT_MAX;
    int aAxis = 0;
    for (int i = 0; i < 3; ++i) {
        float s = std::fabs(dot(d, A[i])) - (eA[i] + eB.x * absC[i][0] + eB.y * absC[i][1] + eB.z * absC[i][2]);
        if (s > kContactMargin) return false;
        if (s > aMax) { aMax = s; aAxis = i; }
    }
    // Ejes de las caras de B
    float bMax = -FLT_MAX;
    int bAxis = 0;
    for (int j = 0; j < 3; ++j) {
        float s = std::fabs(dot(d, B[j])) - (eB[j] + eA.x * absC[0][j] + eA.y * absC[1][j] + eA.z * absC[2][j]);
        if (s > kContactMargin) return false;
        if (s > bMax) { bMax = s; bAxis = j; }
    }
    // Ejes arista-arista (productos cruz)
    float eMax = -FLT_MAX;
    int eI = -1, eJ = -1;
    Vec3 eAxis;
    if (!parallel) {
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) {
                Vec3 L = cross(A[i], B[j]);
                float len = length(L);
                if (len < 1e-4f) continue;
                L = L / len;
                float rA = eA.x * std::fabs(dot(A[0], L)) + eA.y * std::fabs(dot(A[1], L)) + eA.z * std::fabs(dot(A[2], L));
                float rB = eB.x * std::fabs(dot(B[0], L)) + eB.y * std::fabs(dot(B[1], L)) + eB.z * std::fabs(dot(B[2], L));
                float dl = dot(d, L);
                float s = std::fabs(dl) - (rA + rB);
                if (s > kContactMargin) return false;
                if (s > eMax) {
                    eMax = s;
                    eI = i;
                    eJ = j;
                    eAxis = dl < 0 ? -L : L;
                }
            }
    }

    // Preferimos ejes de cara (dan contactos más estables) salvo que la arista sea claramente mejor.
    const float relTol = 0.95f, absTol = 0.01f;
    if (eI >= 0 && eMax * relTol > std::max(aMax, bMax) + absTol) {
        // Contacto arista-arista: un solo punto
        Vec3 n = eAxis;  // de A hacia B
        Vec3 pA = a.position, pB = b.position;
        for (int k = 0; k < 3; ++k) {
            if (k != eI) pA += A[k] * (eA[k] * (dot(A[k], n) > 0 ? 1.0f : -1.0f));
            if (k != eJ) pB += B[k] * (eB[k] * (dot(B[k], n) > 0 ? -1.0f : 1.0f));
        }
        Vec3 dA = A[eI], dB = B[eJ];
        Vec3 r = pA - pB;
        float bb = dot(dA, dB), c = dot(dA, r), f = dot(dB, r);
        float denom = 1.0f - bb * bb;
        float sA = 0, sB = 0;
        if (denom > 1e-6f) {
            sA = (bb * f - c) / denom;
            sB = (f - bb * c) / denom;
        }
        sA = std::clamp(sA, -eA[eI], eA[eI]);
        sB = std::clamp(sB, -eB[eJ], eB[eJ]);
        Vec3 cA = pA + dA * sA, cB = pB + dB * sB;
        m.normal = n;
        m.count = 1;
        m.points[0].position = (cA + cB) * 0.5f;
        m.points[0].depth = -eMax;
        return true;
    }
    if (bMax * relTol > aMax + absTol) {
        Vec3 nB = B[bAxis] * (dot(d, B[bAxis]) > 0 ? -1.0f : 1.0f);  // de B hacia A
        faceContact(b, a, bAxis, nB, true, m);
    } else {
        Vec3 nA = A[aAxis] * (dot(d, A[aAxis]) > 0 ? 1.0f : -1.0f);  // de A hacia B
        faceContact(a, b, aAxis, nA, false, m);
    }
    return m.count > 0;
}

// ---------------------------------------------------------------------------
// Suelo (plano y = 0)
// ---------------------------------------------------------------------------
bool collideWithGround(const RigidBody& a, Manifold& m) {
    m.normal = {0, -1, 0};
    m.count = 0;
    if (a.shape == Shape::Sphere) {
        float sep = a.position.y - a.radius;
        if (sep > kContactMargin) return false;
        m.count = 1;
        m.points[0].depth = -sep;
        m.points[0].position = {a.position.x, sep * 0.5f, a.position.z};
        return true;
    }
    ContactPoint pts[8];
    int count = 0;
    for (int i = 0; i < 8; ++i) {
        Vec3 corner((i & 1) ? a.halfExtents.x : -a.halfExtents.x,
                    (i & 2) ? a.halfExtents.y : -a.halfExtents.y,
                    (i & 4) ? a.halfExtents.z : -a.halfExtents.z);
        Vec3 p = a.position + a.rotation * corner;
        if (p.y <= kContactMargin) {
            pts[count].depth = -p.y;
            pts[count].position = {p.x, p.y * 0.5f, p.z};
            ++count;
        }
    }
    reduceContacts(pts, count, m);
    return m.count > 0;
}

bool collide(const RigidBody& a, const RigidBody& b, Manifold& m) {
    m.count = 0;
    if (a.shape == Shape::Sphere && b.shape == Shape::Sphere) return collideSphereSphere(a, b, m);
    if (a.shape == Shape::Sphere && b.shape == Shape::Box) return collideSphereBox(a, b, m);
    if (a.shape == Shape::Box && b.shape == Shape::Box) return collideBoxBox(a, b, m);
    return false;  // (caja, esfera): el mundo siempre ordena la esfera primero
}

// ---------------------------------------------------------------------------
// Raycast
// ---------------------------------------------------------------------------
bool raycastBody(const RigidBody& b, const Vec3& o, const Vec3& dir, float& tOut) {
    if (b.shape == Shape::Sphere) {
        Vec3 oc = o - b.position;
        float bq = dot(oc, dir);
        float c = dot(oc, oc) - b.radius * b.radius;
        float disc = bq * bq - c;
        if (disc < 0) return false;
        float t = -bq - std::sqrt(disc);
        if (t < 0) return false;
        tOut = t;
        return true;
    }
    Vec3 lo = b.rotation.mulT(o - b.position);
    Vec3 ld = b.rotation.mulT(dir);
    float tmin = 0, tmax = FLT_MAX;
    for (int i = 0; i < 3; ++i) {
        if (std::fabs(ld[i]) < 1e-8f) {
            if (std::fabs(lo[i]) > b.halfExtents[i]) return false;
            continue;
        }
        float inv = 1.0f / ld[i];
        float t1 = (-b.halfExtents[i] - lo[i]) * inv;
        float t2 = (b.halfExtents[i] - lo[i]) * inv;
        if (t1 > t2) std::swap(t1, t2);
        tmin = std::max(tmin, t1);
        tmax = std::min(tmax, t2);
        if (tmin > tmax) return false;
    }
    tOut = tmin;
    return true;
}
