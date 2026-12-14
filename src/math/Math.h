// Matemática básica 3D: vectores, cuaterniones y matrices 3x3.
// Sin dependencias externas para que el proyecto compile en cualquier lado.
#pragma once
#include <cmath>
#include <algorithm>

constexpr float kPi = 3.14159265358979f;

struct Vec3 {
    float x = 0, y = 0, z = 0;
    Vec3() = default;
    constexpr Vec3(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}

    Vec3 operator+(const Vec3& b) const { return {x + b.x, y + b.y, z + b.z}; }
    Vec3 operator-(const Vec3& b) const { return {x - b.x, y - b.y, z - b.z}; }
    Vec3 operator-() const { return {-x, -y, -z}; }
    Vec3 operator*(float s) const { return {x * s, y * s, z * s}; }
    Vec3 operator/(float s) const { return {x / s, y / s, z / s}; }
    Vec3& operator+=(const Vec3& b) { x += b.x; y += b.y; z += b.z; return *this; }
    Vec3& operator-=(const Vec3& b) { x -= b.x; y -= b.y; z -= b.z; return *this; }
    Vec3& operator*=(float s) { x *= s; y *= s; z *= s; return *this; }
    float operator[](int i) const { return i == 0 ? x : (i == 1 ? y : z); }
    float& operator[](int i) { return i == 0 ? x : (i == 1 ? y : z); }
};

inline Vec3 operator*(float s, const Vec3& v) { return v * s; }
inline float dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline Vec3 mul(const Vec3& a, const Vec3& b) { return {a.x * b.x, a.y * b.y, a.z * b.z}; }
inline float lengthSq(const Vec3& v) { return dot(v, v); }
inline float length(const Vec3& v) { return std::sqrt(dot(v, v)); }
inline Vec3 normalize(const Vec3& v) {
    float l = length(v);
    return l > 1e-12f ? v / l : Vec3(0, 1, 0);
}
inline Vec3 vmin(const Vec3& a, const Vec3& b) { return {std::min(a.x, b.x), std::min(a.y, b.y), std::min(a.z, b.z)}; }
inline Vec3 vmax(const Vec3& a, const Vec3& b) { return {std::max(a.x, b.x), std::max(a.y, b.y), std::max(a.z, b.z)}; }
inline Vec3 vabs(const Vec3& a) { return {std::fabs(a.x), std::fabs(a.y), std::fabs(a.z)}; }

// Construye dos vectores tangentes perpendiculares a n (n normalizado).
inline void tangentBasis(const Vec3& n, Vec3& t1, Vec3& t2) {
    if (std::fabs(n.x) >= 0.57735f) t1 = normalize(Vec3(n.y, -n.x, 0.0f));
    else                            t1 = normalize(Vec3(0.0f, n.z, -n.y));
    t2 = cross(n, t1);
}

// Matriz 3x3 guardada por filas: m[fila] es un Vec3.
struct Mat3 {
    Vec3 r[3] = {Vec3(1, 0, 0), Vec3(0, 1, 0), Vec3(0, 0, 1)};

    static Mat3 diagonal(const Vec3& d) {
        Mat3 m;
        m.r[0] = {d.x, 0, 0};
        m.r[1] = {0, d.y, 0};
        m.r[2] = {0, 0, d.z};
        return m;
    }
    Vec3 col(int i) const { return {r[0][i], r[1][i], r[2][i]}; }
    Vec3 operator*(const Vec3& v) const { return {dot(r[0], v), dot(r[1], v), dot(r[2], v)}; }
    Mat3 operator*(const Mat3& b) const {
        Mat3 m;
        for (int i = 0; i < 3; ++i)
            m.r[i] = {dot(r[i], b.col(0)), dot(r[i], b.col(1)), dot(r[i], b.col(2))};
        return m;
    }
    Mat3 transposed() const {
        Mat3 m;
        m.r[0] = col(0);
        m.r[1] = col(1);
        m.r[2] = col(2);
        return m;
    }
    // Multiplica por la transpuesta (útil para pasar de mundo a local con una rotación).
    Vec3 mulT(const Vec3& v) const { return r[0] * v.x + r[1] * v.y + r[2] * v.z; }
};

struct Quat {
    float w = 1, x = 0, y = 0, z = 0;
    Quat() = default;
    constexpr Quat(float w_, float x_, float y_, float z_) : w(w_), x(x_), y(y_), z(z_) {}

    static Quat fromAxisAngle(const Vec3& axis, float angle) {
        Vec3 a = ::normalize(axis);
        float s = std::sin(angle * 0.5f);
        return {std::cos(angle * 0.5f), a.x * s, a.y * s, a.z * s};
    }
    Quat operator*(const Quat& q) const {
        return {w * q.w - x * q.x - y * q.y - z * q.z,
                w * q.x + x * q.w + y * q.z - z * q.y,
                w * q.y - x * q.z + y * q.w + z * q.x,
                w * q.z + x * q.y - y * q.x + z * q.w};
    }
    void normalize() {
        float l = std::sqrt(w * w + x * x + y * y + z * z);
        if (l < 1e-12f) { w = 1; x = y = z = 0; return; }
        w /= l; x /= l; y /= l; z /= l;
    }
    // Matriz de rotación: sus columnas son los ejes locales en coordenadas de mundo.
    Mat3 toMat3() const {
        Mat3 m;
        m.r[0] = {1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)};
        m.r[1] = {2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)};
        m.r[2] = {2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)};
        return m;
    }
    Vec3 rotate(const Vec3& v) const { return toMat3() * v; }
};
