// Cámara libre estilo "primera persona".
#pragma once
#include "../math/Math.h"

struct Camera {
    Vec3 position = {0, 3, 10};
    float yaw = -90.0f;   // grados; -90 mira hacia -Z
    float pitch = 0.0f;   // grados
    float fovY = 60.0f;   // grados

    Vec3 forward() const {
        float cy = std::cos(yaw * kPi / 180.0f), sy = std::sin(yaw * kPi / 180.0f);
        float cp = std::cos(pitch * kPi / 180.0f), sp = std::sin(pitch * kPi / 180.0f);
        return normalize(Vec3(cy * cp, sp, sy * cp));
    }
    Vec3 right() const { return normalize(cross(forward(), Vec3(0, 1, 0))); }
    Vec3 up() const { return cross(right(), forward()); }

    void rotate(float dYaw, float dPitch) {
        yaw += dYaw;
        pitch = std::clamp(pitch + dPitch, -89.0f, 89.0f);
    }
};
