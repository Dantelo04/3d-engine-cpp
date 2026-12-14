// Escenas de demostración.
#pragma once
#include "../physics/World.h"

constexpr int kSceneCount = 4;

const char* sceneName(int index);
// Carga la escena en el mundo y sugiere una posición/orientación de cámara.
void loadScene(int index, World& world, Vec3& camPos, float& camYaw, float& camPitch);

// Helpers para crear cuerpos.
RigidBody makeSphere(const Vec3& pos, float radius, const Vec3& color, float density = 1.0f);
RigidBody makeBox(const Vec3& pos, const Vec3& halfExtents, const Vec3& color, float density = 1.0f,
                  const Quat& rot = Quat());
