#pragma once

#include "raylib.h"

// Simple spherical orbit camera shared by the 3D simulations.
class OrbitCamera {
public:
    OrbitCamera(Vector3 target, float distance, float yawDegrees, float pitchDegrees);

    void orbit(float deltaX, float deltaY);
    void zoom(float wheelDelta);
    void reset();

    Camera3D camera() const;

private:
    void updatePosition();

    Vector3 target_{};
    Vector3 position_{};
    float distance_ = 20.0f;
    float yaw_ = 0.0f;
    float pitch_ = 30.0f;

    Vector3 initialTarget_{};
    float initialDistance_ = 20.0f;
    float initialYaw_ = 0.0f;
    float initialPitch_ = 30.0f;
};
