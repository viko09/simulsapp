#include "app/three_d/OrbitCamera.h"

#include <algorithm>
#include <cmath>

namespace {
constexpr float kMinDistance = 4.0f;
constexpr float kMaxDistance = 60.0f;
constexpr float kMinPitch = 5.0f;
constexpr float kMaxPitch = 85.0f;
constexpr float kOrbitSensitivity = 0.3f;
} // namespace

OrbitCamera::OrbitCamera(Vector3 target, float distance, float yawDegrees, float pitchDegrees)
        : target_(target),
          distance_(distance),
          yaw_(yawDegrees),
          pitch_(pitchDegrees),
          initialTarget_(target),
          initialDistance_(distance),
          initialYaw_(yawDegrees),
          initialPitch_(pitchDegrees) {
    updatePosition();
}

void OrbitCamera::orbit(float deltaX, float deltaY) {
    yaw_ += deltaX * kOrbitSensitivity;
    pitch_ = std::clamp(pitch_ + deltaY * kOrbitSensitivity, kMinPitch, kMaxPitch);
    updatePosition();
}

void OrbitCamera::zoom(float wheelDelta) {
    distance_ = std::clamp(distance_ * (1.0f - wheelDelta * 0.1f),
                           kMinDistance, kMaxDistance);
    updatePosition();
}

void OrbitCamera::reset() {
    target_ = initialTarget_;
    distance_ = initialDistance_;
    yaw_ = initialYaw_;
    pitch_ = initialPitch_;
    updatePosition();
}

Camera3D OrbitCamera::camera() const {
    Camera3D result{};
    result.position = position_;
    result.target = target_;
    result.up = {0.0f, 1.0f, 0.0f};
    result.fovy = 45.0f;
    result.projection = CAMERA_PERSPECTIVE;
    return result;
}

void OrbitCamera::updatePosition() {
    const float yawRadians = yaw_ * DEG2RAD;
    const float pitchRadians = pitch_ * DEG2RAD;
    const float horizontal = distance_ * std::cos(pitchRadians);

    position_ = {
            target_.x + horizontal * std::sin(yawRadians),
            target_.y + distance_ * std::sin(pitchRadians),
            target_.z + horizontal * std::cos(yawRadians),
    };
}
