#include "app/water/WaterSimulation3D.h"

#include "raylib.h"
#include "raymath.h"
#include "rlgl.h"

#include <algorithm>
#include <cmath>

namespace {
constexpr float kMaxStep = 1.0f / 60.0f;
constexpr float kHeightVisualScale = 2.5f;
constexpr float kBrushImpulse = 0.02f;

const Color kBackground = {12, 16, 24, 255};
} // namespace

WaterSimulation3D::WaterSimulation3D()
        : camera_({0.0f, 0.0f, 0.0f}, 16.0f, 45.0f, 45.0f) {
    reset();
}

void WaterSimulation3D::reset() {
    const std::size_t cells = static_cast<std::size_t>(config_.gridSize) * config_.gridSize;
    heights_.assign(cells, 0.0f);
    velocities_.assign(cells, 0.0f);
    nextVelocities_.assign(cells, 0.0f);
    camera_.reset();
}

int WaterSimulation3D::index(int x, int z) const {
    const int n = config_.gridSize;
    x = std::clamp(x, 0, n - 1);
    z = std::clamp(z, 0, n - 1);
    return z * n + x;
}

void WaterSimulation3D::update(float dt) {
    dt = std::clamp(dt, 0.0f, kMaxStep);
    if (dt <= 0.0f) {
        return;
    }

    const int n = config_.gridSize;
    const float stiffness = config_.stiffness;

    for (int z = 0; z < n; ++z) {
        for (int x = 0; x < n; ++x) {
            const int i = z * n + x;
            const float height = heights_[i];

            const float left = heights_[index(x - 1, z)];
            const float right = heights_[index(x + 1, z)];
            const float up = heights_[index(x, z - 1)];
            const float down = heights_[index(x, z + 1)];

            const float acceleration = stiffness * (left + right + up + down - 4.0f * height);
            float velocity = velocities_[i] + acceleration * dt;
            velocity *= std::pow(config_.damping, dt * 60.0f);
            velocity = std::clamp(velocity, -config_.maxVelocity, config_.maxVelocity);
            nextVelocities_[i] = velocity;
        }
    }

    for (std::size_t i = 0; i < heights_.size(); ++i) {
        velocities_[i] = nextVelocities_[i];
        heights_[i] += velocities_[i] * dt;
    }
}

void WaterSimulation3D::handleInput() {
    if (IsMouseButtonDown(MOUSE_BUTTON_RIGHT)) {
        const Vector2 delta = GetMouseDelta();
        camera_.orbit(delta.x, delta.y);
    }

    const float wheel = GetMouseWheelMove();
    if (std::fabs(wheel) > 0.0f) {
        camera_.zoom(wheel);
    }

    if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
        return;
    }

    const Ray ray = GetScreenToWorldRay(GetMousePosition(), camera_.camera());
    if (std::fabs(ray.direction.y) < 1e-5f) {
        return;
    }

    const float t = (0.0f - ray.position.y) / ray.direction.y;
    if (t <= 0.0f) {
        return;
    }

    const Vector3 hit = Vector3Add(ray.position, Vector3Scale(ray.direction, t));
    const float impulse = std::clamp(-GetMouseDelta().y * kBrushImpulse, -2.0f, 2.0f);
    if (std::fabs(impulse) > 0.005f) {
        disturbBrush(hit.x, hit.z, impulse);
    }
}

void WaterSimulation3D::disturbBrush(float worldX, float worldZ, float impulse) {
    const int n = config_.gridSize;
    const float u = worldX / config_.worldSize + 0.5f;
    const float v = worldZ / config_.worldSize + 0.5f;
    if (u < 0.0f || u > 1.0f || v < 0.0f || v > 1.0f) {
        return;
    }

    const int centerX = std::clamp(static_cast<int>(u * static_cast<float>(n - 1)), 0, n - 1);
    const int centerZ = std::clamp(static_cast<int>(v * static_cast<float>(n - 1)), 0, n - 1);

    constexpr int kRadius = 4;
    constexpr float kSigma = 2.0f;

    for (int dz = -kRadius; dz <= kRadius; ++dz) {
        for (int dx = -kRadius; dx <= kRadius; ++dx) {
            const int x = centerX + dx;
            const int z = centerZ + dz;
            if (x < 0 || x >= n || z < 0 || z >= n) {
                continue;
            }
            const float falloff = std::exp(-static_cast<float>(dx * dx + dz * dz) /
                                           (2.0f * kSigma * kSigma));
            float& velocity = velocities_[z * n + x];
            velocity = std::clamp(velocity + impulse * falloff,
                                  -config_.maxVelocity, config_.maxVelocity);
        }
    }
}

void WaterSimulation3D::draw() {
    ClearBackground(kBackground);

    BeginMode3D(camera_.camera());

    rlPushMatrix();
    rlTranslatef(0.0f, -1.2f, 0.0f);
    DrawGrid(20, 0.5f);
    rlPopMatrix();

    const int n = config_.gridSize;
    const float half = config_.worldSize * 0.5f;
    const float step = config_.worldSize / static_cast<float>(n - 1);

    auto surfacePoint = [&](int x, int z) {
        return Vector3{
                -half + static_cast<float>(x) * step,
                heights_[z * n + x] * kHeightVisualScale,
                -half + static_cast<float>(z) * step,
        };
    };

    rlBegin(RL_TRIANGLES);
    for (int z = 0; z + 1 < n; ++z) {
        for (int x = 0; x + 1 < n; ++x) {
            const Vector3 p00 = surfacePoint(x, z);
            const Vector3 p10 = surfacePoint(x + 1, z);
            const Vector3 p01 = surfacePoint(x, z + 1);
            const Vector3 p11 = surfacePoint(x + 1, z + 1);

            const float average = (p00.y + p10.y + p01.y + p11.y) * 0.25f;
            const float mix = std::clamp(0.5f + average * 3.0f, 0.0f, 1.0f);
            rlColor4ub(static_cast<unsigned char>(24 + 70 * mix),
                       static_cast<unsigned char>(90 + 110 * mix),
                       static_cast<unsigned char>(170 + 70 * mix),
                       235);

            rlVertex3f(p00.x, p00.y, p00.z);
            rlVertex3f(p10.x, p10.y, p10.z);
            rlVertex3f(p11.x, p11.y, p11.z);

            rlVertex3f(p00.x, p00.y, p00.z);
            rlVertex3f(p11.x, p11.y, p11.z);
            rlVertex3f(p01.x, p01.y, p01.z);
        }
    }
    rlEnd();

    // Sparse wire grid for depth perception.
    for (int z = 0; z < n; z += 10) {
        for (int x = 0; x + 1 < n; ++x) {
            DrawLine3D(surfacePoint(x, z), surfacePoint(x + 1, z), Fade(SKYBLUE, 0.10f));
        }
    }
    for (int x = 0; x < n; x += 10) {
        for (int z = 0; z + 1 < n; ++z) {
            DrawLine3D(surfacePoint(x, z), surfacePoint(x, z + 1), Fade(SKYBLUE, 0.10f));
        }
    }

    EndMode3D();

    DrawText("Left-drag: ripple | Right-drag: orbit | Wheel: zoom", 12, 10, 20, RAYWHITE);
    DrawText("R: reset | SPACE: pause | TAB: switch", 12, 34, 20, LIGHTGRAY);
}
