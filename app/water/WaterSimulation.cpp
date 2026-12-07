#include "app/water/WaterSimulation.h"

#include "raylib.h"

#include <algorithm>
#include <cmath>

namespace {
// Explicit integration is stable while sqrt(stiffness) * dt < 1.
constexpr float kMaxStep = 1.0f / 30.0f;
// Keeps stiffness safe for kMaxStep.
constexpr float kStiffnessLimit = 900.0f;

constexpr float kPixelsPerUnit = 120.0f; // height units -> pixels
constexpr float kMouseImpulse = 0.9f;

const Color kBackgroundColor = {18, 22, 30, 255};
const Color kWaterColor = {40, 120, 220, 230};
const Color kSurfaceColor = {120, 200, 255, 255};
} // namespace

WaterSimulation::WaterSimulation() : WaterSimulation(Config{}) {}

WaterSimulation::WaterSimulation(Config config) : config_(config) {
    config_.columns = std::max(config_.columns, 2);
    reset();
}

void WaterSimulation::setColumnCount(int columns) {
    config_.columns = std::max(columns, 2);
    reset();
}

void WaterSimulation::reset() {
    heights_.assign(config_.columns, 0.0f);
    velocities_.assign(config_.columns, 0.0f);
}

void WaterSimulation::update(float dt) {
    dt = std::clamp(dt, 0.0f, kMaxStep);
    if (dt <= 0.0f) {
        return;
    }

    const int n = columns();
    std::vector<float> nextVelocities(n);

    const float stiffness = std::min(config_.stiffness, kStiffnessLimit);
    for (int i = 0; i < n; ++i) {
        const float left = heights_[clampedIndex(i - 1)];
        const float right = heights_[clampedIndex(i + 1)];

        // Discrete 1D wave equation: h_tt = stiffness * h_xx.
        const float acceleration = stiffness * (left + right - 2.0f * heights_[i]);

        float velocity = velocities_[i] + acceleration * dt;
        // Frame-rate independent damping.
        velocity *= std::pow(config_.damping, dt * 60.0f);
        velocity = std::clamp(velocity, -config_.maxVelocity, config_.maxVelocity);
        nextVelocities[i] = velocity;
    }

    for (int i = 0; i < n; ++i) {
        velocities_[i] = nextVelocities[i];
        heights_[i] += velocities_[i] * dt;
    }
}

void WaterSimulation::handleInput() {
    if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
        return;
    }

    const float columnWidth = static_cast<float>(GetScreenWidth()) / columns();
    const int column = static_cast<int>(GetMouseX() / columnWidth);

    // Dragging up (negative screen delta) pushes water up.
    const float drag = GetMouseDelta().y;
    const float impulse = std::clamp(-drag * kMouseImpulse, -2.0f, 2.0f);
    if (std::fabs(impulse) > 0.01f) {
        disturb(column, impulse);
    }
}

void WaterSimulation::draw() {
    const int screenWidth = GetScreenWidth();
    const int screenHeight = GetScreenHeight();
    const float restY = screenHeight * 0.6f;
    const float columnWidth = static_cast<float>(screenWidth) / columns();

    ClearBackground(kBackgroundColor);

    // Water body: one filled rectangle per column.
    for (int i = 0; i < columns(); ++i) {
        const float x = static_cast<float>(i) * columnWidth;
        const float surfaceY = restY - height(i) * kPixelsPerUnit;
        const float top = std::min(surfaceY, static_cast<float>(screenHeight));
        DrawRectangleRec(
                {x, top, columnWidth + 1.0f, static_cast<float>(screenHeight) - top},
                kWaterColor);
    }

    // Surface outline for a crisper read of the waves.
    for (int i = 0; i + 1 < columns(); ++i) {
        const float x0 = (static_cast<float>(i) + 0.5f) * columnWidth;
        const float x1 = (static_cast<float>(i) + 1.5f) * columnWidth;
        const float y0 = restY - height(i) * kPixelsPerUnit;
        const float y1 = restY - height(i + 1) * kPixelsPerUnit;
        DrawLineEx({x0, y0}, {x1, y1}, 2.0f, kSurfaceColor);
    }

    // Rest-level guide line.
    DrawLine(0, static_cast<int>(restY), screenWidth, static_cast<int>(restY),
             Fade(RAYWHITE, 0.15f));

    DrawText("Drag to disturb water | R: reset | SPACE: pause | TAB: switch",
             12, 10, 20, RAYWHITE);
}

void WaterSimulation::disturb(int column, float impulse) {
    if (column < 0 || column >= columns()) {
        return;
    }
    velocities_[column] = std::clamp(velocities_[column] + impulse,
                                     -config_.maxVelocity, config_.maxVelocity);
}

float WaterSimulation::height(int column) const {
    if (column < 0 || column >= columns()) {
        return 0.0f;
    }
    return heights_[column];
}

float WaterSimulation::velocity(int column) const {
    if (column < 0 || column >= columns()) {
        return 0.0f;
    }
    return velocities_[column];
}

int WaterSimulation::clampedIndex(int column) const {
    // Clamped edges = closed tank walls (water cannot leak out the sides).
    return std::clamp(column, 0, columns() - 1);
}
