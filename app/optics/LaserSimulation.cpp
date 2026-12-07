#include "app/optics/LaserSimulation.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace {
const Color kBackground = {14, 17, 24, 255};
const Color kMirrorShadow = {40, 45, 55, 255};
const Color kMirrorColor = {205, 215, 230, 255};
const Color kBeamColor = {255, 70, 70, 255};

constexpr float kGrabRadius = 14.0f;
constexpr float kWheelRotation = 0.08f; // radians per wheel notch
constexpr float kDragRotation = 0.01f;  // radians per pixel of right-drag
constexpr int kMaxBounces = 32;

Vector2 subtract(Vector2 a, Vector2 b) { return {a.x - b.x, a.y - b.y}; }
Vector2 add(Vector2 a, Vector2 b) { return {a.x + b.x, a.y + b.y}; }
Vector2 scale(Vector2 v, float s) { return {v.x * s, v.y * s}; }
float dot(Vector2 a, Vector2 b) { return a.x * b.x + a.y * b.y; }
float cross(Vector2 a, Vector2 b) { return a.x * b.y - a.y * b.x; }

Vector2 normalize(Vector2 v) {
    const float length = std::sqrt(dot(v, v));
    return length > 0.0f ? scale(v, 1.0f / length) : Vector2{0.0f, 0.0f};
}

float distancePointSegment(Vector2 p, Vector2 a, Vector2 b) {
    const Vector2 ab = subtract(b, a);
    const float lengthSquared = dot(ab, ab);
    float t = lengthSquared > 0.0f ? dot(subtract(p, a), ab) / lengthSquared : 0.0f;
    t = std::clamp(t, 0.0f, 1.0f);
    const Vector2 closest = add(a, scale(ab, t));
    const Vector2 delta = subtract(p, closest);
    return std::sqrt(dot(delta, delta));
}

// Ray p + t*d against segment a + u*(b-a).
// On hit, returns the nearest t > 0 with u in [0, 1].
bool raySegment(Vector2 p, Vector2 d, Vector2 a, Vector2 b, float& t, float& u) {
    const Vector2 s = subtract(b, a);
    const float denominator = cross(d, s);
    if (std::fabs(denominator) < 1e-6f) {
        return false;
    }
    const Vector2 ap = subtract(a, p);
    t = cross(ap, s) / denominator;
    u = cross(ap, d) / denominator;
    return t > 1e-3f && u >= 0.0f && u <= 1.0f;
}
} // namespace

Vector2 LaserSimulation::Mirror::a() const {
    return {center.x - std::cos(angle) * halfLength,
            center.y - std::sin(angle) * halfLength};
}

Vector2 LaserSimulation::Mirror::b() const {
    return {center.x + std::cos(angle) * halfLength,
            center.y + std::sin(angle) * halfLength};
}

LaserSimulation::LaserSimulation() {
    reset();
}

void LaserSimulation::reset() {
    const float height = static_cast<float>(GetScreenHeight());
    const float beamY = height * 0.55f;

    emitter_ = {60.0f, beamY};
    direction_ = {1.0f, 0.0f};

    mirrors_.clear();
    mirrors_.push_back({{380.0f, beamY}, 70.0f, -45.0f * DEG2RAD});
    mirrors_.push_back({{380.0f, 200.0f}, 70.0f, -45.0f * DEG2RAD});
    mirrors_.push_back({{800.0f, 200.0f}, 70.0f, 45.0f * DEG2RAD});

    laserOn_ = true;
    draggingMirror_ = -1;
    rotatingMirror_ = -1;
    traceBeam();
}

void LaserSimulation::handleInput() {
    if (IsKeyPressed(KEY_L)) {
        laserOn_ = !laserOn_;
        traceBeam();
    }

    const Vector2 mouse = GetMousePosition();

    // Left button: grab and move a mirror.
    if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
        draggingMirror_ = mirrorAt(mouse, kGrabRadius);
        if (draggingMirror_ >= 0) {
            dragOffset_ = subtract(mirrors_[draggingMirror_].center, mouse);
        }
    }
    if (draggingMirror_ >= 0 && IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
        constexpr float margin = 20.0f;
        Vector2 center = add(mouse, dragOffset_);
        center.x = std::clamp(center.x, margin, GetScreenWidth() - margin);
        center.y = std::clamp(center.y, margin, GetScreenHeight() - margin);
        mirrors_[draggingMirror_].center = center;
        traceBeam();
    }
    if (IsMouseButtonReleased(MOUSE_BUTTON_LEFT)) {
        draggingMirror_ = -1;
    }

    // Right button: rotate the grabbed mirror.
    if (IsMouseButtonPressed(MOUSE_BUTTON_RIGHT)) {
        rotatingMirror_ = mirrorAt(mouse, kGrabRadius);
    }
    if (rotatingMirror_ >= 0 && IsMouseButtonDown(MOUSE_BUTTON_RIGHT)) {
        const float delta = GetMouseDelta().x;
        if (std::fabs(delta) > 0.0f) {
            mirrors_[rotatingMirror_].angle += delta * kDragRotation;
            traceBeam();
        }
    }
    if (IsMouseButtonReleased(MOUSE_BUTTON_RIGHT)) {
        rotatingMirror_ = -1;
    }

    // Mouse wheel: rotate the mirror under the cursor.
    const float wheel = GetMouseWheelMove();
    if (std::fabs(wheel) > 0.0f) {
        const int hovered = mirrorAt(mouse, kGrabRadius);
        if (hovered >= 0) {
            mirrors_[hovered].angle += wheel * kWheelRotation;
            traceBeam();
        }
    }
}

void LaserSimulation::update(float dt) {
    // Pure geometry: nothing to integrate.
    (void)dt;
}

void LaserSimulation::traceBeam() {
    beamPoints_.clear();
    if (!laserOn_) {
        return;
    }

    Vector2 position = emitter_;
    Vector2 direction = normalize(direction_);
    beamPoints_.push_back(position);

    for (int bounce = 0; bounce < kMaxBounces; ++bounce) {
        float nearestT = std::numeric_limits<float>::max();
        int nearestMirror = -1;

        for (int i = 0; i < static_cast<int>(mirrors_.size()); ++i) {
            float t = 0.0f;
            float u = 0.0f;
            if (raySegment(position, direction, mirrors_[i].a(), mirrors_[i].b(), t, u) &&
                t < nearestT) {
                nearestT = t;
                nearestMirror = i;
            }
        }

        if (nearestMirror < 0) {
            // No mirror left: extend the beam far enough to leave the screen.
            beamPoints_.push_back(add(position, scale(direction, 4000.0f)));
            break;
        }

        const Vector2 hit = add(position, scale(direction, nearestT));
        beamPoints_.push_back(hit);

        const Mirror& mirror = mirrors_[nearestMirror];
        const Vector2 surface = subtract(mirror.b(), mirror.a());
        const Vector2 normal = normalize({-surface.y, surface.x});
        const float projection = dot(direction, normal);
        direction = normalize(subtract(direction, scale(normal, 2.0f * projection)));

        position = hit;
    }
}

int LaserSimulation::mirrorAt(Vector2 point, float radius) const {
    int best = -1;
    float bestDistance = radius;
    for (int i = 0; i < static_cast<int>(mirrors_.size()); ++i) {
        const float distance = distancePointSegment(point, mirrors_[i].a(), mirrors_[i].b());
        if (distance <= bestDistance) {
            bestDistance = distance;
            best = i;
        }
    }
    return best;
}

void LaserSimulation::draw() {
    ClearBackground(kBackground);

    // Beam: wide faint glow plus a bright core.
    if (laserOn_ && beamPoints_.size() >= 2) {
        for (size_t i = 0; i + 1 < beamPoints_.size(); ++i) {
            DrawLineEx(beamPoints_[i], beamPoints_[i + 1], 9.0f, Fade(kBeamColor, 0.12f));
        }
        for (size_t i = 0; i + 1 < beamPoints_.size(); ++i) {
            DrawLineEx(beamPoints_[i], beamPoints_[i + 1], 3.0f, kBeamColor);
        }
    }

    // Mirrors.
    for (const Mirror& mirror : mirrors_) {
        DrawLineEx(mirror.a(), mirror.b(), 10.0f, kMirrorShadow);
        DrawLineEx(mirror.a(), mirror.b(), 6.0f, kMirrorColor);
        DrawCircleV(mirror.center, 4.0f, RAYWHITE);
    }

    // Emitter.
    DrawCircleV(emitter_, 11.0f, laserOn_ ? kBeamColor : DARKGRAY);
    DrawCircleV(emitter_, 5.0f, laserOn_ ? RAYWHITE : GRAY);

    DrawText("L: laser on/off | drag: move mirror | wheel / right-drag: rotate",
             12, 10, 20, RAYWHITE);
    DrawText("R: reset | SPACE: pause | TAB: switch", 12, 34, 20, LIGHTGRAY);

    if (!laserOn_) {
        DrawText("LASER OFF", 12, 58, 20, YELLOW);
    }
}
