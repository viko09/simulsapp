#include "app/optics/LaserSimulation3D.h"

#include "raymath.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace {
const Color kBackground = {12, 16, 24, 255};
const Color kMirrorColor = {180, 205, 235, 255};
const Color kMirrorEdge = {230, 240, 255, 255};
const Color kConvexColor = {90, 210, 255, 255};
const Color kConvexEdge = {140, 235, 255, 255};
const Color kConcaveColor = {255, 170, 90, 255};
const Color kConcaveEdge = {255, 205, 140, 255};
const Color kFocalColor = {255, 235, 140, 255};
const Color kBeamColor = {255, 70, 70, 255};

constexpr float kFocalPickRadius = 0.22f;
constexpr float kMinFocal = 0.6f;
constexpr float kMaxFocal = 12.0f;
constexpr int kScatterRays = 5;
constexpr int kRayBudget = 512;
constexpr int kMaxBounces = 24;
constexpr float kWorldLimit = 11.0f;

float random01(uint32_t& state) {
    state = state * 1664525u + 1013904223u;
    return static_cast<float>(state >> 8) * (1.0f / 16777216.0f);
}

Vector3 cosineHemisphere(Vector3 direction, uint32_t& rng) {
    const Vector3 w = Vector3Normalize(direction);
    const Vector3 reference = std::fabs(w.x) > 0.9f ? Vector3{0.0f, 1.0f, 0.0f}
                                                    : Vector3{1.0f, 0.0f, 0.0f};
    const Vector3 u = Vector3Normalize(Vector3CrossProduct(reference, w));
    const Vector3 v = Vector3CrossProduct(w, u);

    const float r1 = random01(rng);
    const float r2 = random01(rng);
    const float radius = std::sqrt(r1);
    const float theta = 2.0f * PI * r2;

    const Vector3 result = Vector3Add(
            Vector3Add(Vector3Scale(u, std::cos(theta) * radius),
                       Vector3Scale(v, std::sin(theta) * radius)),
            Vector3Scale(w, std::sqrt(std::max(0.0f, 1.0f - r1))));
    return Vector3Normalize(result);
}
} // namespace

Vector3 LaserSimulation3D::Mirror3D::right() const {
    return {std::cos(yaw), 0.0f, -std::sin(yaw)};
}

Vector3 LaserSimulation3D::Mirror3D::up() const {
    const Vector3 yawNormal = {std::sin(yaw), 0.0f, std::cos(yaw)};
    return {-yawNormal.x * std::sin(pitch), std::cos(pitch), -yawNormal.z * std::sin(pitch)};
}

Vector3 LaserSimulation3D::Mirror3D::normal() const {
    return Vector3Normalize(Vector3CrossProduct(right(), up()));
}

Vector3 LaserSimulation3D::Lens3D::right() const {
    return {std::cos(yaw), 0.0f, -std::sin(yaw)};
}

Vector3 LaserSimulation3D::Lens3D::up() const {
    const Vector3 yawNormal = {std::sin(yaw), 0.0f, std::cos(yaw)};
    return {-yawNormal.x * std::sin(pitch), std::cos(pitch), -yawNormal.z * std::sin(pitch)};
}

Vector3 LaserSimulation3D::Lens3D::normal() const {
    return Vector3Normalize(Vector3CrossProduct(right(), up()));
}

LaserSimulation3D::LaserSimulation3D()
        : camera_({0.0f, 0.8f, 0.0f}, 22.0f, 40.0f, 35.0f) {
    reset();
}

void LaserSimulation3D::reset() {
    emitter_ = {-9.0f, 0.8f, 0.0f};
    launchDirection_ = {1.0f, 0.0f, 0.0f};

    mirrors_.clear();
    lenses_.clear();

    mirrors_.push_back({{2.0f, 0.8f, 0.0f}, 1.2f, 0.8f, 45.0f * DEG2RAD, 0.0f});
    mirrors_.push_back({{2.0f, 0.8f, -4.0f}, 1.2f, 0.8f, 45.0f * DEG2RAD, 0.0f});
    lenses_.push_back({{5.5f, 0.8f, -4.0f}, 1.2f, 90.0f * DEG2RAD, 0.0f, 2.5f, false});

    laserOn_ = true;
    dragMode_ = DragMode::None;
    dragIndex_ = -1;
    hoveredMirror_ = -1;
    hoveredLens_ = -1;
    hoveredFocalLens_ = -1;
    selectedLens_ = lenses_.empty() ? -1 : 0;
    camera_.reset();
    traceScene();
}

void LaserSimulation3D::handleInput() {
    if (IsKeyPressed(KEY_L)) {
        laserOn_ = !laserOn_;
    }

    const Ray ray = GetScreenToWorldRay(GetMousePosition(), camera_.camera());
    updateHover(ray);

    const int activeLens = hoveredLens_ >= 0 ? hoveredLens_ : selectedLens_;
    if (IsKeyPressed(KEY_C) && activeLens >= 0) {
        lenses_[activeLens].focalLength *= -1.0f;
        selectedLens_ = activeLens;
    }
    if (IsKeyPressed(KEY_M) && activeLens >= 0) {
        lenses_[activeLens].lambertian = !lenses_[activeLens].lambertian;
        selectedLens_ = activeLens;
    }

    if (IsMouseButtonDown(MOUSE_BUTTON_RIGHT)) {
        const Vector2 delta = GetMouseDelta();
        camera_.orbit(delta.x, delta.y);
    }

    const float wheel = GetMouseWheelMove();
    if (std::fabs(wheel) > 0.0f) {
        const bool shift = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
        if (hoveredFocalLens_ >= 0) {
            Lens3D& lens = lenses_[hoveredFocalLens_];
            const float magnitude = std::clamp(std::fabs(lens.focalLength) + wheel * 0.3f,
                                               kMinFocal, kMaxFocal);
            lens.focalLength = std::copysign(magnitude, lens.focalLength);
        } else if (hoveredMirror_ >= 0) {
            if (shift) {
                mirrors_[hoveredMirror_].pitch += wheel * 0.08f;
            } else {
                mirrors_[hoveredMirror_].yaw += wheel * 0.08f;
            }
        } else if (hoveredLens_ >= 0) {
            Lens3D& lens = lenses_[hoveredLens_];
            const float magnitude = std::clamp(std::fabs(lens.focalLength) + wheel * 0.3f,
                                               kMinFocal, kMaxFocal);
            lens.focalLength = std::copysign(magnitude, lens.focalLength);
        } else {
            camera_.zoom(wheel);
        }
    }

    if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
        int focalLens = -1;
        float focalT = std::numeric_limits<float>::max();

        for (int i = 0; i < static_cast<int>(lenses_.size()); ++i) {
            for (int sign = -1; sign <= 1; sign += 2) {
                float t = 0.0f;
                const Vector3 marker = lensFocalPoint(lenses_[i], sign > 0);
                if (raySphere(ray.position, ray.direction, marker, kFocalPickRadius, t) &&
                    t < focalT) {
                    focalT = t;
                    focalLens = i;
                }
            }
        }

        if (focalLens >= 0) {
            dragMode_ = DragMode::Focal;
            dragIndex_ = focalLens;
            selectedLens_ = focalLens;
        } else {
            int mirrorIndex = -1;
            int lensIndex = -1;
            float mirrorT = std::numeric_limits<float>::max();
            float lensT = std::numeric_limits<float>::max();

            for (int i = 0; i < static_cast<int>(mirrors_.size()); ++i) {
                float t = 0.0f;
                if (rayMirror(mirrors_[i], ray.position, ray.direction, t) && t < mirrorT) {
                    mirrorT = t;
                    mirrorIndex = i;
                }
            }
            for (int i = 0; i < static_cast<int>(lenses_.size()); ++i) {
                float t = 0.0f;
                if (rayLens(lenses_[i], ray.position, ray.direction, t) && t < lensT) {
                    lensT = t;
                    lensIndex = i;
                }
            }

            if (mirrorIndex >= 0 && (lensIndex < 0 || mirrorT <= lensT)) {
                dragMode_ = DragMode::MoveMirror;
                dragIndex_ = mirrorIndex;
                Vector3 hit{};
                if (rayPlaneY(ray, mirrors_[mirrorIndex].center.y, hit)) {
                    grabOffset_ = Vector3Subtract(mirrors_[mirrorIndex].center, hit);
                }
            } else if (lensIndex >= 0) {
                dragMode_ = DragMode::MoveLens;
                dragIndex_ = lensIndex;
                selectedLens_ = lensIndex;
                Vector3 hit{};
                if (rayPlaneY(ray, lenses_[lensIndex].center.y, hit)) {
                    grabOffset_ = Vector3Subtract(lenses_[lensIndex].center, hit);
                }
            } else {
                dragMode_ = DragMode::None;
                dragIndex_ = -1;
            }
        }
    }

    if (IsMouseButtonDown(MOUSE_BUTTON_LEFT) && dragMode_ != DragMode::None && dragIndex_ >= 0) {
        Vector3 hit{};
        switch (dragMode_) {
            case DragMode::MoveMirror: {
                if (rayPlaneY(ray, mirrors_[dragIndex_].center.y, hit)) {
                    const Vector3 target = Vector3Add(hit, grabOffset_);
                    mirrors_[dragIndex_].center.x = std::clamp(target.x, -kWorldLimit, kWorldLimit);
                    mirrors_[dragIndex_].center.z = std::clamp(target.z, -kWorldLimit, kWorldLimit);
                }
                break;
            }
            case DragMode::MoveLens: {
                if (rayPlaneY(ray, lenses_[dragIndex_].center.y, hit)) {
                    const Vector3 target = Vector3Add(hit, grabOffset_);
                    lenses_[dragIndex_].center.x = std::clamp(target.x, -kWorldLimit, kWorldLimit);
                    lenses_[dragIndex_].center.z = std::clamp(target.z, -kWorldLimit, kWorldLimit);
                }
                break;
            }
            case DragMode::Focal: {
                float axisDistance = 0.0f;
                if (closestPointOnAxis(ray, lenses_[dragIndex_].center,
                                       lenses_[dragIndex_].normal(), axisDistance)) {
                    float focal = std::clamp(axisDistance, -kMaxFocal, kMaxFocal);
                    if (std::fabs(focal) < kMinFocal) {
                        focal = std::copysign(kMinFocal, std::fabs(focal) > 0.0f ? focal : 1.0f);
                    }
                    lenses_[dragIndex_].focalLength = focal;
                }
                break;
            }
            case DragMode::None:
                break;
        }
    }

    if (IsMouseButtonReleased(MOUSE_BUTTON_LEFT)) {
        dragMode_ = DragMode::None;
        dragIndex_ = -1;
    }
}

void LaserSimulation3D::update(float dt) {
    // Pure geometry: tracing happens during draw().
    (void)dt;
}

void LaserSimulation3D::traceScene() {
    beamSegments_.clear();
    if (!laserOn_) {
        return;
    }

    static const Vector3 kBundleOffsets[7] = {
            {0.0f, 0.0f, 0.0f},
            {0.0f, 0.22f, 0.0f},
            {0.0f, -0.22f, 0.0f},
            {0.0f, 0.0f, 0.22f},
            {0.0f, 0.0f, -0.22f},
            {0.0f, 0.155f, 0.155f},
            {0.0f, -0.155f, -0.155f},
    };

    int budget = kRayBudget;
    uint32_t rng = 0x5EED1234u;

    for (const Vector3& offset : kBundleOffsets) {
        traceRay(Vector3Add(emitter_, offset), launchDirection_, kMaxBounces, budget, rng);
    }
}

void LaserSimulation3D::traceRay(Vector3 position, Vector3 direction, int bounces,
                                 int& budget, uint32_t& rng) {
    if (budget <= 0 || bounces <= 0) {
        return;
    }
    --budget;

    for (int bounce = 0; bounce < bounces; ++bounce) {
        float nearestT = std::numeric_limits<float>::max();
        int nearestMirror = -1;
        int nearestLens = -1;

        for (int i = 0; i < static_cast<int>(mirrors_.size()); ++i) {
            float t = 0.0f;
            if (rayMirror(mirrors_[i], position, direction, t) && t < nearestT) {
                nearestT = t;
                nearestMirror = i;
                nearestLens = -1;
            }
        }
        for (int i = 0; i < static_cast<int>(lenses_.size()); ++i) {
            float t = 0.0f;
            if (rayLens(lenses_[i], position, direction, t) && t < nearestT) {
                nearestT = t;
                nearestLens = i;
                nearestMirror = -1;
            }
        }

        if (nearestMirror < 0 && nearestLens < 0) {
            beamSegments_.push_back({position,
                                     Vector3Add(position, Vector3Scale(direction, 40.0f))});
            return;
        }

        const Vector3 hit = Vector3Add(position, Vector3Scale(direction, nearestT));
        beamSegments_.push_back({position, hit});

        if (nearestMirror >= 0) {
            const Vector3 normal = mirrors_[nearestMirror].normal();
            const float projection = Vector3DotProduct(direction, normal);
            direction = Vector3Normalize(
                    Vector3Subtract(direction, Vector3Scale(normal, 2.0f * projection)));
        } else {
            const Lens3D& lens = lenses_[nearestLens];
            if (lens.lambertian) {
                for (int s = 0; s < kScatterRays && budget > 0; ++s) {
                    const Vector3 scattered = cosineHemisphere(direction, rng);
                    traceRay(Vector3Add(hit, Vector3Scale(scattered, 0.01f)), scattered,
                             bounces - bounce - 1, budget, rng);
                }
                return;
            }

            // Thin-lens approximation: d_out = normalize(d - r/f).
            const Vector3 normal = lens.normal();
            const Vector3 offset = Vector3Subtract(hit, lens.center);
            const Vector3 parallel = Vector3Scale(normal, Vector3DotProduct(direction, normal));
            const Vector3 perpendicular = Vector3Subtract(direction, parallel);
            direction = Vector3Normalize(Vector3Subtract(
                    Vector3Add(parallel, perpendicular),
                    Vector3Scale(offset, 1.0f / lens.focalLength)));
        }

        position = Vector3Add(hit, Vector3Scale(direction, 0.01f));
    }
}

void LaserSimulation3D::updateHover(const Ray& ray) {
    hoveredMirror_ = -1;
    hoveredLens_ = -1;
    hoveredFocalLens_ = -1;

    float nearest = std::numeric_limits<float>::max();
    for (int i = 0; i < static_cast<int>(mirrors_.size()); ++i) {
        float t = 0.0f;
        if (rayMirror(mirrors_[i], ray.position, ray.direction, t) && t < nearest) {
            nearest = t;
            hoveredMirror_ = i;
        }
    }
    for (int i = 0; i < static_cast<int>(lenses_.size()); ++i) {
        float t = 0.0f;
        if (rayLens(lenses_[i], ray.position, ray.direction, t) && t < nearest) {
            nearest = t;
            hoveredLens_ = i;
        }
    }

    float nearestFocal = std::numeric_limits<float>::max();
    for (int i = 0; i < static_cast<int>(lenses_.size()); ++i) {
        for (int sign = -1; sign <= 1; sign += 2) {
            float t = 0.0f;
            const Vector3 marker = lensFocalPoint(lenses_[i], sign > 0);
            if (raySphere(ray.position, ray.direction, marker, kFocalPickRadius, t) &&
                t < nearestFocal) {
                nearestFocal = t;
                hoveredFocalLens_ = i;
            }
        }
    }
}

bool LaserSimulation3D::rayMirror(const Mirror3D& mirror, Vector3 origin, Vector3 direction,
                                  float& t) {
    const Vector3 normal = mirror.normal();
    const float denominator = Vector3DotProduct(direction, normal);
    if (std::fabs(denominator) < 1e-6f) {
        return false;
    }

    t = Vector3DotProduct(Vector3Subtract(mirror.center, origin), normal) / denominator;
    if (t <= 1e-3f) {
        return false;
    }

    const Vector3 hit = Vector3Add(origin, Vector3Scale(direction, t));
    const Vector3 local = Vector3Subtract(hit, mirror.center);
    return std::fabs(Vector3DotProduct(local, mirror.right())) <= mirror.halfWidth &&
           std::fabs(Vector3DotProduct(local, mirror.up())) <= mirror.halfHeight;
}

bool LaserSimulation3D::rayLens(const Lens3D& lens, Vector3 origin, Vector3 direction,
                                float& t) {
    const Vector3 normal = lens.normal();
    const float denominator = Vector3DotProduct(direction, normal);
    if (std::fabs(denominator) < 1e-6f) {
        return false;
    }

    t = Vector3DotProduct(Vector3Subtract(lens.center, origin), normal) / denominator;
    if (t <= 1e-3f) {
        return false;
    }

    const Vector3 hit = Vector3Add(origin, Vector3Scale(direction, t));
    return Vector3Length(Vector3Subtract(hit, lens.center)) <= lens.radius;
}

bool LaserSimulation3D::raySphere(Vector3 origin, Vector3 direction, Vector3 center,
                                  float radius, float& t) {
    const Vector3 oc = Vector3Subtract(origin, center);
    const float b = Vector3DotProduct(oc, direction);
    const float c = Vector3DotProduct(oc, oc) - radius * radius;
    const float discriminant = b * b - c;
    if (discriminant < 0.0f) {
        return false;
    }

    const float root = std::sqrt(discriminant);
    t = -b - root;
    if (t < 0.0f) {
        t = -b + root;
    }
    return t > 0.0f;
}

bool LaserSimulation3D::rayPlaneY(const Ray& ray, float planeY, Vector3& hit) {
    if (std::fabs(ray.direction.y) < 1e-6f) {
        return false;
    }
    const float t = (planeY - ray.position.y) / ray.direction.y;
    if (t <= 0.0f) {
        return false;
    }
    hit = Vector3Add(ray.position, Vector3Scale(ray.direction, t));
    return true;
}

bool LaserSimulation3D::closestPointOnAxis(const Ray& ray, Vector3 axisCenter,
                                           Vector3 axisDirection, float& axisDistance) {
    const Vector3 w0 = Vector3Subtract(ray.position, axisCenter);
    const float b = Vector3DotProduct(ray.direction, axisDirection);
    const float d = Vector3DotProduct(ray.direction, w0);
    const float e = Vector3DotProduct(axisDirection, w0);
    const float denominator = 1.0f - b * b;
    if (std::fabs(denominator) < 1e-4f) {
        return false;
    }
    axisDistance = (e - b * d) / denominator;
    return true;
}

Vector3 LaserSimulation3D::lensFocalPoint(const Lens3D& lens, bool positiveSide) {
    const float distance = std::fabs(lens.focalLength);
    return Vector3Add(lens.center,
                      Vector3Scale(lens.normal(), positiveSide ? distance : -distance));
}

void LaserSimulation3D::drawMirror(const Mirror3D& mirror) const {
    const Vector3 right = Vector3Scale(mirror.right(), mirror.halfWidth);
    const Vector3 up = Vector3Scale(mirror.up(), mirror.halfHeight);
    const Vector3 c = mirror.center;

    const Vector3 a = Vector3Subtract(Vector3Subtract(c, right), up);
    const Vector3 b = Vector3Subtract(Vector3Add(c, right), up);
    const Vector3 d = Vector3Add(Vector3Add(c, right), up);
    const Vector3 e = Vector3Add(Vector3Subtract(c, right), up);

    DrawTriangle3D(a, b, d, Fade(kMirrorColor, 0.55f));
    DrawTriangle3D(a, d, e, Fade(kMirrorColor, 0.55f));

    DrawLine3D(a, b, kMirrorEdge);
    DrawLine3D(b, d, kMirrorEdge);
    DrawLine3D(d, e, kMirrorEdge);
    DrawLine3D(e, a, kMirrorEdge);
    DrawSphere(c, 0.05f, RAYWHITE);
}

void LaserSimulation3D::drawLens(const Lens3D& lens) const {
    const bool convex = lens.focalLength > 0.0f;
    const Color base = convex ? kConvexColor : kConcaveColor;
    const Color edge = convex ? kConvexEdge : kConcaveEdge;

    const Vector3 right = lens.right();
    const Vector3 up = lens.up();
    const Vector3 c = lens.center;

    constexpr int kSegments = 40;
    Vector3 previous = Vector3Add(c, Vector3Scale(right, lens.radius));
    for (int i = 1; i <= kSegments; ++i) {
        const float angle = 2.0f * PI * static_cast<float>(i) / static_cast<float>(kSegments);
        const Vector3 current = Vector3Add(
                c,
                Vector3Add(Vector3Scale(right, std::cos(angle) * lens.radius),
                           Vector3Scale(up, std::sin(angle) * lens.radius)));
        DrawTriangle3D(c, previous, current, Fade(base, 0.30f));
        DrawLine3D(previous, current, edge);
        previous = current;
    }

    const Vector3 axis = lens.normal();
    const float focal = std::fabs(lens.focalLength);
    const Vector3 positive = Vector3Add(c, Vector3Scale(axis, focal));
    const Vector3 negative = Vector3Subtract(c, Vector3Scale(axis, focal));

    DrawLine3D(negative, positive, Fade(RAYWHITE, 0.25f));
    DrawSphere(positive, 0.11f, kFocalColor);
    DrawSphere(negative, 0.11f, Fade(kFocalColor, 0.5f));
    DrawSphere(c, 0.05f, RAYWHITE);
}

void LaserSimulation3D::drawBeam() const {
    if (!laserOn_ || beamSegments_.empty()) {
        return;
    }

    if (beamSegments_.size() < 300) {
        for (const BeamSegment& segment : beamSegments_) {
            DrawCylinderEx(segment.a, segment.b, 0.055f, 0.055f, 6, Fade(kBeamColor, 0.10f));
        }
    }
    for (const BeamSegment& segment : beamSegments_) {
        DrawCylinderEx(segment.a, segment.b, 0.02f, 0.02f, 6, kBeamColor);
    }
}

void LaserSimulation3D::draw() {
    traceScene();

    ClearBackground(kBackground);
    BeginMode3D(camera_.camera());

    DrawGrid(30, 1.0f);

    for (const Mirror3D& mirror : mirrors_) {
        drawMirror(mirror);
    }
    for (const Lens3D& lens : lenses_) {
        drawLens(lens);
    }

    drawBeam();

    const Vector3 back = Vector3Subtract(emitter_, Vector3Scale(launchDirection_, 0.4f));
    DrawCylinderEx(back, emitter_, 0.12f, 0.18f, 12, DARKGRAY);
    DrawSphere(emitter_, 0.16f, laserOn_ ? kBeamColor : DARKGRAY);

    EndMode3D();

    DrawText("Left-drag: move | Right-drag: orbit | Wheel: zoom/rotate", 12, 10, 20, RAYWHITE);
    DrawText("C: convex/concave | M: Lambertian | L: laser | R: reset | SPACE: pause | TAB: switch",
             12, 34, 20, LIGHTGRAY);

    const int infoLens = hoveredLens_ >= 0 ? hoveredLens_ : selectedLens_;
    if (infoLens >= 0) {
        const Lens3D& lens = lenses_[infoLens];
        DrawText(TextFormat("Lens: %s   f = %.2f   Lambertian: %s",
                            lens.focalLength > 0.0f ? "CONVEX" : "CONCAVE",
                            static_cast<double>(std::fabs(lens.focalLength)),
                            lens.lambertian ? "ON" : "OFF"),
                 12, 64, 20, lens.focalLength > 0.0f ? kConvexEdge : kConcaveEdge);
    }

    if (!laserOn_) {
        DrawText("LASER OFF", 12, 92, 20, YELLOW);
    }
}
