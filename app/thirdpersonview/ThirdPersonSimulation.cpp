#include "app/thirdpersonview/ThirdPersonSimulation.h"

#include "raymath.h"
#include "rlgl.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace {
constexpr float kMapHalf = 32.0f;
constexpr float kPlayerRadius = 0.42f;
constexpr float kDogRadius = 0.34f;

constexpr float kWalkSpeed = 3.6f;
constexpr float kRunSpeed = 6.4f;
constexpr float kDogRunSpeed = 8.6f;

constexpr float kTrailHalfWidth = 1.15f;
constexpr float kStrideRate = 3.0f;
constexpr float kDogStrideRate = 5.0f;
constexpr float kTurnRate = 12.0f;

constexpr float kOrbitSensitivity = 0.0045f;
constexpr float kPitchSensitivity = 0.12f;
constexpr float kMinPitch = 6.0f;
constexpr float kMaxPitch = 58.0f;
constexpr float kMinDistance = 3.0f;
constexpr float kMaxDistance = 13.0f;
constexpr float kViewHeight = 1.15f;

const Color kSky = {18, 24, 36, 255};
const Color kGrass = {28, 40, 34, 255};
const Color kDirt = {88, 72, 52, 255};
const Color kDirtEdge = {58, 48, 36, 255};

float random01(uint32_t& state) {
    state = state * 1664525u + 1013904223u;
    return static_cast<float>(state >> 8) * (1.0f / 16777216.0f);
}

float wrapAngle(float angle) {
    while (angle > PI) {
        angle -= 2.0f * PI;
    }
    while (angle < -PI) {
        angle += 2.0f * PI;
    }
    return angle;
}

float pointSegmentDistance(float px, float pz, Vector2 a, Vector2 b) {
    const float dx = b.x - a.x;
    const float dz = b.y - a.y;
    const float lengthSq = dx * dx + dz * dz;
    float t = 0.0f;
    if (lengthSq > 1e-6f) {
        t = std::clamp(((px - a.x) * dx + (pz - a.y) * dz) / lengthSq, 0.0f, 1.0f);
    }
    return std::hypot(px - (a.x + dx * t), pz - (a.y + dz * t));
}

Vector3 localToWorld(Vector3 origin, float heading, Vector3 local) {
    const float s = std::sin(heading);
    const float c = std::cos(heading);
    return {origin.x + local.x * c + local.z * s,
            origin.y + local.y,
            origin.z - local.x * s + local.z * c};
}

// Rotated cube, using the same yaw convention as localToWorld().
void drawOrientedCube(Vector3 center, Vector3 size, float heading, Color color) {
    rlPushMatrix();
    rlTranslatef(center.x, center.y, center.z);
    rlRotatef(heading * RAD2DEG, 0.0f, 1.0f, 0.0f);
    DrawCube({0.0f, 0.0f, 0.0f}, size.x, size.y, size.z, color);
    rlPopMatrix();
}

void drawShadow(Vector3 position, float radius, float alpha) {
    DrawCylinder({position.x, 0.02f, position.z}, radius, radius * 1.12f, 0.012f, 18, Fade(BLACK, alpha));
}
} // namespace

ThirdPersonSimulation::ThirdPersonSimulation() {
    reset();
}

void ThirdPersonSimulation::reset() {
    buildMap();

    player_ = {};
    player_.position = {trail_[4].x, 0.0f, trail_[4].y};
    player_.heading = std::atan2(trail_[5].x - trail_[4].x, trail_[5].y - trail_[4].y);

    dog_ = {};
    dog_.position = localToWorld(player_.position, player_.heading, {1.1f, 0.0f, -1.3f});
    dog_.heading = player_.heading;
    dogTailPhase_ = 0.0f;

    cameraYaw_ = player_.heading;
    cameraPitch_ = 24.0f;
    cameraDistance_ = 7.5f;
    cameraTarget_ = {player_.position.x, kViewHeight, player_.position.z};

    camera_.up = {0.0f, 1.0f, 0.0f};
    camera_.fovy = 50.0f;
    camera_.projection = CAMERA_PERSPECTIVE;

    moveAxis_ = {};
    running_ = false;
    orbiting_ = false;

    // Snap the camera instead of easing in from the origin.
    updateCamera(1.0f);
}

void ThirdPersonSimulation::buildMap() {
    trail_ = {
            {-30.0f, -26.0f},
            {-25.0f, -17.0f},
            {-27.0f, -7.0f},
            {-18.0f, -1.0f},
            {-10.0f, 6.0f},
            {-3.0f, 10.0f},
            {1.0f, 18.0f},
            {10.0f, 15.0f},
            {14.0f, 5.0f},
            {22.0f, -1.0f},
            {26.0f, -11.0f},
            {30.0f, -19.0f},
    };

    obstacles_.clear();
    bushes_.clear();

    uint32_t rng = 0x1f123bb5u;

    auto rgb = [](float r, float g, float b) {
        return Color{static_cast<unsigned char>(std::clamp(r, 0.0f, 255.0f)),
                     static_cast<unsigned char>(std::clamp(g, 0.0f, 255.0f)),
                     static_cast<unsigned char>(std::clamp(b, 0.0f, 255.0f)),
                     255};
    };

    auto isClear = [&](float x, float z, float radius) {
        for (const Obstacle& obstacle : obstacles_) {
            const float dx = obstacle.base.x - x;
            const float dz = obstacle.base.z - z;
            const float minDistance = obstacle.radius + radius + 1.4f;
            if (dx * dx + dz * dz < minDistance * minDistance) {
                return false;
            }
        }
        return true;
    };

    auto addTree = [&](float x, float z, float heightScale) {
        if (distanceToTrail(x, z) < kTrailHalfWidth + 1.9f) {
            return false;
        }
        if (std::hypot(x - trail_[4].x, z - trail_[4].y) < 5.0f) {
            return false;
        }

        const float tint = random01(rng);
        const bool conifer = random01(rng) > 0.4f;
        const float trunkRadius = conifer ? 0.42f + random01(rng) * 0.22f
                                          : 0.40f + random01(rng) * 0.20f;
        if (!isClear(x, z, trunkRadius)) {
            return false;
        }

        Obstacle tree{};
        tree.base = {x, 0.0f, z};
        tree.radius = trunkRadius;
        tree.conifer = conifer;

        const float baseHeight = conifer ? 11.0f + random01(rng) * 6.0f
                                         : 8.5f + random01(rng) * 3.5f;
        tree.height = baseHeight * heightScale;
        tree.color = rgb(38.0f + tint * 16.0f, 30.0f + tint * 12.0f, 24.0f + tint * 10.0f);
        tree.accent = conifer ? rgb(14.0f + tint * 16.0f, 32.0f + tint * 22.0f, 24.0f + tint * 12.0f)
                              : rgb(20.0f + tint * 18.0f, 36.0f + tint * 24.0f, 26.0f + tint * 14.0f);
        obstacles_.push_back(tree);
        return true;
    };

    // Interior woodland.
    for (int attempt = 0, placed = 0; attempt < 4000 && placed < 55; ++attempt) {
        const float x = (random01(rng) * 2.0f - 1.0f) * (kMapHalf - 3.0f);
        const float z = (random01(rng) * 2.0f - 1.0f) * (kMapHalf - 3.0f);
        if (addTree(x, z, 1.0f)) {
            ++placed;
        }
    }

    // Dense treeline around the edge of the map.
    for (int attempt = 0, placed = 0; attempt < 4000 && placed < 42; ++attempt) {
        const float x = (random01(rng) * 2.0f - 1.0f) * kMapHalf;
        const float z = (random01(rng) * 2.0f - 1.0f) * kMapHalf;
        if (std::max(std::fabs(x), std::fabs(z)) < kMapHalf - 4.0f) {
            continue;
        }
        if (addTree(x, z, 1.25f)) {
            ++placed;
        }
    }

    // Boulders.
    for (int attempt = 0, placed = 0; attempt < 2000 && placed < 12; ++attempt) {
        const float x = (random01(rng) * 2.0f - 1.0f) * (kMapHalf - 4.0f);
        const float z = (random01(rng) * 2.0f - 1.0f) * (kMapHalf - 4.0f);
        if (distanceToTrail(x, z) < kTrailHalfWidth + 0.8f) {
            continue;
        }
        if (std::hypot(x - trail_[4].x, z - trail_[4].y) < 4.0f) {
            continue;
        }

        const float radius = 0.45f + random01(rng) * 0.75f;
        if (!isClear(x, z, radius)) {
            continue;
        }

        const float tint = random01(rng);
        Obstacle rock{};
        rock.kind = ObstacleKind::Rock;
        rock.base = {x, 0.0f, z};
        rock.radius = radius;
        rock.height = radius * (0.9f + random01(rng) * 0.6f);
        rock.color = rgb(58.0f + tint * 18.0f, 62.0f + tint * 18.0f, 70.0f + tint * 20.0f);
        rock.accent = rock.color;
        obstacles_.push_back(rock);
        ++placed;
    }

    // Stumps beside the trail.
    for (int attempt = 0, placed = 0; attempt < 2000 && placed < 9; ++attempt) {
        const float x = (random01(rng) * 2.0f - 1.0f) * (kMapHalf - 5.0f);
        const float z = (random01(rng) * 2.0f - 1.0f) * (kMapHalf - 5.0f);
        if (distanceToTrail(x, z) < kTrailHalfWidth + 0.6f) {
            continue;
        }

        const float radius = 0.38f + random01(rng) * 0.16f;
        if (!isClear(x, z, radius)) {
            continue;
        }

        Obstacle stump{};
        stump.kind = ObstacleKind::Stump;
        stump.base = {x, 0.0f, z};
        stump.radius = radius;
        stump.height = 0.45f + random01(rng) * 0.2f;
        stump.color = rgb(58.0f, 46.0f, 36.0f);
        stump.accent = rgb(104.0f, 84.0f, 62.0f);
        obstacles_.push_back(stump);
        ++placed;
    }

    // Trail lamps at a few bends.
    const int lampWaypoints[] = {2, 5, 8};
    for (int waypoint : lampWaypoints) {
        const Vector2 a = trail_[waypoint];
        const Vector2 b = trail_[waypoint + 1];
        float dx = b.x - a.x;
        float dz = b.y - a.y;
        const float length = std::hypot(dx, dz);
        if (length < 1e-4f) {
            continue;
        }
        dx /= length;
        dz /= length;

        Obstacle lamp{};
        lamp.kind = ObstacleKind::Lamp;
        lamp.base = {a.x - dz * 2.8f, 0.0f, a.y + dx * 2.8f};
        lamp.radius = 0.16f;
        lamp.height = 2.9f;
        lamp.color = rgb(52.0f, 42.0f, 32.0f);
        lamp.accent = rgb(255.0f, 196.0f, 110.0f);
        obstacles_.push_back(lamp);
    }

    // Ferns and low bushes (decoration, no collision).
    for (int attempt = 0; attempt < 3000 && bushes_.size() < 150; ++attempt) {
        const float x = (random01(rng) * 2.0f - 1.0f) * (kMapHalf - 2.0f);
        const float z = (random01(rng) * 2.0f - 1.0f) * (kMapHalf - 2.0f);
        if (distanceToTrail(x, z) < kTrailHalfWidth + 0.3f) {
            continue;
        }

        bool clear = true;
        for (const Obstacle& obstacle : obstacles_) {
            if (std::hypot(x - obstacle.base.x, z - obstacle.base.z) < obstacle.radius + 0.6f) {
                clear = false;
                break;
            }
        }
        if (!clear) {
            continue;
        }

        const float tint = random01(rng);
        Bush bush{};
        bush.base = {x, 0.0f, z};
        bush.radius = 0.18f + random01(rng) * 0.4f;
        bush.color = rgb(16.0f + tint * 14.0f, 34.0f + tint * 20.0f, 26.0f + tint * 12.0f);
        bushes_.push_back(bush);
    }
}

float ThirdPersonSimulation::distanceToTrail(float x, float z) const {
    float best = 1e9f;
    for (std::size_t i = 0; i + 1 < trail_.size(); ++i) {
        best = std::min(best, pointSegmentDistance(x, z, trail_[i], trail_[i + 1]));
    }
    return best;
}

void ThirdPersonSimulation::handleInput() {
    float strafe = 0.0f;
    float forward = 0.0f;
    if (IsKeyDown(KEY_W) || IsKeyDown(KEY_UP)) {
        forward += 1.0f;
    }
    if (IsKeyDown(KEY_S) || IsKeyDown(KEY_DOWN)) {
        forward -= 1.0f;
    }
    if (IsKeyDown(KEY_D) || IsKeyDown(KEY_RIGHT)) {
        strafe += 1.0f;
    }
    if (IsKeyDown(KEY_A) || IsKeyDown(KEY_LEFT)) {
        strafe -= 1.0f;
    }

    moveAxis_ = {strafe, forward};
    running_ = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);

    orbiting_ = false;
    if (IsMouseButtonDown(MOUSE_BUTTON_RIGHT)) {
        const Vector2 delta = GetMouseDelta();
        cameraYaw_ -= delta.x * kOrbitSensitivity;
        cameraPitch_ = std::clamp(cameraPitch_ + delta.y * kPitchSensitivity, kMinPitch, kMaxPitch);
        orbiting_ = std::fabs(delta.x) > 0.0f || std::fabs(delta.y) > 0.0f;
    }

    const float wheel = GetMouseWheelMove();
    if (std::fabs(wheel) > 1e-4f) {
        cameraDistance_ = std::clamp(cameraDistance_ * (1.0f - wheel * 0.1f), kMinDistance, kMaxDistance);
    }
}

void ThirdPersonSimulation::update(float dt) {
    dt = std::clamp(dt, 0.0f, 1.0f / 30.0f);
    if (dt <= 0.0f) {
        return;
    }

    updatePlayer(dt);
    updateDog(dt);
    updateCamera(dt);
}

void ThirdPersonSimulation::updatePlayer(float dt) {
    const float inputLength = std::min(1.0f, std::hypot(moveAxis_.x, moveAxis_.y));
    const float targetSpeed = inputLength > 0.01f ? (running_ ? kRunSpeed : kWalkSpeed) : 0.0f;

    if (inputLength > 0.01f) {
        // Camera-relative movement: +Z of the input is where the camera looks.
        // Screen-right is the camera's right vector, cross(up, backward).
        const float forwardX = std::sin(cameraYaw_);
        const float forwardZ = std::cos(cameraYaw_);
        const float rightX = -std::cos(cameraYaw_);
        const float rightZ = std::sin(cameraYaw_);

        const float wishX = forwardX * moveAxis_.y + rightX * moveAxis_.x;
        const float wishZ = forwardZ * moveAxis_.y + rightZ * moveAxis_.x;
        if (std::hypot(wishX, wishZ) > 1e-4f) {
            const float desiredHeading = std::atan2(wishX, wishZ);
            const float blend = 1.0f - std::exp(-kTurnRate * dt);
            player_.heading += wrapAngle(desiredHeading - player_.heading) * blend;
        }
    }

    player_.speed += (targetSpeed - player_.speed) * (1.0f - std::exp(-8.0f * dt));
    if (player_.speed < 0.02f) {
        player_.speed = 0.0f;
    }

    player_.position.x += std::sin(player_.heading) * player_.speed * dt;
    player_.position.z += std::cos(player_.heading) * player_.speed * dt;

    resolveCollisions(player_.position, kPlayerRadius);
    player_.position.x = std::clamp(player_.position.x, -kMapHalf + 2.0f, kMapHalf - 2.0f);
    player_.position.z = std::clamp(player_.position.z, -kMapHalf + 2.0f, kMapHalf - 2.0f);
    player_.position.y = 0.0f;

    if (player_.speed > 0.1f) {
        player_.phase += player_.speed * dt * kStrideRate;
    } else {
        // Ease the limbs back to a neutral stance when standing still.
        const float nearest = std::round(player_.phase / PI) * PI;
        player_.phase += (nearest - player_.phase) * (1.0f - std::exp(-6.0f * dt));
    }
}

void ThirdPersonSimulation::updateDog(float dt) {
    const Vector3 slot = localToWorld(player_.position, player_.heading, {1.2f, 0.0f, -1.1f});
    const float toX = slot.x - dog_.position.x;
    const float toZ = slot.z - dog_.position.z;
    const float distance = std::hypot(toX, toZ);

    float targetSpeed = 0.0f;
    if (distance > 0.55f) {
        targetSpeed = std::clamp(distance * 3.5f, 1.2f, kDogRunSpeed);
        if (distance > 9.0f) {
            targetSpeed = kDogRunSpeed;
        }
    }

    dog_.speed += (targetSpeed - dog_.speed) * (1.0f - std::exp(-9.0f * dt));
    if (dog_.speed < 0.02f) {
        dog_.speed = 0.0f;
    }

    if (distance > 0.25f) {
        const float dirX = toX / distance;
        const float dirZ = toZ / distance;
        const float desiredHeading = std::atan2(dirX, dirZ);
        dog_.heading += wrapAngle(desiredHeading - dog_.heading) * (1.0f - std::exp(-10.0f * dt));
        dog_.position.x += dirX * dog_.speed * dt;
        dog_.position.z += dirZ * dog_.speed * dt;
    } else {
        // Waiting: keep looking at the hiker.
        const float desiredHeading = std::atan2(player_.position.x - dog_.position.x,
                                                player_.position.z - dog_.position.z);
        dog_.heading += wrapAngle(desiredHeading - dog_.heading) * (1.0f - std::exp(-4.0f * dt));
    }

    // Never stand inside the hiker.
    const float gapX = dog_.position.x - player_.position.x;
    const float gapZ = dog_.position.z - player_.position.z;
    const float gap = std::hypot(gapX, gapZ);
    constexpr float kMinGap = 0.85f;
    if (gap > 1e-4f && gap < kMinGap) {
        dog_.position.x = player_.position.x + gapX / gap * kMinGap;
        dog_.position.z = player_.position.z + gapZ / gap * kMinGap;
    }

    resolveCollisions(dog_.position, kDogRadius);
    dog_.position.x = std::clamp(dog_.position.x, -kMapHalf + 2.0f, kMapHalf - 2.0f);
    dog_.position.z = std::clamp(dog_.position.z, -kMapHalf + 2.0f, kMapHalf - 2.0f);
    dog_.position.y = 0.0f;

    if (dog_.speed > 0.1f) {
        dog_.phase += dog_.speed * dt * kDogStrideRate;
    } else {
        const float nearest = std::round(dog_.phase / PI) * PI;
        dog_.phase += (nearest - dog_.phase) * (1.0f - std::exp(-6.0f * dt));
    }

    dogTailPhase_ += dt * (5.0f + dog_.speed * 2.5f);
}

void ThirdPersonSimulation::updateCamera(float dt) {
    const Vector3 desiredTarget = {player_.position.x, player_.position.y + kViewHeight, player_.position.z};
    cameraTarget_ = Vector3Lerp(cameraTarget_, desiredTarget, 1.0f - std::exp(-9.0f * dt));

    // Gently swing back behind the hiker while walking.
    if (!orbiting_ && player_.speed > 0.4f) {
        cameraYaw_ += wrapAngle(player_.heading - cameraYaw_) * (1.0f - std::exp(-2.5f * dt));
    }

    const float horizontal = cameraDistance_ * std::cos(cameraPitch_ * DEG2RAD);
    camera_.position = {
            cameraTarget_.x - std::sin(cameraYaw_) * horizontal,
            cameraTarget_.y + cameraDistance_ * std::sin(cameraPitch_ * DEG2RAD),
            cameraTarget_.z - std::cos(cameraYaw_) * horizontal,
    };
    camera_.target = cameraTarget_;
    camera_.up = {0.0f, 1.0f, 0.0f};
    camera_.fovy = 50.0f;
    camera_.projection = CAMERA_PERSPECTIVE;
}

void ThirdPersonSimulation::resolveCollisions(Vector3& position, float radius) const {
    for (int pass = 0; pass < 2; ++pass) {
        for (const Obstacle& obstacle : obstacles_) {
            const float dx = position.x - obstacle.base.x;
            const float dz = position.z - obstacle.base.z;
            const float minDistance = radius + obstacle.radius;
            const float distanceSq = dx * dx + dz * dz;
            if (distanceSq >= minDistance * minDistance || distanceSq < 1e-8f) {
                continue;
            }
            const float distance = std::sqrt(distanceSq);
            const float push = minDistance - distance;
            position.x += dx / distance * push;
            position.z += dz / distance * push;
        }
    }
}

void ThirdPersonSimulation::drawGround() const {
    DrawPlane({0.0f, 0.0f, 0.0f}, {kMapHalf * 2.0f, kMapHalf * 2.0f}, kGrass);

    // Dirt trail: a wide worn edge with a lighter band on top.
    constexpr float kEdgeY = 0.012f;
    constexpr float kPathY = 0.020f;

    for (std::size_t i = 0; i + 1 < trail_.size(); ++i) {
        const Vector2 a = trail_[i];
        const Vector2 b = trail_[i + 1];
        float dx = b.x - a.x;
        float dz = b.y - a.y;
        const float length = std::hypot(dx, dz);
        if (length < 1e-4f) {
            continue;
        }
        dx /= length;
        dz /= length;

        const Vector2 start = {a.x - dx * kTrailHalfWidth, a.y - dz * kTrailHalfWidth};
        const Vector2 end = {b.x + dx * kTrailHalfWidth, b.y + dz * kTrailHalfWidth};

        auto band = [&](float halfWidth, float y, Color color) {
            const Vector3 p0 = {start.x - dz * halfWidth, y, start.y + dx * halfWidth};
            const Vector3 p1 = {start.x + dz * halfWidth, y, start.y - dx * halfWidth};
            const Vector3 p2 = {end.x + dz * halfWidth, y, end.y - dx * halfWidth};
            const Vector3 p3 = {end.x - dz * halfWidth, y, end.y + dx * halfWidth};
            DrawTriangle3D(p0, p2, p1, color);
            DrawTriangle3D(p0, p3, p2, color);
        };

        band(kTrailHalfWidth + 0.30f, kEdgeY, kDirtEdge);
        band(kTrailHalfWidth, kPathY, kDirt);
    }
}

void ThirdPersonSimulation::drawTree(const Obstacle& tree) const {
    const Vector3 base = tree.base;
    drawShadow(base, tree.radius * 2.2f, 0.20f);

    const float trunkHeight = tree.height * 0.50f;
    DrawCylinderEx({base.x, 0.0f, base.z}, {base.x, trunkHeight, base.z},
                   tree.radius, tree.radius * 0.72f, 8, tree.color);

    if (tree.conifer) {
        const float crownBase = trunkHeight * 0.80f;
        const float crownHeight = tree.height - crownBase;
        const float radius = tree.height * 0.16f;

        DrawCylinder({base.x, crownBase, base.z}, 0.0f, radius, crownHeight * 0.62f, 8, tree.accent);
        DrawCylinder({base.x, crownBase + crownHeight * 0.30f, base.z},
                     0.0f, radius * 0.76f, crownHeight * 0.58f, 8, Fade(tree.accent, 0.94f));
        DrawCylinder({base.x, crownBase + crownHeight * 0.58f, base.z},
                     0.0f, radius * 0.50f, crownHeight * 0.52f, 8, tree.accent);
    } else {
        const float crownY = trunkHeight + tree.height * 0.20f;
        const float radius = tree.height * 0.26f;

        DrawSphereEx({base.x, crownY, base.z}, radius, 7, 8, tree.accent);
        DrawSphereEx({base.x + radius * 0.6f, crownY - radius * 0.25f, base.z + radius * 0.2f},
                     radius * 0.66f, 6, 7, Fade(tree.accent, 0.93f));
        DrawSphereEx({base.x - radius * 0.55f, crownY - radius * 0.18f, base.z - radius * 0.35f},
                     radius * 0.60f, 6, 7, Fade(tree.accent, 0.88f));
        DrawSphereEx({base.x, crownY + radius * 0.5f, base.z - radius * 0.2f},
                     radius * 0.55f, 6, 7, Fade(tree.accent, 0.97f));
    }
}

void ThirdPersonSimulation::drawObstacles() const {
    for (const Bush& bush : bushes_) {
        drawShadow(bush.base, bush.radius * 1.2f, 0.14f);
        DrawSphereEx({bush.base.x, bush.radius * 0.55f, bush.base.z}, bush.radius, 6, 7, bush.color);
        DrawSphereEx({bush.base.x + bush.radius * 0.5f, bush.radius * 0.42f, bush.base.z - bush.radius * 0.3f},
                     bush.radius * 0.64f, 5, 6, Fade(bush.color, 0.92f));
    }

    for (const Obstacle& obstacle : obstacles_) {
        switch (obstacle.kind) {
            case ObstacleKind::Trunk:
                drawTree(obstacle);
                break;

            case ObstacleKind::Rock: {
                drawShadow(obstacle.base, obstacle.radius * 1.15f, 0.22f);
                DrawSphereEx({obstacle.base.x, obstacle.height * 0.45f, obstacle.base.z},
                             obstacle.radius, 7, 8, obstacle.color);
                DrawSphereEx({obstacle.base.x + obstacle.radius * 0.55f, obstacle.height * 0.30f,
                              obstacle.base.z + obstacle.radius * 0.25f},
                             obstacle.radius * 0.6f, 6, 7, Fade(obstacle.color, 0.94f));
                DrawSphereEx({obstacle.base.x - obstacle.radius * 0.5f, obstacle.height * 0.26f,
                              obstacle.base.z - obstacle.radius * 0.3f},
                             obstacle.radius * 0.5f, 6, 7, Fade(obstacle.color, 0.88f));
                break;
            }

            case ObstacleKind::Stump: {
                drawShadow(obstacle.base, obstacle.radius * 1.1f, 0.20f);
                DrawCylinder({obstacle.base.x, 0.0f, obstacle.base.z},
                             obstacle.radius, obstacle.radius * 1.15f, obstacle.height, 9, obstacle.color);
                DrawCylinder({obstacle.base.x, obstacle.height - 0.02f, obstacle.base.z},
                             obstacle.radius * 0.98f, obstacle.radius, 0.06f, 9, obstacle.accent);
                break;
            }

            case ObstacleKind::Lamp: {
                drawShadow(obstacle.base, 0.3f, 0.18f);

                // Warm pool of light on the ground.
                DrawCylinder({obstacle.base.x, 0.028f, obstacle.base.z},
                             3.6f, 3.6f, 0.010f, 24, Fade(obstacle.accent, 0.06f));
                DrawCylinder({obstacle.base.x, 0.032f, obstacle.base.z},
                             2.2f, 2.2f, 0.010f, 24, Fade(obstacle.accent, 0.12f));

                DrawCylinder({obstacle.base.x, 0.0f, obstacle.base.z},
                             0.07f, 0.10f, obstacle.height, 7, obstacle.color);
                DrawCube({obstacle.base.x, obstacle.height + 0.14f, obstacle.base.z},
                         0.28f, 0.30f, 0.28f, obstacle.accent);
                DrawSphereEx({obstacle.base.x, obstacle.height + 0.14f, obstacle.base.z},
                             0.30f, 5, 6, Fade(obstacle.accent, 0.35f));
                DrawCylinder({obstacle.base.x, obstacle.height + 0.29f, obstacle.base.z},
                             0.0f, 0.22f, 0.12f, 7, obstacle.color);
                break;
            }
        }
    }
}

void ThirdPersonSimulation::drawHuman() const {
    const Character& c = player_;
    const Color skin = {236, 192, 152, 255};
    const Color shirt = {84, 160, 172, 255};
    const Color pants = {70, 80, 106, 255};
    const Color boots = {58, 50, 44, 255};
    const Color hair = {78, 56, 42, 255};
    const Color pack = {204, 136, 78, 255};

    const float speedFactor = std::clamp(c.speed / 2.6f, 0.0f, 1.0f);
    const float swing = std::sin(c.phase) * 0.55f * speedFactor;
    const float bounce = std::fabs(std::sin(c.phase)) * 0.035f * speedFactor;

    drawShadow(c.position, 0.42f, 0.25f);

    constexpr float kLegLength = 0.85f;
    for (int side = -1; side <= 1; side += 2) {
        const float angle = side < 0 ? swing : -swing;
        const float x = 0.12f * static_cast<float>(side);
        const Vector3 hip = localToWorld(c.position, c.heading, {x, kLegLength, 0.0f});
        const Vector3 foot = localToWorld(c.position, c.heading,
                                          {x, kLegLength - std::cos(angle) * kLegLength,
                                           std::sin(angle) * kLegLength});
        DrawCylinderEx(hip, foot, 0.085f, 0.065f, 7, pants);

        const Vector3 toe = localToWorld(c.position, c.heading,
                                         {x, 0.045f, std::sin(angle) * kLegLength + 0.10f});
        DrawCylinderEx(foot, toe, 0.075f, 0.060f, 6, boots);
    }

    drawOrientedCube(localToWorld(c.position, c.heading, {0.0f, 1.16f + bounce, 0.0f}),
                     {0.42f, 0.60f, 0.26f}, c.heading, shirt);
    drawOrientedCube(localToWorld(c.position, c.heading, {0.0f, 1.18f + bounce, -0.20f}),
                     {0.30f, 0.38f, 0.16f}, c.heading, pack);

    const Vector3 neck = localToWorld(c.position, c.heading, {0.0f, 1.48f + bounce, 0.0f});
    const Vector3 neckTop = localToWorld(c.position, c.heading, {0.0f, 1.53f + bounce, 0.0f});
    DrawCylinderEx(neck, neckTop, 0.075f, 0.070f, 6, skin);

    DrawSphereEx(localToWorld(c.position, c.heading, {0.0f, 1.63f + bounce, 0.015f}),
                 0.150f, 8, 9, skin);
    DrawSphereEx(localToWorld(c.position, c.heading, {0.0f, 1.67f + bounce, -0.020f}),
                 0.152f, 7, 8, hair);

    constexpr float kArmLength = 0.52f;
    for (int side = -1; side <= 1; side += 2) {
        const float angle = side < 0 ? -swing : swing;
        const float x = 0.24f * static_cast<float>(side);
        const Vector3 shoulder = localToWorld(c.position, c.heading, {x, 1.36f + bounce, 0.0f});
        const Vector3 hand = localToWorld(c.position, c.heading,
                                          {x, 1.36f - std::cos(angle) * kArmLength + bounce,
                                           std::sin(angle) * kArmLength});
        DrawCylinderEx(shoulder, hand, 0.070f, 0.055f, 6, shirt);
        DrawSphereEx(hand, 0.060f, 5, 6, skin);
    }
}

void ThirdPersonSimulation::drawDog() const {
    const Character& d = dog_;
    const Color fur = {188, 138, 86, 255};
    const Color furDark = {154, 108, 66, 255};
    const Color furLight = {224, 194, 148, 255};
    const Color dark = {38, 30, 28, 255};

    const float speedFactor = std::clamp(d.speed / 2.0f, 0.0f, 1.0f);
    const float swing = std::sin(d.phase) * 0.6f * speedFactor;
    const float bounce = std::fabs(std::sin(d.phase * 2.0f)) * 0.02f * speedFactor;

    drawShadow(d.position, 0.38f, 0.22f);

    auto dogPoint = [&](float x, float y, float z) {
        return localToWorld(d.position, d.heading, {x, y + bounce, z});
    };

    // Legs: diagonal pairs share a phase (trot gait).
    constexpr float kLegLength = 0.30f;
    const float legX[4] = {-0.11f, 0.11f, -0.11f, 0.11f};
    const float legZ[4] = {0.24f, 0.24f, -0.24f, -0.24f};
    for (int i = 0; i < 4; ++i) {
        const float angle = ((i == 0 || i == 3) ? swing : -swing) * 0.8f;
        const Vector3 hip = dogPoint(legX[i], 0.32f, legZ[i]);
        const Vector3 paw = dogPoint(legX[i], 0.32f - std::cos(angle) * kLegLength,
                                     legZ[i] + std::sin(angle) * 0.20f);
        DrawCylinderEx(hip, paw, 0.055f, 0.045f, 6, fur);
    }

    drawOrientedCube(dogPoint(0.0f, 0.44f, 0.0f), {0.34f, 0.30f, 0.72f}, d.heading, fur);
    drawOrientedCube(dogPoint(0.0f, 0.47f, 0.26f), {0.32f, 0.30f, 0.24f}, d.heading, furDark);
    drawOrientedCube(dogPoint(0.0f, 0.42f, -0.34f), {0.28f, 0.26f, 0.18f}, d.heading, fur);

    DrawCylinderEx(dogPoint(0.0f, 0.56f, 0.30f), dogPoint(0.0f, 0.68f, 0.44f),
                   0.110f, 0.090f, 6, furDark);
    drawOrientedCube(dogPoint(0.0f, 0.72f, 0.50f), {0.26f, 0.24f, 0.26f}, d.heading, fur);
    drawOrientedCube(dogPoint(0.0f, 0.66f, 0.66f), {0.15f, 0.13f, 0.20f}, d.heading, furLight);
    DrawSphereEx(dogPoint(0.0f, 0.68f, 0.77f), 0.045f, 5, 6, dark);

    for (int side = -1; side <= 1; side += 2) {
        drawOrientedCube(dogPoint(0.10f * static_cast<float>(side), 0.84f, 0.44f),
                         {0.06f, 0.17f, 0.10f}, d.heading, furDark);
        DrawSphereEx(dogPoint(0.075f * static_cast<float>(side), 0.75f, 0.62f),
                     0.022f, 4, 5, dark);
    }

    const float wag = std::sin(dogTailPhase_) * 0.35f;
    const Vector3 tailBase = dogPoint(0.0f, 0.50f, -0.40f);
    const Vector3 tailMid = dogPoint(std::sin(wag) * 0.10f, 0.58f, -0.52f);
    const Vector3 tailTip = dogPoint(std::sin(wag) * 0.26f, 0.66f, -0.60f);
    DrawCylinderEx(tailBase, tailMid, 0.050f, 0.040f, 6, furDark);
    DrawCylinderEx(tailMid, tailTip, 0.040f, 0.025f, 6, furLight);
}

void ThirdPersonSimulation::draw() {
    ClearBackground(kSky);

    BeginMode3D(camera_);
    drawGround();
    drawObstacles();
    drawDog();
    drawHuman();
    EndMode3D();

    // Night grade: gentle overall dim plus a soft edge vignette.
    const int screenWidth = GetScreenWidth();
    const int screenHeight = GetScreenHeight();
    DrawRectangle(0, 0, screenWidth, screenHeight, Fade(BLACK, 0.12f));

    const int edgeX = screenWidth / 5;
    const int edgeY = screenHeight / 5;
    DrawRectangleGradientV(0, 0, screenWidth, edgeY, Fade(BLACK, 0.50f), BLANK);
    DrawRectangleGradientV(0, screenHeight - edgeY, screenWidth, edgeY, BLANK, Fade(BLACK, 0.50f));
    DrawRectangleGradientH(0, 0, edgeX, screenHeight, Fade(BLACK, 0.38f), BLANK);
    DrawRectangleGradientH(screenWidth - edgeX, 0, edgeX, screenHeight, BLANK, Fade(BLACK, 0.38f));

    DrawText("WASD / Arrows: walk | Shift: run | Right-drag: orbit | Wheel: zoom", 12, 10, 20, RAYWHITE);
    DrawText("R: reset | SPACE: pause | TAB: switch", 12, 34, 20, LIGHTGRAY);
    DrawText(TextFormat("Dog: %s", dog_.speed > 0.2f ? "trotting along" : "waiting"),
             12, 58, 20, Fade(RAYWHITE, 0.9f));
}
