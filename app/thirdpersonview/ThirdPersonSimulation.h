#pragma once

#include "app/Simulation.h"

#include "raylib.h"

#include <vector>

// Third-person forest walk: you steer a hiker while their dog trots along a
// woodland trail. Movement is camera-relative, the chase camera orbits with the
// right mouse button and zooms with the wheel. Trees, rocks, stumps and lamps
// block the way; bushes are decoration only.
class ThirdPersonSimulation : public Simulation {
public:
    ThirdPersonSimulation();

    const char* name() const override { return "Third Person"; }
    void reset() override;
    void handleInput() override;
    void update(float dt) override;
    void draw() override;

private:
    enum class ObstacleKind { Trunk, Rock, Stump, Lamp };

    struct Obstacle {
        Vector3 base{};
        float radius = 0.4f;
        float height = 3.0f;
        Color color{};
        Color accent{};
        ObstacleKind kind = ObstacleKind::Trunk;
        bool conifer = true;
    };

    struct Bush {
        Vector3 base{};
        float radius = 0.3f;
        Color color{};
    };

    struct Character {
        Vector3 position{};
        float heading = 0.0f; // radians, 0 faces +Z
        float speed = 0.0f;   // horizontal units per second
        float phase = 0.0f;   // walk-cycle phase in radians
    };

    void buildMap();
    void updatePlayer(float dt);
    void updateDog(float dt);
    void updateCamera(float dt);
    void resolveCollisions(Vector3& position, float radius) const;
    float distanceToTrail(float x, float z) const;

    void drawGround() const;
    void drawObstacles() const;
    void drawTree(const Obstacle& tree) const;
    void drawHuman() const;
    void drawDog() const;

    std::vector<Vector2> trail_;
    std::vector<Obstacle> obstacles_;
    std::vector<Bush> bushes_;

    Character player_;
    Character dog_;
    float dogTailPhase_ = 0.0f;

    Camera3D camera_{};
    Vector3 cameraTarget_{};
    float cameraYaw_ = 0.0f;
    float cameraPitch_ = 24.0f;
    float cameraDistance_ = 7.5f;

    Vector2 moveAxis_{};
    bool running_ = false;
    bool orbiting_ = false;
};
