#pragma once

#include "app/Simulation.h"

#include "raylib.h"

#include <vector>

// Top-down mirror & laser free-play.
//
// A fixed emitter shoots a beam to the right. Mirrors reflect the beam, and the
// user can drag them around, rotate them with the mouse wheel or right-drag,
// and toggle the laser with L.
class LaserSimulation : public Simulation {
public:
    struct Mirror {
        Vector2 center{};
        float halfLength = 0.0f;
        float angle = 0.0f; // radians

        Vector2 a() const;
        Vector2 b() const;
    };

    LaserSimulation();

    const char* name() const override { return "Mirror & Laser"; }
    void reset() override;
    void handleInput() override;
    void update(float dt) override;
    void draw() override;

private:
    void traceBeam();
    int mirrorAt(Vector2 point, float radius) const;

    Vector2 emitter_{};
    Vector2 direction_{1.0f, 0.0f};
    std::vector<Mirror> mirrors_;
    std::vector<Vector2> beamPoints_;
    bool laserOn_ = true;

    int draggingMirror_ = -1;
    Vector2 dragOffset_{};
    int rotatingMirror_ = -1;
};
