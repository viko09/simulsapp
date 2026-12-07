#pragma once

#include "app/Simulation.h"
#include "app/three_d/OrbitCamera.h"

#include <vector>

// 3D water surface: a damped 2D heightfield rendered as a triangle mesh.
// Left-drag disturbs the surface, right-drag orbits, wheel zooms.
class WaterSimulation3D : public Simulation {
public:
    struct Config {
        int gridSize = 80;
        float worldSize = 10.0f;
        float stiffness = 18.0f;
        float damping = 0.997f;
        float maxVelocity = 3.0f;
    };

    WaterSimulation3D();

    const char* name() const override { return "Water 3D"; }
    void reset() override;
    void handleInput() override;
    void update(float dt) override;
    void draw() override;

private:
    int index(int x, int z) const;
    void disturbBrush(float worldX, float worldZ, float impulse);

    Config config_;
    std::vector<float> heights_;
    std::vector<float> velocities_;
    std::vector<float> nextVelocities_;
    OrbitCamera camera_;
};
