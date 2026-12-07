#pragma once

#include "app/Simulation.h"

#include <vector>

// Side-view heightfield water.
//
// Water is a row of columns. heights_[i] is the vertical displacement of the
// column from its rest level (0 = calm, positive = raised, negative = lowered).
// velocities_[i] is the rate of change of that displacement.
class WaterSimulation : public Simulation {
public:
    struct Config {
        int columns = 160;
        float stiffness = 300.0f;   // wave speed squared (1/s^2)
        float damping = 0.995f;     // velocity multiplier per 1/60 s step
        float maxVelocity = 25.0f;  // hard clamp for stability
    };

    WaterSimulation();
    explicit WaterSimulation(Config config);

    void setColumnCount(int columns);

    const char* name() const override { return "Water"; }
    void reset() override;
    void handleInput() override;
    void update(float dt) override;
    void draw() override;

    // Add an instantaneous velocity impulse (positive = up) to one column.
    void disturb(int column, float impulse);

    int columns() const { return static_cast<int>(heights_.size()); }
    float height(int column) const;
    float velocity(int column) const;

private:
    int clampedIndex(int column) const;

    Config config_;
    std::vector<float> heights_;
    std::vector<float> velocities_;
};
