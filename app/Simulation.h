#pragma once

// Common interface for every simulation in the project.
//
// main.cpp owns the window and the fixed-timestep loop; each simulation only
// implements its own input, physics and rendering.
class Simulation {
public:
    virtual ~Simulation() = default;

    virtual const char* name() const = 0;
    virtual void reset() = 0;

    // Called once per rendered frame (mouse/keyboard state).
    virtual void handleInput() = 0;

    // Called with a fixed timestep for simulation logic.
    virtual void update(float dt) = 0;

    // Called once per rendered frame, inside BeginDrawing/EndDrawing.
    virtual void draw() = 0;
};
