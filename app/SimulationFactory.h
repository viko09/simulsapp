#pragma once

#include "app/Simulation.h"

#include <memory>
#include <string>
#include <vector>

struct SimulationInfo {
    const char* key;   // CLI key, e.g. "water"
    const char* label; // menu label, e.g. "Water"
};

// All simulations available to the launcher, in menu order.
std::vector<SimulationInfo> availableSimulations();

// Creates a simulation by key. Returns nullptr for an unknown key.
std::unique_ptr<Simulation> createSimulation(const std::string& key);
