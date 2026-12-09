#include "app/SimulationFactory.h"

#include "app/optics/LaserSimulation.h"
#include "app/optics/LaserSimulation3D.h"
#include "app/thirdpersonview/ThirdPersonSimulation.h"
#include "app/water/WaterSimulation.h"
#include "app/water/WaterSimulation3D.h"

std::vector<SimulationInfo> availableSimulations() {
    return {
            {"water", "Water"},
            {"water3d", "Water 3D"},
            {"optics", "Mirror & Laser"},
            {"optics3d", "Mirror & Laser 3D"},
            {"thirdperson", "Third Person"},
    };
}

std::unique_ptr<Simulation> createSimulation(const std::string& key) {
    if (key == "water") {
        return std::make_unique<WaterSimulation>();
    }
    if (key == "water3d") {
        return std::make_unique<WaterSimulation3D>();
    }
    if (key == "optics") {
        return std::make_unique<LaserSimulation>();
    }
    if (key == "optics3d") {
        return std::make_unique<LaserSimulation3D>();
    }
    if (key == "thirdperson") {
        return std::make_unique<ThirdPersonSimulation>();
    }
    return nullptr;
}
