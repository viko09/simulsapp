\\ Raylib - A simple and easy-to-use library to enjoy videogames programming
#include "raylib.h"
\\ Simulation framework used in game engine development
#include "app/SimulationFactory.h"

\\ Standard library headers
#include <algorithm>
#include <memory>
#include <string>
#include <vector>


namespace {
constexpr int kScreenWidth = 1000;
constexpr int kScreenHeight = 640;
constexpr float kFixedDt = 1.0f / 60.0f;
constexpr float kMaxFrameTime = 0.25f;

std::string chooseSimulation() {
    const std::vector<SimulationInfo> infos = availableSimulations();

    while (!WindowShouldClose()) {
        BeginDrawing();
        ClearBackground({18, 22, 30, 255});
        DrawText("Lunatic Games", 40, 60, 44, RAYWHITE);
        DrawText("Select a simulation:", 40, 140, 24, LIGHTGRAY);

        for (int i = 0; i < static_cast<int>(infos.size()); ++i) {
            DrawText(TextFormat("%d - %s", i + 1, infos[i].label),
                     60, 190 + i * 40, 28, SKYBLUE);
        }

        DrawText("ESC to quit", 40,
                 190 + static_cast<int>(infos.size()) * 40 + 20, 18, GRAY);
        EndDrawing();

        for (int i = 0; i < static_cast<int>(infos.size()); ++i) {
            if (IsKeyPressed(KEY_ONE + i)) {
                return infos[i].key;
            }
        }
    }

    return {};
}

int findSimulationIndex(const std::vector<SimulationInfo>& infos, const std::string& key) {
    for (int i = 0; i < static_cast<int>(infos.size()); ++i) {
        if (key == infos[i].key) {
            return i;
        }
    }
    return -1;
}
} // namespace

int main(int argc, char** argv) {
    InitWindow(kScreenWidth, kScreenHeight, "Lunatic Games");
    SetTargetFPS(60);

    const std::vector<SimulationInfo> infos = availableSimulations();

    std::string key = argc > 1 ? argv[1] : "";
    int index = findSimulationIndex(infos, key);
    if (index < 0) {
        key = chooseSimulation();
        index = findSimulationIndex(infos, key);
    }

    if (index < 0) {
        CloseWindow();
        return 0;
    }

    std::unique_ptr<Simulation> simulation = createSimulation(infos[index].key);
    simulation->reset();
    SetWindowTitle(simulation->name());

    bool paused = false;
    float accumulator = 0.0f;

    while (!WindowShouldClose()) {
        const float frameTime = std::min(GetFrameTime(), kMaxFrameTime);

        if (IsKeyPressed(KEY_R)) {
            simulation->reset();
            accumulator = 0.0f;
        }
        if (IsKeyPressed(KEY_SPACE)) {
            paused = !paused;
        }
        if (IsKeyPressed(KEY_TAB)) {
            index = (index + 1) % static_cast<int>(infos.size());
            simulation = createSimulation(infos[index].key);
            simulation->reset();
            SetWindowTitle(simulation->name());
            accumulator = 0.0f;
            paused = false;
        }

        simulation->handleInput();

        if (!paused) {
            accumulator += frameTime;
            while (accumulator >= kFixedDt) {
                simulation->update(kFixedDt);
                accumulator -= kFixedDt;
            }
        } else {
            accumulator = 0.0f;
        }

        BeginDrawing();
        simulation->draw();
        if (paused) {
            DrawText("PAUSED", GetScreenWidth() - 110, 10, 20, YELLOW);
        }
        EndDrawing();
    }

    CloseWindow();
    return 0;
}
