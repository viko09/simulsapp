cmake_minimum_required(VERSION 4.1)
project(lunaticgames LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

include(FetchContent)

set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(BUILD_GAMES OFF CACHE BOOL "" FORCE)
FetchContent_Declare(
        raylib
        GIT_REPOSITORY https://github.com/raysan5/raylib.git
        GIT_TAG 5.5
        GIT_SHALLOW TRUE
)
FetchContent_MakeAvailable(raylib)

add_executable(lunaticgames
        main.cpp
        app/SimulationFactory.cpp
        app/three_d/OrbitCamera.cpp
        app/water/WaterSimulation.cpp
        app/water/WaterSimulation3D.cpp
        app/optics/LaserSimulation.cpp
        app/optics/LaserSimulation3D.cpp
        app/thirdpersonview/ThirdPersonSimulation.cpp
)

target_include_directories(lunaticgames PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(lunaticgames PRIVATE raylib)
