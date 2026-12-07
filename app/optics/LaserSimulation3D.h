#pragma once

#include "app/Simulation.h"
#include "app/three_d/OrbitCamera.h"

#include "raylib.h"

#include <cstdint>
#include <vector>

// 3D mirror & laser free-play with refracting lenses.
//
// The emitter fires a bundle of parallel rays. Mirrors reflect the rays and
// lenses refract them with the thin-lens approximation, so convex lenses
// converge the bundle and concave lenses spread it. Lenses can also scatter
// light with a Lambertian diffuse model.
class LaserSimulation3D : public Simulation {
public:
    struct Mirror3D {
        Vector3 center{};
        float halfWidth = 1.2f;
        float halfHeight = 0.8f;
        float yaw = 0.0f;
        float pitch = 0.0f;

        Vector3 right() const;
        Vector3 up() const;
        Vector3 normal() const;
    };

    struct Lens3D {
        Vector3 center{};
        float radius = 1.2f;
        float yaw = 0.0f;
        float pitch = 0.0f;
        float focalLength = 2.5f; // positive = convex, negative = concave
        bool lambertian = false;

        Vector3 right() const;
        Vector3 up() const;
        Vector3 normal() const;
    };

    struct BeamSegment {
        Vector3 a{};
        Vector3 b{};
    };

    LaserSimulation3D();

    const char* name() const override { return "Mirror & Laser 3D"; }
    void reset() override;
    void handleInput() override;
    void update(float dt) override;
    void draw() override;

private:
    enum class DragMode { None, MoveMirror, MoveLens, Focal };

    void traceScene();
    void traceRay(Vector3 position, Vector3 direction, int bounces, int& budget, uint32_t& rng);
    void updateHover(const Ray& ray);

    void drawMirror(const Mirror3D& mirror) const;
    void drawLens(const Lens3D& lens) const;
    void drawBeam() const;

    static bool rayMirror(const Mirror3D& mirror, Vector3 origin, Vector3 direction, float& t);
    static bool rayLens(const Lens3D& lens, Vector3 origin, Vector3 direction, float& t);
    static bool raySphere(Vector3 origin, Vector3 direction, Vector3 center, float radius, float& t);
    static bool rayPlaneY(const Ray& ray, float planeY, Vector3& hit);
    static bool closestPointOnAxis(const Ray& ray, Vector3 axisCenter, Vector3 axisDirection,
                                   float& axisDistance);
    static Vector3 lensFocalPoint(const Lens3D& lens, bool positiveSide);

    OrbitCamera camera_;
    Vector3 emitter_{};
    Vector3 launchDirection_{1.0f, 0.0f, 0.0f};
    std::vector<Mirror3D> mirrors_;
    std::vector<Lens3D> lenses_;
    std::vector<BeamSegment> beamSegments_;
    bool laserOn_ = true;

    DragMode dragMode_ = DragMode::None;
    int dragIndex_ = -1;
    Vector3 grabOffset_{};

    int hoveredMirror_ = -1;
    int hoveredLens_ = -1;
    int hoveredFocalLens_ = -1;
    int selectedLens_ = -1;
};
