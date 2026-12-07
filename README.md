# Lunatic Games

A small C++17 / [raylib](https://www.raylib.com/) playground with four interactive simulations:

| Key | Simulation | Description |
|---|---|---|
| `water` | Water (2D) | Side-view heightfield tank with sloshing waves |
| `water3d` | Water 3D | 3D heightfield surface with a ripple brush |
| `optics` | Mirror & Laser | Top-down laser bouncing off rotatable mirrors |
| `optics3d` | Mirror & Laser 3D | 3D mirrors, lenses, a beam bundle and an orbit camera |

All simulations share one launcher, one fixed-timestep loop, and one interface, so new modes can be added without touching `main.cpp`.

---

## Requirements

- CMake 4.1+ (configured in `CMakeLists.txt`)
- A C++17 compiler (tested with Apple clang 17)
- macOS (raylib pulls in Cocoa/OpenGL) or another desktop platform supported by raylib
- Network access on the first configure — raylib 5.5 is fetched with `FetchContent`

## Build

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build -j
```

## Run

```bash
./build/lunaticgames              # launcher menu (1-4)
./build/lunaticgames water
./build/lunaticgames water3d
./build/lunaticgames optics
./build/lunaticgames optics3d
```

The menu accepts `1`–`4`; `ESC` quits.

### Global controls

| Key | Action |
|---|---|
| `TAB` | Switch to the next simulation |
| `R` | Reset the current simulation |
| `SPACE` | Pause / resume |
| `ESC` | Quit |

---

## Project structure

```
CMakeLists.txt
main.cpp                          # window, launcher menu, fixed-step loop
app/
  Simulation.h                    # common simulation interface
  SimulationFactory.h/.cpp        # key -> simulation registry
  three_d/
    OrbitCamera.h/.cpp            # shared spherical orbit camera
  water/
    WaterSimulation.h/.cpp        # 2D water
    WaterSimulation3D.h/.cpp      # 3D water
  optics/
    LaserSimulation.h/.cpp        # 2D mirror & laser
    LaserSimulation3D.h/.cpp      # 3D mirrors, lenses, beam bundle
```

`main.cpp` owns the window and the loop. Each simulation implements:

```cpp
class Simulation {
public:
    virtual const char* name() const = 0;
    virtual void reset() = 0;
    virtual void handleInput() = 0;   // once per rendered frame
    virtual void update(float dt) = 0; // fixed timestep (1/60 s)
    virtual void draw() = 0;          // inside BeginDrawing/EndDrawing
};
```

---

## Water (2D)

`app/water/WaterSimulation.*`

A row of `columns` water columns. Each column stores a vertical displacement from
the rest level (`height`) and its velocity. The update is the discrete 1D wave
equation:

```
acceleration = stiffness * (left + right - 2 * height)
velocity     = (velocity + acceleration * dt) * damping^(dt * 60)
height      += velocity * dt
```

- Edges are clamped (closed tank walls).
- Velocity is clamped for stability.
- The fixed timestep is 1/60 s and `dt` is clamped to 1/30 s.

### Controls

| Input | Action |
|---|---|
| Left-drag | Push the water up/down under the cursor |
| `R` | Calm the surface |

### Tuning

`WaterSimulation::Config`:

| Field | Default | Effect |
|---|---|---|
| `columns` | 160 | Surface resolution |
| `stiffness` | 300 | Wave speed²; higher = faster waves |
| `damping` | 0.995 | Per-step velocity damping; closer to 1 = longer waves |
| `maxVelocity` | 25 | Stability clamp |

---

## Water 3D

`app/water/WaterSimulation3D.*`

An `N×N` heightfield (`gridSize`, default 80) over a `worldSize` square. The same
damped wave equation is applied with the 2D Laplacian:

```
acceleration = stiffness * (left + right + up + down - 4 * height)
```

The explicit scheme is stable when `stiffness * dt² / dx² ≤ 0.5`; the defaults
(`stiffness = 18`, `dt = 1/60`, `dx ≈ 0.127`) are comfortably inside that bound.

Rendering builds the surface as colored triangles with `rlgl` immediate mode,
plus a sparse wire grid and a ground grid. A left-drag casts a screen ray to the
`y = 0` plane, maps it to the grid, and applies a Gaussian velocity brush.

### Controls

| Input | Action |
|---|---|
| Left-drag on the surface | Ripple brush |
| Right-drag | Orbit camera |
| Wheel | Zoom |
| `R` | Reset water and camera |

### Tuning

`WaterSimulation3D::Config`:

| Field | Default | Effect |
|---|---|---|
| `gridSize` | 80 | Mesh resolution (perf vs. detail) |
| `worldSize` | 10 | World-space size of the tank |
| `stiffness` | 18 | Wave speed² (keep within the CFL bound) |
| `damping` | 0.997 | Wave persistence |
| `maxVelocity` | 3 | Stability clamp |

---

## Mirror & Laser (2D)

`app/optics/LaserSimulation.*`

A top-down scene. Mirrors are line segments; the emitter fires a single ray.
The beam is traced against every segment and the nearest hit is chosen:

- Ray–segment test, then
- reflection: `d' = d - 2 (d·n) n`
- up to 32 bounces; the final segment is extended off-screen.

### Controls

| Input | Action |
|---|---|
| Left-drag mirror | Move it |
| Wheel over mirror | Rotate it |
| Right-drag mirror | Rotate it |
| `L` | Laser on/off |
| `R` | Reset layout |

---

## Mirror & Laser 3D

`app/optics/LaserSimulation3D.*`

World layout: **XZ ground plane, Y up**. The emitter shoots a **bundle of 7 parallel
rays** so that lens behavior is visible (a single center ray through a thin lens
would not bend).

### Objects

- **Mirrors** are rectangles with a center, half-width/half-height, yaw and pitch.
- **Lenses** are discs with a radius, yaw/pitch and a signed focal length:
  - `f > 0` = **convex** (converges)
  - `f < 0` = **concave** (diverges)

### Tracing

Each ray is tested against all mirrors and lenses; the nearest hit wins, up to 24
bounces. A global ray budget (512) bounds the work when scattering is enabled.

- **Mirror**: `d' = d - 2 (d·n) n`
- **Thin lens**: split the direction into the lens-normal component and the
  in-plane offset `r = hit - center`:

  ```
  d_out = normalize(d_parallel + d_perp - r / f)
  ```

  which is the 3D vector form of `θ_out = θ_in - r/f`. The lens plane is drawn as
  a translucent disc (cyan = convex, orange = concave).

### Draggable focal distance

Focal markers are drawn at `center ± n·|f|`. **Left-drag a marker** along the
optical axis to change the focal length continuously; crossing the lens flips
convex ↔ concave. The mouse wheel over a lens is a fine-adjust fallback.

### Lambertian scatter

`M` toggles a Lambertian diffuse mode on the selected/hovered lens. Instead of a
single refracted ray, the hit spawns 5 rays sampled with a cosine-weighted
hemisphere around the incoming direction (Lambert's cosine law), producing a
soft diffuse fan. Turning it off restores thin-lens refraction.

### Controls

| Input | Action |
|---|---|
| Left-drag mirror/lens | Move it on its horizontal plane |
| Left-drag focal marker | Change focal length (crossing flips type) |
| Right-drag | Orbit camera |
| Wheel over mirror | Yaw |
| Shift + wheel over mirror | Tilt (pitch) |
| Wheel over lens | Adjust focal length |
| Wheel elsewhere | Zoom |
| `C` | Toggle convex / concave on the hovered/selected lens |
| `M` | Toggle Lambertian scatter on the hovered/selected lens |
| `L` | Laser on/off |
| `R` | Reset layout and camera |

The HUD shows the active lens type, focal length and scatter state.

### Default layout

Emitter `(-9, 0.8, 0)` → mirror 1 at `(2, 0.8, 0)` → mirror 2 at `(2, 0.8, -4)` →
lens at `(5.5, 0.8, -4)` with `f = 2.5`. The bundle converges toward
`(8, 0.8, -4)`.

---

## Shared orbit camera

`app/three_d/OrbitCamera.*` converts spherical coordinates (yaw, pitch, distance)
into a raylib `Camera3D`:

```
horizontal = distance * cos(pitch)
position   = target + (horizontal*sin(yaw), distance*sin(pitch), horizontal*cos(yaw))
```

Pitch is clamped to 5°–85° so the camera never flips under the ground; distance is
clamped to 4–60 units.

---

## Adding a new simulation

1. Create a class implementing `Simulation` (e.g. `app/foo/FooSimulation.h/.cpp`).
2. Add it to `availableSimulations()` and `createSimulation()` in
   `app/SimulationFactory.cpp`.
3. Add the `.cpp` file to the `add_executable` list in `CMakeLists.txt`.
4. Reconfigure and rebuild.

No changes to `main.cpp` are needed — the launcher menu and `TAB` cycle are driven
by the factory list.

---

## Troubleshooting

| Problem | Fix |
|---|---|
| First configure fails downloading raylib | Check network access, or install raylib and switch to `find_package(raylib)` |
| CMake complains about the raylib subproject version | Reconfigure with `-DCMAKE_POLICY_VERSION_MINIMUM=3.5` |
| “OpenGL is deprecated” warning on macOS | Harmless raylib author warning; raylib still builds with OpenGL 3.3 |
| 3D water explodes into NaNs | Lower `stiffness` or `gridSize`, or increase `worldSize` (CFL bound) |
| No beam visible | Press `L` to turn the laser back on |
| Lens seems invisible | Look at the lens plane and its focal markers; convex is cyan, concave orange |

---

## Roadmap ideas

- Mirror/lens selection highlight and delete/duplicate
- Beam intensity falloff and colored light
- Water volume conservation / shallow-water flow
- Save and load simulation layouts
- Headless unit tests for the solvers and ray math
