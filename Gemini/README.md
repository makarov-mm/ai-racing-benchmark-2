# Costa Veloce — 4-Car Coastal Racing on C++23 & Hybrid Vulkan 1.3 Ray Tracing

**Costa Veloce** is a standalone 3D motorsport racing game for Windows x64 built from scratch in modern C++ (`/std:c++latest`, `/permissive-`, `/utf-8`, `/W4`) and the official **Vulkan 1.3 C API** with optional **inline hardware ray tracing** (`VK_KHR_acceleration_structure` + `VK_KHR_ray_query`) and a complete raster reflection fallback. Every mesh, vehicle silhouette, texture, mipmap chain, vector font glyph, physics solver, AI racing line planner, acceleration structure, and post-tonemap HUD widget is generated procedurally in source code with zero third-party engines, frameworks, or external asset files.

---

## 1. Key Features

- **Default 4-Car, 2-Lap Coastal Mountain Race & Solo `--time-trial` Mode**
  - Race from P4 on a staggered two-column starting grid (`P1 Yellow`, `P2 Green`, `P3 Blue`, `P4 Player`) on **Passo del Mare** — a closed `2,439.2 m` Mediterranean coastal circuit (`10.0–11.6 m` road width, `48.2 m` vertical elevation range, `395 m` seafront straight, sweeping coastal curve, S-bends, uphill climb with `150 m / 100 m / 50 m` braking boards, tight hairpin, and rock-cut covered gallery).
  - Separate persistent record files for 4-car race (`race_records.dat`) and solo time trial (`records.dat`).
  - Ordered 3D checkpoint gates per car with sub-step crossing time interpolation, live road position (`POS 1/4..4/4`), nearby ahead/behind gaps, ranking-change explanations, 4 distinct minimap markers, and a live post-finish classification table (`POS, DRIVER / CAR, BEST LAP, TOTAL, PENALTY, GAP`) with a 30-second finish window (`DNF` thereafter) and immediate `Enter` restart.
- **Four Distinct Grayscale-Recognizable Vehicle Archetypes**
  - **Player (`P4`) — `Aurelia V6RS`** (`CV-26RS`): Glossy crimson front-mid sports coupe (`4.52 m × 1.90 m × 1.29 m`, `2.65 m` wheelbase), pedestal rear wing, full-width horizontal LED tail bar, 10-spoke twin-5 alloy rims.
  - **Blue (`P3`, Expert AI) — `Tempesta MR-X`** (`MR-01EX`): Low wide cobalt-blue mid-engine wedge (`4.44 m × 1.98 m × 1.15 m`, `2.62 m` wheelbase), short nose, side intakes, slatted engine deck louvers, 6-strake diffuser, Y-spoke gunmetal rims.
  - **Green (`P2`, Intermediate AI) — `Maranello GT4`** (`GT-02EM`): Long-hood emerald-green fastback GT (`4.66 m × 1.88 m × 1.31 m`, `2.72 m` wheelbase), tapered cabin, integrated Kamm ducktail, 4 paired circular tail lamps, 14-spoke silver touring wheels.
  - **Yellow (`P1`, Rookie AI) — `Fulmine RS3`** (`RS-03YL`): Compact upright racing-yellow hot hatchback (`4.12 m × 1.83 m × 1.44 m`, `2.54 m` wheelbase), steep rear hatch, twin-element roof wing, vertical C-pillar tail lamps, 6-spoke rally wheels.
- **120 Hz Rigid-Body Physics, Physics-Driven AI & Oriented 3D Car-to-Car Collisions**
  - All 4 cars run the exact same `1/120 s` fixed-step SI simulation (`1,450 kg`, raycast spring/damper/anti-roll suspension, Pacejka-style combined-slip friction ellipse, rotational wheel inertia, 6-speed automatic + reverse gearbox, RWD limited-slip differential).
  - Closed-loop `2.0 m` distance-indexed AI racing line planner accounting for road width, curvature, slope, banking, standing-water pool avoidance, and downstream wet-tire drying distance, with documented skill separation (`Blue < Green < Yellow`), traffic prediction, inside/outside overtaking, stalled-car avoidance, and reverse-first stuck recovery.
  - Oriented 3D OBB Separating-Axis-Theorem (SAT) car-to-car solver with equal and opposite linear + yaw impulses, friction, low restitution, swept mid-step anti-tunneling, and barrier-pinch safety.
- **Shared Standing-Water Field, Progressive Partial Hydroplaning & 3-Layer Wheel Spray**
  - Single shared `0–12 mm` water-depth field across 7 named wet zones (8 off-center/camber-aligned basins leaving drier corridors, dry stretches between zones, zero water on steep walls/slopes) sampled identically by PBR/RT shaders, tire contacts, AI planner, spray emitter, and `F3` per-wheel diagnostics (`mm`).
  - Continuous wet grip reduction, quadratic water displacement drag, high-speed partial hydroplaning, split-grip yaw moments, gradual wet-tire drying tracks (`~45 m`) on dry asphalt, 3-layer translucent wheel spray (lateral droplet fan, rearward sheet, fine wake mist), and horizontal expanding water disturbance wake rings.
- **Hybrid Vulkan 1.3 Hardware Ray Tracing + Complete Raster Fallback**
  - `--rt auto` (default), `--rt on`, and `--rt off` (plus live `F6` and Pause/Graphics Menu switching).
  - Hardware RT mode uses `VK_KHR_acceleration_structure` + `VK_KHR_ray_query` with immutable static BLASes, dynamic per-frame TLAS updates, half-resolution (`960×540` at `1080p`) single-bounce inline ray-query reflections (`rt_reflections.comp`) for vehicle paint/clearcoat, cabin glass, and standing water, and full-resolution depth/normal-aware bilateral + virtual-point temporal reconstruction (`rt_reconstruct.comp`) with moving-car anti-ghosting and energy-conserving specular splitting.
  - Forced `--rt off` skips all RT extensions, RT shader binaries, acceleration structures, and RT commands, falling back to a parallax-corrected 6-mip GGX car reflection cubemap (including rival cars, excluding owner car & HUD) and coplanar-grouped clipped planar puddle reflections (including all 4 cars).

---

## 2. System & Toolchain Requirements

- **OS**: Windows 11 x64 (or Windows 10 x64 21H2+)
- **Compiler & IDE**: Visual Studio 2026 (`v145` toolset, tested on Visual Studio `18.13` / MSVC `19.52.37032`) with *Desktop development with C++*
  - Flags: `/std:c++latest /permissive- /utf-8 /W4` (`NOGDI`)
- **Vulkan SDK**: Vulkan SDK `1.3.268+` (tested on `C:\VulkanSDK\1.4.350.0` with `glslc.exe --target-env=vulkan1.3` and `VK_LAYER_KHRONOS_validation`)
- **GPU**: Any Vulkan 1.3 capable GPU (`VK_KHR_acceleration_structure` + `VK_KHR_ray_query` used automatically when supported; older Vulkan 1.3 GPUs run cleanly on the raster reflection path)
- **Runtime Distribution**: `bin\x64\Release\CostaVeloce.exe` + `bin\x64\Release\shaders\*.spv` runs standalone on Windows with a compatible Vulkan driver (no Vulkan SDK or validation layers required at runtime)

---

## 3. Build, Test, Run & Benchmark Commands

Run all commands from the project root (`c:\AiBenchmark\Gemini`):

```bat
REM 1. Clean compilation of all 25 GLSL shaders to SPIR-V + C++ solution (x64)
build.bat Release
build.bat Debug

REM 2. Run headless physics, water, collision, AI skill & 4-car race test suite (no window/GPU required)
tests.bat

REM 3. Launch default 4-car, 2-lap race (auto-enables Hardware RT when supported)
run.bat

REM 4. Launch solo 2-lap Time Trial mode (uses separate records.dat)
run.bat --time-trial

REM 5. Launch with explicit Ray Tracing mode selection
run.bat --rt off
run.bat --rt on
run.bat --rt auto

REM 6. Run 60-second uncapped 4-car race benchmarks (>3 s warmup excluded, separate CSVs)
run.bat --benchmark --race --rt off --seed 42
run.bat --benchmark --race --rt on --seed 42
```

Additional diagnostic/verification flags supported by `CostaVeloce.exe`:
- `--seed <N>` — Sets deterministic AI driving seed (default `42`).
- `--res <WxH>` — Sets initial client resolution (default `1920x1080`, e.g. `--res 1280x720`).
- `--simulate-no-rt` — Simulates a GPU without KHR ray-tracing support to verify clean raster fallback and UI notice even when combined with `--rt on`.

---

## 4. Controls

All driving controls bind to **physical PS/2 Set-1 hardware scan codes**, working identically across keyboard layouts (`QWERTY`, `AZERTY`, `QWERTZ`, etc.) and supporting simultaneous throttle + steering + handbrake chords:

| Key | Action |
|---|---|
| `W` | Throttle (when reversing, smoothly brakes to a stop first) |
| `S` | Service brakes while moving forward; engages Reverse (`R`) after stopping and holding briefly |
| `A` / `D` | Progressive speed-limited front steering with self-aligning return & rapid counter-steer |
| `Space` | Rear-axle mechanical handbrake (initiates drift while keeping front steering authority) |
| `R` | Safe track recovery behind last valid progress point (traffic-checked, clears velocities, adds `+3.0 s` penalty) |
| `C` | Switch camera between **Chase** view and **Hood** view |
| `Enter` | Immediate race restart (works during gameplay and immediately on the finish classification table) |
| `Esc` | Open / close Pause & Graphics Menu (`Resume`, `Restart`, `Ray Tracing: AUTO/ON/OFF`, `Quit`) |
| `F3` | Toggle real-time Physics, Per-Wheel Water/Load/Slip & Ray-Tracing GPU Diagnostics overlay |
| `F4` | Toggle cascaded sun shadow map resolution (`2048×2048` / `1024×1024`) |
| `F5` | Cycle dynamic car cubemap probe budget (`1` / `2` / `6` faces per frame) |
| `F6` | Cycle Ray Tracing mode live (`AUTO` -> `ON` -> `OFF`) without affecting physics or standings |

Losing window focus (`Alt+Tab` or minimize) automatically pauses the session and clears held keys; paused time never counts toward lap or race clocks.

---

## 5. Project Structure & Coordinate Conventions

- **Coordinate System & Units**: Right-handed world and vehicle coordinates (`+X` right, `+Y` up, `-Z` forward), column-major `4×4` matrices (`v' = M * v`), Vulkan clip space with `Y`-flip in perspective projection and `[0, 1]` depth range. All internal physics uses SI units (`m`, `s`, `kg`, `rad`, `N`, `N·m`).
- **Directory Layout**:
  - `CostaVeloce.sln`, `CostaVeloceCore.vcxproj`, `CostaVeloce.vcxproj`, `CostaVeloceTests.vcxproj` — Visual Studio 2026 x64 solution (`Core` static library shared identically between game and headless tests).
  - `src/core/Math.h` — Custom `Vec2/3/4`, `Mat3/4`, `Quat`, `AABB`, `Frustum`, `DeterministicRng` (PCG32), ray-triangle & OBB helpers.
  - `src/core/VehicleConfig.h` — Single centralized configuration header for vehicle dynamics, 4 car archetypes, surface friction, standing-water/hydroplaning parameters, and 3 AI skill profiles.
  - `src/core/Track.h/.cpp` — Closed-loop arc-length resampled spline, road/curb/barrier/gallery mesh & spatial collision grid, shared `evaluateRoadWaterDepthMm` field, staggered 4-car grid slots, and Mediterranean foliage/terrain/sea builders.
  - `src/core/CarMesh.h/.cpp` — Cross-section lofted procedural mesh builder for all 4 distinct car silhouettes, interiors, wheelwells, flush lighting, spoke wheels, and non-rotating brake calipers.
  - `src/core/VehiclePhysics.h/.cpp` — `120 Hz` 4-wheel rigid-body vehicle dynamics, wet grip & partial hydroplaning, swept barrier collisions, and oriented 3D OBB SAT car-to-car contact solver.
  - `src/core/AiDriver.h/.cpp` — Closed-loop distance-indexed `RacingLinePlanner` and `AiDriverController` (`Blue`, `Green`, `Yellow` profiles, traffic passing, reverse-first recovery).
  - `src/core/RaceSession.h/.cpp` — Unified 4-car race & solo time-trial session state machine, sub-step gate timing, standings, gaps, ranking-change explanations, 30 s `DNF` grace timer, and record I/O.
  - `src/core/Camera.h/.cpp` — Damped spring chase & hood cameras with drift velocity blending, wall raycast & rival-OBB occlusion pull-in.
  - `src/core/EffectsSystem.h/.cpp` — 4-car projected tire skid ribbons, fading wet-tire drying trails, 3-layer translucent water spray, water wake rings, compact tire smoke, dust, and collision sparks.
  - `src/render/` — `VulkanContext` (Vulkan 1.3 + optional KHR RT probing), `VulkanRenderer` (CSM shadows, cubemap + planar raster reflections, BLAS/TLAS & inline ray-query RT reflections, auto-exposure/flare, bloom, filmic tonemap, PNG capture, and English HUD), `ProceduralTextures`, `VectorFont`.
  - `shaders/` — 25 GLSL shaders compiled to Vulkan 1.3 SPIR-V (`common.glsl`, `scene_body.glsl`, `scene.*`, `scene_refl.frag`, `rt_reflections.comp`, `rt_reconstruct.comp`, `shadow.*`, `sky*`, `sea*`, `decal.*`, `particle.*`, `cubemap_prefilter.comp`, `auto_exposure_flare.comp`, `bloom.comp`, `postprocess.*`, `ui.*`).
  - `src/tests/tests_main.cpp` — 40-check headless verification suite.

---

## 6. Verified Physics, AI & Graphics Benchmark Summary

Measured on **`NVIDIA GeForce RTX 4060 Laptop GPU`** (`Driver 616.64.0`, `8 GB` VRAM, Windows 11 x64, MSVC `19.52.37032`, `1920×1080`, `4x MSAA`, `2048` CSM shadows):

- **Dry Straight-Line Calibration**: `0–100 km/h` in **`6.09 s`**, `100–0 km/h` braking in **`37.61 m`**, top speed **`252.5 km/h`**.
- **Wet Braking Progression (`80–0 km/h`)**: Dry = **`24.31 m`** < Damp film = **`30.78 m`** < Standing pool (`8.5 mm`) = **`37.02 m`**.
- **Clear-Air AI Flying-Lap Separation (5 Paired Seeds, Identical Vehicle)**: `Blue (Expert)` = **`73.42 s`** < `Green (Intermediate)` = **`77.01 s`** < `Yellow (Rookie)` = **`83.15 s`** (`0/5` failures across all profiles).
- **Multi-Car Race Reliability**: `5/5` seeded 4-car 2-lap races finished all `4/4` cars with `49` clean overtakes and `0` resets; `3/3` AI rivals cleanly bypassed a stalled player car parked mid-track across 2 laps.
- **60-Second Uncapped 4-Car Race Graphics Benchmarks (`--seed 42`, `3.50 s` Warmup Excluded)**:
  - **`--rt off` (Raster Probe + Planar)**: **`483.93 FPS`** avg (`2.067 ms` median, `2.763 ms` P99, `29,036` frames, `521.6 MB` VRAM).
  - **`--rt on` (Hardware KHR Ray Query, `960×540` internal + full-res temporal upsample)**: **`452.82 FPS`** avg (`2.205 ms` median, `2.882 ms` P99, `27,170` frames, `0.150 ms` TLAS build + `0.087 ms` RT reflection/reconstruction GPU time, `622.8 MB` VRAM).

See [ROUND2.md](ROUND2.md) for the complete Round 1 visual reference critique, before/after comparisons, water-zone map, AI tuning tables, ray-tracing architecture, and full verification report.

---

## 7. Known Limitations

- Audio, network multiplayer, dynamic weather transitions, and mechanical deformation damage are intentionally omitted per specification scope.
- Hardware ray tracing traces single-bounce inline ray-query reflections at half screen resolution (`960×540` at `1080p`) with full-resolution bilateral/temporal reconstruction; translucent spray particles are composited after opaque/glass reflection shading rather than traced inside the BVH.
- Launching with `--rt off` intentionally skips enabling KHR ray-tracing device extensions at `VkDevice` creation time; enabling hardware ray tracing after a forced `--rt off` launch requires restarting without `--rt off` (whereas launching with `--rt auto` or `--rt on` allows live runtime toggling between Hardware RT and Raster via `F6` or the Pause Menu).
