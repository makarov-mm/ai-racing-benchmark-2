# Solaris Corsa

**Solaris Corsa** is a self-contained Windows x64 3D racing game written from scratch in C++23 and the official Vulkan 1.3 C API, with zero third-party libraries (including header-only libraries), zero external assets, and offline reproducible procedural generation.

Set on the 2.73 km **Costa Solare** Mediterranean coastal mountain circuit in late-afternoon sunlight, the default experience is a **four-car, two-lap race** featuring four procedurally sculpted vehicles with distinct silhouettes, physics-driven AI opponents across three skill tiers, a shared continuous wet-asphalt water-depth field with progressive hydroplaning and three-layer wheel spray, and **hardware Vulkan ray-traced reflections** paired with a complete multi-pass raster fallback. The original solo **Time Trial** mode remains available via `--time-trial` with separate saved records.

---

## System Requirements

- **OS:** Windows 11 x64
- **GPU:** Vulkan 1.3-capable GPU and driver
  - *Hardware RT Reflections (`--rt auto` / `--rt on`):* GPU/driver supporting `VK_KHR_acceleration_structure`, `VK_KHR_ray_query`, `VK_KHR_deferred_host_operations`, and `VK_KHR_buffer_device_address`
  - *Raster Fallback (`--rt off` or unsupported GPU):* Standard Vulkan 1.3 device (no RT extensions or RT shader binaries required)
- **Build Toolchain (to compile from source):**
  - Visual Studio 2026 (`v145`, tested on VS `18.13.2`, MSVC `19.52.37032 for x64`)
  - LunarG Vulkan SDK (`1.4.350.0` with `glslc.exe`)
- **Runtime:** Release build in `bin/x64/Release/` is completely self-contained and requires only Windows and a Vulkan driver (no Vulkan SDK or validation layers needed at runtime). The game runs fully offline and silent.

---

## Build, Test, and Launch Commands

Run all commands from the project root:

```bat
build.bat Release
build.bat Debug
tests.bat
run.bat
run.bat --time-trial
run.bat --rt off
run.bat --rt on
run.bat --benchmark --race --rt off --seed 42
run.bat --benchmark --race --rt on --seed 42
```

### Supported CLI Flags

| Flag | Description |
| --- | --- |
| *(default)* | Launches the 4-car, 2-lap race with `--rt auto` |
| `--time-trial` | Launches solo 2-lap Time Trial mode (separate record file `records_timetrial.dat`) |
| `--rt auto` | Enables hardware Vulkan ray-query reflections when supported; otherwise falls back cleanly to raster |
| `--rt on` | Requests hardware ray-query reflections; if unsupported, launches in raster fallback with an explicit English status/warning |
| `--rt off` | Forces raster fallback without requesting RT device extensions, loading RT shaders, or allocating RT resources |
| `--simulate-no-rt` | Simulates missing hardware RT capability to test fallback behavior on RT-capable GPUs |
| `--benchmark [--race]` | Runs a repeatable 60-second uncapped race benchmark (3 s warm-up excluded) and exports CSV + summary |
| `--seed <N>` | Deterministic seed for AI line variation and race simulation (default `42`) |
| `--width <W> --height <H>` | Initial window client dimensions (default `1920x1080`) |
| `--duration <S>` | Benchmark measurement duration in seconds (default `60`) |

---

## Controls

All driving keys bind to physical Win32 scan codes (layout-independent) and support simultaneous throttle, steering, and handbrake inputs.

| Key | Action |
| --- | --- |
| `W` | Throttle (brakes first when reversing) |
| `S` | Brake while moving forward; hold briefly at rest to engage Reverse |
| `A` / `D` | Front wheel steering (speed-sensitive angle limit & self-centering) |
| `Space` | Rear-axle handbrake (initiates controllable drift; countersteer to catch) |
| `C` | Toggle Chase Camera / Hood Camera |
| `R` | Legal track recovery behind last safe gate (zeroes velocity, adds `+3.0 s` penalty) |
| `Enter` | Start new race / confirm menu item |
| `Esc` | Open Pause Menu (Resume, Restart, Graphics / RT Status, Quit) |
| `F3` | Toggle Diagnostics & Telemetry overlay (FPS, GPU, RT status/timings, per-wheel water depth `mm`, loads, slip, suspension) |
| `F5` | Cycle Cascaded Shadow Map resolution (`2048` / `1536` / `1024`) |
| `F6` | Cycle Raster Cubemap reflection update budget (`1` / `2` / `6` faces/frame in raster mode) |

Losing window focus automatically pauses active gameplay and clears held keys; paused time never counts toward lap or race timers.

---

## Vehicles and AI Driving Profiles

The staggered two-column starting grid places **P1 Yellow**, **P2 Green**, **P3 Blue**, and **P4 Player** behind the start line with suspension settled and all vehicles restrained during the `3-2-1-GO` countdown.

| Grid | Driver / Tier | Vehicle | Silhouette & Finish | Dimensions (`L × W × H`, WB) |
| --- | --- | --- | --- | --- |
| P4 | Player | **Solara GT-8** | Balanced RWD sports coupe, pedestal GT wing, quad exhaust, 10-spoke Y rims, glossy deep crimson red (`SOL-26G`) | `4.50 × 1.92 × 1.29 m`, WB `2.66 m` |
| P3 | Blue / Expert | **Apex V10 MR** | Low wide cab-forward mid-engine sports car, side intakes, rear engine louvres, slim horizontal tail bar, 6-fin dark diffuser, forged 5-spoke gunmetal rims, metallic cobalt blue (`APX-01B`) | `4.48 × 2.02 × 1.17 m`, WB `2.64 m` |
| P2 | Green / Intermediate | **Verdant GT-S** | Long-hood grand tourer fastback, set-back tapered roof, paired round quad tail lamps, silver 16-spoke rims, metallic emerald green (`VRD-02G`) | `4.66 × 1.90 × 1.32 m`, WB `2.76 m` |
| P1 | Yellow / Rookie | **Volta RS-H** | Compact tall upright hot hatchback, short rear overhang, roof spoiler, tall vertical tail lamps, 6-spoke rally rims, bright racing yellow (`VLT-03Y`) | `4.12 × 1.84 × 1.44 m`, WB `2.54 m` |

All three AI opponents drive through the **exact same 120 Hz rigid-body vehicle physics, tire friction ellipse, shared water-depth field, barrier solver, oriented car-to-car contact solver, and checkpoint/penalty rules** as the player, using only legal analog steering/throttle/brake controls. There is no rubber-banding, hidden grip, or transform teleportation.

### AI Skill Configuration (`src/game/AiConfig.h`)

| Parameter | Blue (Expert) | Green (Intermediate) | Yellow (Rookie) |
| --- | ---: | ---: | ---: |
| Corner speed fraction of physics limit | `0.97` | `0.91` | `0.84` |
| Extra braking margin at 100 km/h | `2.0 m` | `7.0 m` | `14.0 m` |
| Strategic decision latency | `0.10 s` | `0.20 s` | `0.32 s` |
| Seeded slow lateral line variation | `0.08 m` | `0.20 m` | `0.38 m` |
| Puddle avoidance preference | `0.90` | `0.55` | `0.20` |
| Wet corner caution multiplier | `0.96` | `0.88` | `0.80` |
| Straight-line throttle commitment | `1.00` | `0.92` | `0.81` |
| Corner apex commitment | `0.92` | `0.58` | `0.22` |

Each AI plans a smooth outside-apex-outside minimum-curvature racing line around the closed track, computes backward braking and forward acceleration speed profiles respecting local water depth, evaluates inside/outside passing corridors around moving or stationary cars, maintains side-by-side clearance, executes responsive emergency avoidance across all skill tiers, and uses bounded stuck recovery (controlled reversing first, then a traffic-checked legal reset behind the last valid gate with a `+3.0 s` penalty).

---

## Physics & Tuning Architecture

All physics parameters live in `src/physics/VehicleParams.h` (strictly SI units: meters, seconds, kilograms, radians, Newtons):

- **Integration:** Fixed `1/120 s` (`120 Hz`) timestep with clamped accumulator and render pose interpolation. Independent seeded RNG streams separate driving/AI determinism from visual particle effects.
- **Chassis & Suspension:** ~1450 kg rigid body (matched slightly per archetype) with 3D inertia tensor, 4 independent double-wishbone struts with spring/damper/bump-stop/anti-roll bars, natural weight transfer under pitch/roll, and spatial-grid raycast against the unified road/terrain triangle mesh.
- **Tires & Drivetrain:** Combined-slip Pacejka-inspired force curves bounded by a friction ellipse, rear-wheel-drive 6-speed + Reverse automatic gearbox with rev limiter, open/limited-slip rear torque split, brake bias, rolling resistance, and aerodynamic drag/downforce.
- **Calibration on Flat Dry Strip:** `0–100 km/h` in `6.11 s`, `100–0 km/h` braking in `42.37 m`, top speed `246.1 km/h`.
- **Car-to-Car & Barrier Contacts:** Two-pass oriented 2D OBB SAT solver with 1D clipped face-to-face overlap midpoint contact points, equal-and-opposite normal/Coulomb-friction impulses including yaw torque, low restitution, swept sub-step anti-tunneling, and post-contact barrier re-enforcement.

---

## Shared Water-Depth Field, Wet Physics & Wheel Spray

A single deterministic continuous water-depth field (`Track::evalWaterAt`, baked to a `1024×64` RGBA8 LUT for GPU shading) is shared identically by rendering, tire contact physics, AI line planning, and wheel spray emission.

### Seven Wet Zones Per Lap (2,732.3 m Circuit)

| # | Zone Name | Distance from Start `s` (m) | Placement & Lateral Center | Peak Depth (mm) | Dry Line Preserved |
| --- | --- | --- | --- | ---: | --- |
| 1 | Post-Start Shallow Film | `125 – 185 m` | Right lane (`+2.2 m`) | `4.4 mm` | Left lane dry |
| 2 | Straight Split-Grip Pair | `285 – 376 m` | Staggered left (`-2.4 m`) then right (`+2.5 m`) | `7.6 / 8.6 mm` | Center/opposite dry |
| 3 | Pine Canyon Apex Pool | `825 – 900 m` | Shaded left apex (`-2.0 m`) | `10.6 mm` | Outer right line dry |
| 4 | S-Bend Exit Film | `1095 – 1160 m` | Right corner exit (`+2.0 m`) | `5.0 mm` | Left lane dry |
| 5 | Gallery Wall Seepage | `1350 – 1455 m` | Shaded cliffside wall inside gallery (`-1.7 m`) | `9.8 mm` | Right lane dry |
| 6 | Hairpin Braking Zone Pool | `~1840 – 1945 m` | Partially wet braking approach past 150/100m boards (`+1.9 m`) | `11.4 mm` | Left braking line dry |
| 7 | Ridge Climb Exit Patch | `2315 – 2400 m` | Shaded climb exit (`-1.8 m`) | `5.8 mm` | Right lane dry |

- **Wet Tire Physics:** Smooth depth- and speed-dependent longitudinal/lateral grip reduction, quadratic hydrodynamic water-displacement drag (creating natural yaw torque on one-sided split-grip puddles), progressive partial hydroplaning, and gradual tire drying upon exiting water (`60 m` recovery) leaving short fading dark wet tire tracks on dry asphalt.
- **3-Layer Wheel Spray & Wake Rings:** Loaded tires displacing water emit (1) a low outward fan of crisp droplets, (2) a rearward breaking water sheet, (3) fine lingering translucent wake mist, plus subtle expanding ground-aligned water ripple wake rings. Spray supports reverse travel, stops immediately when dry/stationary/airborne, suppresses conflicting dry tire smoke on wet contacts, and stays safely bounded within a 3,600-particle pool across all 4 cars simultaneously.

---

## Hybrid Vulkan 1.3 Renderer (Hardware RT + Complete Raster Fallback)

- **Shared Pipeline:** Reverse-Z HDR rasterization (`R16G16B16A16_SFLOAT` + `D32_SFLOAT`), GGX metallic/roughness PBR with clearcoat, 3-cascade texel-snapped PCF shadow maps, procedural Rayleigh/Mie sky & clouds, GPU-only auto-exposure and depth-probed lens flare, 5-mip dual-filter bloom, ACES filmic tonemapping, FXAA, and crisp post-tonemap Vulkan SDF HUD.
- **Hardware Ray-Traced Reflections (`--rt auto` / `--rt on`):**
  - Uses Vulkan inline ray queries (`VK_KHR_acceleration_structure`, `VK_KHR_ray_query`, `VK_KHR_deferred_host_operations`, `VK_KHR_buffer_device_address`).
  - Builds immutable static world BLAS + shared instanced vegetation/boulder prototype BLASes + 4 dynamic car chassis BLASes + 4 car wheel BLASes once at startup; updates only dynamic car/wheel transforms and live taillight/reverse emissive metadata in per-frame double-buffered TLASes (`2,111` total instances, `20` dynamic).
  - Main MRT pass omits raster specular IBL on RT-reflective surfaces (paint, glass, alloy wheels, calipers, guardrails, wet asphalt) to guarantee zero double-counting.
  - Half-resolution `rt_reflect.comp` (`960×540` at 1080p) traces single-bounce rays with scale-aware bias, alpha-tested foliage intersection, BDA vertex/index shading, live brake/head/arch/gallery light emission, and procedural sky on miss; full-resolution `rt_composite.comp` applies depth/normal/category edge-stopping bilateral reconstruction and composites into HDR color before the depth-tested particle overlay pass.
  - GPU timestamps expose exact AS update and RT reflection timings in F3 and benchmark logs.
- **Complete Raster Fallback (`--rt off` or unsupported GPU):**
  - Strict separation: never requests RT device extensions/features, never loads RT `.spv` shaders, and never allocates AS or RT buffers.
  - Renders a live prefiltered dynamic environment cubemap (excluding player car, including rival cars) plus a clipped mirrored `640×360` planar reflection pass (including all 4 cars) for the nearest visible wet zone.

---

## Project Layout

```text
SolarisCorsa.sln              Visual Studio 2026 solution (x64 Debug & Release)
SolarisCorsa.vcxproj          Main Vulkan game project
SolarisCorsaTests.vcxproj     Headless physics, AI, water, and policy test suite
build.bat / run.bat / tests.bat
src/
  core/        Math.h, Types.h, PathUtil.h/.cpp
  track/       Track.h/.cpp (closed spline, surface zones, 7-zone shared water field, collision grid)
  physics/     VehicleParams.h, VehiclePhysics.h/.cpp (120 Hz rigid body, wet tires, OBB SAT contacts)
  game/        AiConfig.h, AiDriver.h/.cpp, RaceManager.h/.cpp, Camera.h/.cpp
  assets/      ProceduralTextures.h/.cpp, CarMeshGenerator.h/.cpp (4 cars), WorldMeshGenerator.h/.cpp
  effects/     EffectsSystem.h/.cpp (4-car skidmarks, wet tracks, wispy smoke, 3-layer spray, wake rings)
  render/      RtPolicy.h, VulkanContext.h/.cpp, RtReflections.h/.cpp, HudBuilder.h/.cpp, Renderer.h/.cpp
  platform/    Win32App.h/.cpp
  main.cpp     CLI flags, 4-car race / time trial loop, benchmark harness, capture modes
shaders/       23 GLSL shaders compiled to SPIR-V (--target-env=vulkan1.3)
tests/         TestsMain.cpp (35 automated headless checks)
ROUND2.md      Reference critique, changes, measured test & benchmark tables, captures
```

---

## Known Limitations

- Single circuit (**Costa Solare**) and fixed late-afternoon lighting (by design; no weather system, audio, or multiplayer).
- RT reflections are single-bounce at half internal resolution (`960×540` at 1080p) without temporal reprojection; very fine sub-pixel specular glints on curved body panels can show slight half-res stepping on close static inspection, while edge-stopping bilateral filtering eliminates haloing and temporal ghosting completely.
- In Raster Fallback mode, the dynamic cubemap probe is centered on the player vehicle (`excludeCarIndex = 0`), so rival cars reflect the player-centered environment probe rather than independent per-rival cubemaps, whereas Hardware RT traces true per-pixel parallax reflections for every car simultaneously.
- Direct-hit shading inside `rt_reflect.comp` uses analytic sun/gallery/emissive lighting rather than cascaded shadow map lookups inside the bounce ray; gallery enclosure shading is approximated smoothly from gallery lamp proximity.
