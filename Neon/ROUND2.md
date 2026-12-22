# Solaris Corsa — Round 2 Report

**Entry Identity:** `Neon` = **Solaris Corsa** (Costa Solare coastal mountain circuit, player coupe *Solara GT-8*)  
**Platform & Verified Toolchain:**
- OS: Windows 11 Pro x64 (Build `26300`)
- IDE / Compiler: Visual Studio 2026 (`18.13.2`, Platform Toolset `v145`), MSVC `19.52.37032 for x64` (`/std:c++latest /permissive- /utf-8 /W4`)
- Vulkan SDK: `1.4.350.0` (`glslc.exe --target-env=vulkan1.3`, `VK_LAYER_KHRONOS_validation`)
- GPU / CPU: **NVIDIA GeForce RTX 4060 Laptop GPU** (Driver `616.64.0.0`, Vulkan `1.4.351`), AMD Ryzen 9 7940HX

---

## 1. Reference Pack Visual Review & Baseline Critique

All 30 frames across all 5 entries in `References/` (`Astra-01..06`, `Fable-01..06`, `Opus-01..06`, `Carbon-01..06`, `Neon-01..06`) plus `References/Guide.md` were inspected at full resolution before modifying the project. Unmodified Round 1 baseline captures were recorded first into `results/baseline/01_start_grid.png` .. `06_pause_menu.png`.

> **Methodological note (evidence vs. hypotheses):** Still frames show composition, color response, material readability, asset silhouettes, and HUD legibility at a single instant, but cannot establish frame rate, temporal stability, handling feel, or underlying rendering algorithms. Apparent shortcomings noted from stills were re-checked against live captures and source/shader code before making changes.

### Lessons Learned Across All Five Entries

| Entry | Cited Frame(s) | Visible Evidence & Lesson Learned |
| --- | --- | --- |
| **Astra** | `References/Astra-01.jpg`, `References/Astra-06.jpg` | `Astra-01.jpg` preserves a saturated cobalt sky and crisp turquoise sea without horizon whiteout; `Astra-06.jpg` keeps the covered tunnel interior genuinely dark so warm amber overhead lights and broken wet reflections on the road read with strong contrast. Lesson: protect highlight saturation and avoid over-lighting covered galleries. |
| **Fable** | `References/Fable-04.jpg`, `References/Fable-05.jpg` | `Fable-04.jpg` keeps a deep crimson hood rich and saturated under direct sky reflections rather than shifting pink; `Fable-05.jpg` shows fine-scale road aggregate and crisp taillight reflections in dark tunnel puddles. Lesson: remove color-desaturating red paint boosts and keep asphalt micro-grain fine. |
| **Opus** | `References/Opus-05.jpg`, `References/Opus-06.jpg` | `Opus-05.jpg` renders continuous, low-opacity wispy tire smoke rather than discrete opaque circles; conversely, `Opus-06.jpg` illustrates how an unconstrained auto-exposure ceiling can blow a bright tunnel exit to flat white. Lesson: use wispy overlapping smoke sprites and clamp auto-exposure headroom cleanly. |
| **Carbon** | `References/Carbon-01.jpg`, `References/Carbon-05.jpg` | `Carbon-01.jpg` achieves tasteful late-afternoon solar warmth without obscuring the track; `Carbon-05.jpg` serves as a cautionary example where overly dense white tire smoke and uniformly glossy asphalt lanes reduce road readability. Lesson: keep tire smoke translucent and break wet asphalt organically with dry lines. |
| **Neon (Ours)** | `References/Neon-01.jpg`, `References/Neon-04.jpg`, `References/Neon-05.jpg`, `References/Neon-06.jpg` | Confirmed our own Round 1 strengths (grounded stance, strong coastal sightline under the Start Arch, crisp HUD layout) alongside concrete visual flaws verified in our unmodified `results/baseline/` captures below. |

### Four Concrete Verified Shortcomings in Round 1 & Before/After Fixes

1. **Washed-out horizon, salmon-pink tint on red paint, and blue shadow cast** (`References/Neon-01.jpg`, `Neon-04.jpg`; verified in `results/baseline/01_start_grid.png` and `shaders/pbr.frag` / `Renderer.cpp`):
   - *Cause verified in code:* Auto-exposure allowed `key=0.36, maxExp=1.85`, `CarPaint` multiplied bright highlights by `vec3(1.15, 0.85, 0.78)` with high linear base color, and shadow hemisphere ambient applied a strong blue tint `vec3(0.84, 0.90, 1.04)`.
   - *Fix:* Deepened `Solara GT-8` linear base paint to `{0.42, 0.013, 0.016}` with hue-matched flake sparkle, tightened auto-exposure to `{key=0.30, min=0.44, max=1.35}`, deepened cobalt sky gradient with controlled solar glow, and neutralized shadow ambient tint so shaded asphalt and gravel stay natural slate-grey.
   - *Before / After:* `results/baseline/01_start_grid.png` -> `results/round2/01_grid_4cars.png` and `results/round2/05_hood_view.png`.
2. **Discrete opaque "cotton-ball" tire smoke puffs** (`References/Neon-05.jpg`; verified in `results/baseline/02_drift_skids_smoke.png` and `src/effects/EffectsSystem.cpp`):
   - *Cause verified in code:* Low spawn rate combined with high per-particle alpha (`0.42`) and a radial soft-disc texture made separate circular puffs visible during handbrake slides.
   - *Fix:* Replaced the particle atlas with a 512×512 multi-lobe 2×2 sprite sheet (wispy smoke/mist, multi-droplet spray cluster, concentric wake ring, spark core) and switched dry smoke to higher emission rate with low per-particle alpha (`0.08–0.19`) for a continuous wispy trail.
   - *Before / After:* `results/baseline/02_drift_skids_smoke.png` -> `results/round2/07_drift_skids_smoke.png`.
3. **Over-bright whitewashed covered gallery interior and flat umbrella pine canopies** (`References/Neon-06.jpg`; verified in `results/baseline/03_cliff_gallery.png` and `src/assets/WorldMeshGenerator.cpp` / `Renderer.cpp`):
   - *Cause verified in code:* Gallery concrete walls were bright, overhead lamps ran at intensity `26.0` without roof ambient attenuation, and pine canopies used thin discs.
   - *Fix:* Darkened gallery ceiling/wall shading, added roof-occlusion ambient attenuation inside the gallery (`0.26×`), toned sodium overhead lamps to warm amber `16.5` with `24.0` gallery-only headlights (eliminating daylight headlight washout on rivals ahead!), and upgraded Mediterranean pine canopies to 6 dome layers + 6 angled vertical foliage cards.
   - *Before / After:* `results/baseline/03_cliff_gallery.png` -> `results/round2/06_cliff_gallery.png`.
4. **Russian UI/docs, single-car-only gameplay, and wheel-arch liner cap occluding alloy spokes** (verified in `results/baseline/01_start_grid.png`, `06_pause_menu.png`, and initial Round 2 capture pass):
   - *Fix:* Completed 100% English localization across all UI, HUD, menus, diagnostics, procedural textures/plates, logs, tests, scripts, shaders, comments, and docs (zero residual Cyrillic outside `References/` and `Prompt.md`); recessed and uncapped wheel-well liners so all four cars' distinct sculpted alloy spokes, rotors, and brake calipers render cleanly.

---

## 2. Summary of Round 2 Systems Implemented

- **Default 4-Car, 2-Lap Race + Preserved `--time-trial`:** Staggered two-column grid (`P1 Yellow Volta RS-H`, `P2 Green Verdant GT-S`, `P3 Blue Apex V10 MR`, `P4 Player Solara GT-8`), `3-2-1-GO` restraint, independent per-car ordered gate validation with sub-tick crossing interpolation, monotonic progress ranking, live position/gaps/penalties, 4 distinct minimap markers, live Finish Results Table (30 s wait for remaining AI then DNF, penalty rank-change notice, immediate `Enter` restart), and separate record files (`records_race.dat` vs `records_timetrial.dat`).
- **Four Independent Procedural Vehicle Archetypes:** Distinct cross-sectional silhouettes readable in grayscale (`CarMeshGenerator.cpp`), custom glazing, lighting signatures, plates (`SOL-26G`, `APX-01B`, `VRD-02G`, `VLT-03Y`), wheel rim designs (10-spoke Y, forged 5-spoke centerlock, 16-spoke GT, 6-spoke rally), matched physical dimensions/wheelbases/track widths (`VehicleParams::forArchetype`), and rival-aware chase camera anti-clipping (`Camera.cpp`).
- **Skill-Differentiated Physics AI & Oriented Car-to-Car Contacts:** Distance-indexed outside-apex-outside minimum-curvature racing line (DoG lateral solver), water-depth-aware speed profile with backward braking & forward acceleration sweeps, seeded slowly-varying line error, decision latency buffer, traffic corridor evaluation, side-by-side clearance, emergency avoidance (including stalled player), bounded stuck recovery (reverse first, then traffic-checked legal reset + `+3.0 s` penalty + log), and a 2-pass oriented 2D OBB SAT rigid-body contact solver with clipped face-to-face contact midpoint, yaw torque, Coulomb friction, low restitution, and swept anti-tunneling.
- **Shared Continuous Water-Depth Field & 3-Layer Spray:** Seven distinct wet zones per lap (2–12 mm, dry stretches between zones, dry line preserved around deepest pools) baked into a `1024×64` LUT shared by PBR/RT shaders, tire physics, AI, and effects. Progressive grip loss, hydrodynamic drag, partial hydroplaning, split-grip yaw response, gradual tire drying leaving fading wet tracks, 3-layer wheel spray (outward droplet fan, rearward breaking sheet, lingering wake mist), subtle water wake rings, reverse-aware spray direction, dry-smoke suppression on wet contacts, and bounded 3,600-particle pool.
- **Hybrid Vulkan 1.3 Hardware Ray-Traced Reflections + Complete Raster Fallback:**
  - Inline Vulkan ray queries (`VK_KHR_acceleration_structure`, `VK_KHR_ray_query`, `VK_KHR_deferred_host_operations`, `VK_KHR_buffer_device_address`), immutable static world + shared instanced vegetation + 4 dynamic car chassis & wheel BLASes, per-frame double-buffered TLAS (`2,111` instances, `20` dynamic), energy-conserving MRT G-buffer omitting raster specular IBL on RT surfaces, half-res `rt_reflect.comp` (`960×540` at 1080p) with BDA triangle fetch, alpha-tested foliage, live brake/reverse/arch/gallery emission, full-res depth/normal/category bilateral `rt_composite.comp`, and post-RT depth-tested particle overlay.
  - Strict `--rt off` separation: requests only `VK_KHR_SWAPCHAIN_EXTENSION_NAME`, never loads RT `.spv` shaders, allocates zero AS/RT memory, and provides full dynamic cubemap (including rivals) + `640×360` clipped mirrored planar wet reflection (including all 4 cars).
  - Pause -> **Graphics / Ray Tracing Status** submenu and F3 diagnostics display requested mode, effective mode, fallback reason, internal RT resolution, TLAS instance counts, GPU AS/RT timestamps, and per-wheel water depth (`mm`).

---

## 3. Measured Verification Results

### A. Headless Test Suite (`tests.bat` -> `SolarisCorsaTests.exe`) — **35 / 35 PASSED**

| Category | Key Measured Results | Status |
| --- | --- | --- |
| Track & Water Field | Length `2732.3 m`, elevation `8.1–51.0 m` (`42.9 m` span), seam error `0.0004 m`, `tanDot=1.00000`, `7` wet zones, peak `11.5 mm`, `154/200` dry stations | PASS (8/8) |
| Rest & Grid Restraint | Flat rest drift `0.0014 m`; 4-car countdown hold max drift `0.00000 m`, min spacing `8.43 m` | PASS (2/2) |
| Straight-Line Calibration | `0–100 km/h`: `6.11 s` (target 5–7 s); `100–0 km/h`: `42.37 m` (target 35–45 m); top speed: `246.1 km/h` (target 220–260 km/h) | PASS (3/3) |
| Wet Stopping Order (`80–0 km/h`) | `Dry = 28.8 m` < `Damp (1 mm) = 30.9 m` < `Pooled (9.5 mm) = 42.1 m` < `Gravel = 45.5 m` < `Grass = 45.9 m` | PASS |
| Split-Grip Puddle & Spray | Right wheel `10.0 mm` (`1711 N` drag) vs left `0.0 mm` -> `yawRight = 0.179 rad/s`; tire wetness `1.00 -> 0.00` over `60 m` (`368` wet track quads); `fan=548, sheet=416, mist=162, wake=204`; zero dry smoke in wet zone; zero spray stationary/airborne; reverse spray `Vz=+1.68` at `-5.1 m/s`; 4 cars together peak `383/3600` particles | PASS (4/4) |
| Drift & Rigid-Body Contacts | Handbrake lock `skid=1.00`, `peakYaw=1.18 -> recovered 0.33 rad/s`; barrier impact `170.7 -> 157.5 km/h`; rear-end hit `vA=15.9, vB=17.6 m/s, yawB=0.26`; 4-car pileup + wall pinch `136` contact ticks, `0` NaN | PASS (4/4) |
| Gates, Penalties & Time Trial | Sub-tick `t=0.500`, reverse rejection with English notice, pause clock delta `0.000000 s`, reset `+3.00 s` penalty, shortcut rejection, Time Trial single-car mode | PASS (7/7) |
| **AI Solo Skill Benchmark (5 paired seeds, same car)** | **Blue (Expert): `81.79 s`** (`0/5` failures) < **Green (Intermediate): `83.77 s`** (`0/5` failures) < **Yellow (Rookie): `89.96 s`** (`0/5` failures) | PASS |
| **5 Full 4-Car 2-Lap Races** | `5/5` clean finishes (`4/4` cars every race), `38` total passes, `3` light contacts, `0` AI resets, `0` NaN; stalled player passed cleanly by `3/3` AI (`0` contacts); penalty classification verified (`raw=176.95s + 3.0s = 179.95s`, shifted rank `P2 -> P3`) | PASS (3/3) |
| 4-Car FPS Determinism | Identical tick inputs at `30`, `60`, and `144` FPS -> `diff(30v60) = 0.000000`, `diff(60v144) = 0.000000` | PASS |
| RT Policy Unit Tests | All 6 request/capability/simulation combinations verified (`--rt off` requests no RT extensions; unsupported `--rt on` falls back with warning) | PASS |

### B. Vulkan Debug Validation & Mode Isolation (`bin/x64/Debug/SolarisCorsa.exe`)

All Debug runs executed with `VK_LAYER_KHRONOS_validation` active:
- `--rt on --smoke-only`: `RC=0`, **`0` validation errors, `0` warnings** (`vulkan_debug.log` = `0` bytes)
- `--rt auto --smoke-only`: `RC=0`, **`0` validation errors, `0` warnings**
- `--rt off --smoke-only`: `RC=0`, **`0` validation errors, `0` warnings**
- `--rt on --simulate-no-rt --smoke-only`: `RC=0`, **`0` validation errors, `0` warnings** (clean raster fallback with explicit status message)
- `--rt off --smoke-only` with `pbr_rt.frag.spv`, `rt_reflect.comp.spv`, and `rt_composite.comp.spv` removed (tested on both Debug and Release): `RC=0`, proving zero RT shader dependency when RT is off.

### C. 60-Second Native 1920×1080 4-Car Race Benchmarks (Release, Seed `42`)

Both runs executed the exact same deterministic 4-car 120 Hz physics race with all vehicles, wet zones, and 3-layer wheel spray enabled (`3.00 s` warm-up excluded, `60.00 s` measured, `IMMEDIATE` uncapped present mode):

| Metric | `--benchmark --race --rt off --seed 42` | `--benchmark --race --rt on --seed 42` |
| --- | ---: | ---: |
| Active Reflection Path | **RASTER FALLBACK** (Cubemap + 640×360 Planar) | **HARDWARE RT** (Inline Vulkan Ray Queries) |
| Output / Internal RT Resolution | `1920 × 1080` / N/A | `1920 × 1080` / `960 × 540` (half-res) |
| Measured Frames (`60.00 s`) | `19,479` | `19,774` |
| **Average FPS** | **324.64 FPS** | **329.55 FPS** |
| **Average Frame Time** | **3.08 ms** | **3.03 ms** |
| **Median Frame Time** | **3.00 ms** | **2.99 ms** |
| **99th Percentile Frame Time (p99)** | **4.43 ms** (`225.91 FPS`) | **4.32 ms** (`231.52 FPS`) |
| TLAS Instances (Dynamic) | N/A | `2,111` (`20` dynamic) |
| Avg AS Update GPU Time | N/A | `0.16 ms` |
| Avg RT Reflect + Composite GPU Time | N/A | `0.17 ms` |
| Peak Active Particles | `544 / 3,600` | `544 / 3,600` |
| Tracked GPU Memory | `136.72 MB` | `198.27 MB` |
| Validation Errors | `0` | `0` |
| CSV File | `results/round2/benchmark_race_raster_seed42.csv` | `results/round2/benchmark_race_rt_seed42.csv` |

*Why Hardware RT slightly edges out Raster Fallback on RTX 4060:* Hardware RT skips all multi-pass cubemap face rasterization, cubemap mip prefiltering, and mirrored planar scene rasterization, spending only `0.33 ms` combined (`0.16 ms` TLAS build + `0.17 ms` ray-query trace/composite) strictly on glossy car and wet asphalt pixels. Identical `Peak Active Particles = 544` confirms physics and visual simulation invariance across renderers.

---

## 4. Saved Visual Verification Captures (`results/`, gitignored)

### Unmodified Round 1 Baselines (`results/baseline/`)
- `01_start_grid.png`, `02_drift_skids_smoke.png`, `03_cliff_gallery.png`, `04_wet_puddle_f3.png`, `05_hairpin_boards.png`, `06_pause_menu.png`

### Round 2 Native 1920×1080 Captures (`results/round2/`)
- `01_grid_4cars.png` — Staggered 4-car starting grid under Start Arch (also Before/After #1 vs `baseline/01_start_grid.png`)
- `02_close_overtake.png` — Live 4-car close battle through the coastal sweeper
- `03_rival_spray_puddle.png` — Rival ahead kicking up 3-layer wheel spray across a deep puddle
- `04_braking_puddle.png` — Partially wet Marina Hairpin braking zone (`100 m` board + brake lights + RT puddle reflections)
- `05_hood_view.png` — Hood camera view (deep glossy crimson hood with curved RT reflections, rivals ahead)
- `06_cliff_gallery.png` — Dark moody covered cliffside gallery with warm sodium lamps & wet streaks (Before/After #3 vs `baseline/03_cliff_gallery.png`)
- `07_drift_skids_smoke.png` — Live handbrake drift arcs & wispy low-opacity smoke (Before/After #2 vs `baseline/02_drift_skids_smoke.png`)
- `08_f3_diagnostics.png` — F3 Diagnostics over wet puddle (RT status/timings, TLAS instances, per-wheel water depth `mm`)
- `09_pause_graphics_rt.png` — Pause -> Graphics / Ray Tracing Status modal
- `10_finish_table.png` — Live 4-car Race Finish Results Table (`P1 Blue`, `P2 Player`, `P3 Green`, `P4 Yellow`)
- `11_layout_720p.png` — Real `1280×720` resized window verifying clean HUD scaling without clipping
- `matched_rt_on.png` / `matched_rt_off.png` — Identical deterministic state comparing Hardware RT vs Raster Fallback across puddle & glossy car panels
- `matched_puddle_offscreen_rt_on.png` / `matched_puddle_offscreen_rt_off.png` — Identical state demonstrating a bright Yellow car strictly outside the camera frustum reflecting clearly on curved Blue paint and wet asphalt under `--rt on`

---

## 5. Commands Actually Run During Verification

- `build.bat Release` and `build.bat Debug` (0 errors, 0 `/W4` warnings; 23 SPIR-V shaders compiled)
- `tests.bat` (35/35 passed)
- `bin\x64\Debug\SolarisCorsa.exe --rt on|auto|off|--simulate-no-rt --smoke-only` (all `RC=0`, `0` validation errors)
- `bin\x64\Debug\SolarisCorsa.exe --rt off --smoke-only` and `bin\x64\Release\SolarisCorsa.exe --rt off --smoke-only` with RT `.spv` binaries removed (both `RC=0`)
- `bin\x64\Release\SolarisCorsa.exe --time-trial --smoke-only` (`RC=0`)
- `bin\x64\Release\SolarisCorsa.exe --rt on --width 1920 --height 1080 --verify-shots results\round2` (`RC=0`)
- `bin\x64\Release\SolarisCorsa.exe --rt on|off --width 1920 --height 1080 --verify-matched-rt results\round2` (`RC=0`)
- `bin\x64\Release\SolarisCorsa.exe --benchmark --race --rt off --seed 42 --width 1920 --height 1080` (`RC=0`)
- `bin\x64\Release\SolarisCorsa.exe --benchmark --race --rt on --seed 42 --width 1920 --height 1080` (`RC=0`)
- Repo-wide regex scan (`[\u0400-\u04FF]`) confirming **0 residual Cyrillic characters** outside `References/` and `Prompt.md`.

---

## 6. Known Limitations & Unresolved Items

- **Interactive human keyboard playtest:** Because this session ran autonomously, interactive manual driving was exercised via automated deterministic simulation, multi-car AI races, physics calibration tests, and automated visual/lifecycle sweeps (start, drift, wet spray, gallery, pause/graphics menu, resize to 720p, restart, exit) rather than prolonged live manual keyboard play.
- **Single-bounce half-res RT shading:** Reflected hit points shade direct sun/gallery/emissive lighting analytically without nested shadow-map lookups, and half-res `960×540` reflection buffers can show slight edge stepping on distant high-contrast specular rims when stationary.
- **Single-probe raster cubemap:** In `--rt off` mode, rival vehicles share the player-centered dynamic cubemap (while planar wet reflections render all 4 cars with exact mirrored geometry).
- **Isolated max frame spike:** Both 60 s uncapped benchmarks showed one single-frame OS/driver preemption spike (`100–200 ms` max) out of ~19,600 frames while maintaining `2.99–3.00 ms` median and `4.32–4.43 ms` p99 frame times.
