# Costa Veloce — Round 2 Engineering & Visual Critique Report (`ROUND2.md`)

## 1. Round 1 Reference Critique & Fixed Visual Shortcomings

Before modifying the Round 1 source tree, we reviewed `References/Guide.md`, inspected the gameplay frames across all five Round 1 entries (`Astra`, `Fable`, `Opus`, `Carbon` [our Round 1 build], and `Neon`), and captured four unmodified `1920×1080` baseline screenshots (`Results/baseline_01..04.png`).

### 1.1 Comparative Critique of Round 1 Entries

- **Astra** (`References/Astra-01.png`, `References/Astra-02.png`, `References/Astra-06.png`):
  - *What works*: High-contrast sunlight, clean horizon readability, and crisp, uncluttered HUD typography make corner direction immediately legible at speed.
  - *What hurts believability*: Large flat-shaded ground spans and uniform conical pine silhouettes lack micro-scale surface breakup and organic canopy variation, making the roadside feel synthetic.
- **Fable** (`References/Fable-01.png`, `References/Fable-03.png`, `References/Fable-05.png`):
  - *What works*: Warm golden-hour atmospheric scattering, steep coastal cliff framing, and strong road-to-shoulder value separation sell elevation change and Mediterranean mood effectively.
  - *What hurts believability*: Broad bloom halos around bright highlights occasionally soften distant apex curbs and signage contrast when driving toward the sun.
- **Opus** (`References/Opus-01.png`, `References/Opus-02.png`, `References/Opus-05.png`):
  - *What works*: Grounded chase camera framing, dense roadside prop rhythm (guardrail posts, chevrons, braking markers), and balanced instrument cluster hierarchy provide strong speed cues.
  - *What hurts believability*: Dry pavement reads somewhat uniformly across braking zones without localized aggregate wear or gradual wet-to-dry transitions.
- **Neon** (`References/Neon-01.png`, `References/Neon-02.png`, `References/Neon-06.png`):
  - *What works*: Automotive clearcoat specular roll-off across curved fenders, layered coastal sea/mountain depth, and irregular wet-asphalt specular breakup create strong material separation between matte tarmac, liquid water, and painted bodywork.
  - *What hurts believability*: Deep shadow transitions inside enclosed/shaded sections require responsive auto-exposure to preserve dark tire-sidewall and interior detail.
- **Carbon — Our Round 1 Build** (`References/Carbon-01.png` through `References/Carbon-06.png`, matched against `Results/baseline_01..04.png`):
  - *What worked*: Cohesive rear three-quarter proportions on the `Aurelia V6RS`, stable Vulkan 1.3 MSAA + CSM + dynamic cubemap pipeline, and responsive `120 Hz` handling.
  - *Four concrete visual shortcomings verified and fixed in Round 2*:
    1. **Coarse Cobble-Like Asphalt Normal Relief (`Carbon-01.png`, `Carbon-03.png`, `Results/baseline_01_start_and_coast.png` → `Results/after_01_start_and_coast.png`)**: Our `256×256` Round 1 asphalt normal map used low-period noise (`period 8–18`) with strong normal amplification (`3.4×`) and un-gated ridge cracks, making smooth race tarmac look like rough embossed cobblestones. We upgraded the road texture to `512×512` quintic C2-continuous crushed-basalt aggregate (`periods 64–256`, mineral micro-specks, softly gated hairline cracks, `1.35×` normal relief) so dry asphalt reads as fine high-grip motorsport pavement.
    2. **Stacked Geometric Cone Trees & Repetitive Roadside Silhouettes (`Carbon-01.png`, `Carbon-03.png`, `Results/baseline_01_start_and_coast.png`, `Results/baseline_03_hairpin_and_hillside.png` → `Results/after_01_start_and_coast.png`, `Results/after_03_hairpin_and_hillside.png`)**: Round 1 pines were built from 3 stacked frustum cones on straight vertical cylinders. We replaced all four vegetation species with multi-branch Mediterranean umbrella pines (`appendCanopyCluster` branching limbs + organic crown domes), multi-lobe tapered Italian cypresses, coastal scrub clusters, limestone boulders, and terraced coastal villas.
    3. **Full-Width Uniform Wet Patches & Oversized Milky-White Spray Blobs (`Carbon-02.png`, `Results/baseline_02_wet_and_spray.png` → `Results/after_02_wet_and_spray.png`)**: Round 1 wet patches spanned the entire road width uniformly and emitted large `1.65 m` high-opacity billboards that bloomed into white smoke clouds. We replaced this with an 8-basin shared standing-water depth field (`0–12 mm`, leaving drier corridors around deep pools), flattened liquid-meniscus normals (`smoothstep(0.08, 1.25, waterDepthMm)`), a 3-layer small backlit HDR-clamped translucent spray emitter (`0.045–0.44 m` droplets/sheets/mist), and horizontal expanding water wake rings.
    4. **Zenith Cloud Cubic-Grid Banding, Stretched Gallery Ceiling UVs & Hood Headlight Pokethrough (`Carbon-04.png`, `Carbon-05.png`, `Carbon-06.png`, `Results/baseline_03_hairpin_and_hillside.png`, `Results/baseline_04_gallery_interior.png` → `Results/after_03_hairpin_and_hillside.png`, `Results/after_04_gallery_interior.png`, `Results/05_hood_view.png`)**:
       - Replaced cubic Hermite cloud interpolation in `common.glsl` with quintic C2 interpolation (`6f^5 - 15f^4 + 10f^3`) and 5-octave rotated FBM, eliminating diamond grid lines near the zenith.
       - Added transverse concrete ceiling ribs every `8 m`, world-scaled ceiling rock UVs, and a reflective yellow safety wall band inside the covered gallery (`Track.cpp`).
       - Recessed front headlamp housings flush inside the curved front fender contour (`CarMesh.cpp`), eliminating white geometry pokethrough in hood view (`C`).

---

## 2. Four Distinct Vehicles, Staggered Grid & Multi-Car Race Loop

Default launch (`run.bat`) starts a **4-car, 2-lap race** (`SessionMode::Race4Car`), while `run.bat --time-trial` preserves solo 2-lap time trial with independent persistent records (`race_records.dat` vs `records.dat`).

| Grid Slot | Driver / Tier | Model & Plate | Dimensions (`L × W × H`, `WB`) | Distinct Silhouette, Lighting & Wheel Design |
|---|---|---|---|---|
| **P1** (Front Left) | `Yellow (Rookie)` | **Fulmine RS3** (`RS-03YL`) | `4.12 × 1.83 × 1.44 m`, `2.54 m` | Compact upright 3-door hot hatch, steep rear glass, twin-element roof spoiler, vertical C-pillar tail lamps, 6-spoke rally wheels |
| **P2** (Front Right) | `Green (Interm.)` | **Maranello GT4** (`GT-02EM`) | `4.66 × 1.88 × 1.31 m`, `2.72 m` | Long sculpted hood, sweeping fastback cabin, integrated Kamm ducktail, 4 paired circular tail lamps, 14-spoke silver touring wheels |
| **P3** (Row 2 Left) | `Blue (Expert)` | **Tempesta MR-X** (`MR-01EX`) | `4.44 × 1.98 × 1.15 m`, `2.62 m` | Low cab-forward mid-engine wedge, side intakes, slatted engine deck louvers, 6-strake diffuser, Y-spoke gunmetal rims |
| **P4** (Row 2 Right) | `Player` | **Aurelia V6RS** (`CV-26RS`) | `4.52 × 1.90 × 1.29 m`, `2.65 m` | Balanced front-mid sports coupe, muscular haunches, pedestal wing, full-width LED tail bar, 10-spoke twin-5 alloy wheels |

- **Grid Spacing & Pre-Countdown Settling**: Longitudinal spacing between consecutive grid slots is `4.10 m` (`8.20 m` between cars in the same column, exceeding `1 car length + 2 m`), with `±2.15 m` lateral stagger (`4.29 m` center-to-center mirror clearance). Each car runs 80 vertical/angular suspension settling substeps onto the local banked road mesh before countdown (`0.000 m/s` drift, all 4 cars restrained until `GO!`).
- **Ordered 3D Checkpoints & Live Classification**: All 4 cars validate 20 ordered 3D checkpoint gates per lap with linear sub-step crossing time interpolation (`1/120 s` precision), continuous progress ranking, live ahead/behind time gaps, ranking-change explanation banners, and a 30-second post-finish grace window before marking unfinished cars `DNF`.

---

## 3. Physics-Driven AI Architecture, Skill Tuning & Car-to-Car Contact Solver

### 3.1 Racing Line Planner & Documented AI Skill Profiles

All AI competitors use the **exact same `120 Hz` `VehiclePhysics` rigid-body solver, tire curves, gearbox, water field, and barrier collisions** as the player (`VehicleConfig.h`). Skill differences come strictly from driving perception, braking margins, corner-limit utilization, puddle avoidance, and low-frequency seeded lateral wander:

1. **`RacingLinePlanner` (`src/core/AiDriver.cpp`)**: Samples the closed circuit at `2.0 m` arc-length intervals (`1,220` nodes), builds both an outside-apex-outside geometric line (`dryOffsetM`) and a puddle-bypass line (`drierOffsetM`) from `Track::evaluateRoadWaterDepthMm`, computes actual planned path curvature via 3-point Menger curvature, propagates residual wet-tire moisture (`~45 m` exponential decay downstream of puddles), and runs cyclic backward-braking and forward-acceleration passes around the loop.
2. **`AiDriverController`**: Routes perception through a `120 Hz` decision-latency ring buffer, adds smooth dual-sine seeded wander (`DeterministicRng`), scales pure-pursuit lookahead inversely with local curvature (`1.0 + 22.0 * |k|`), applies rear-slip counter-steering, predicts 0.8–2.2 s traffic gaps to commit to clean inside/outside passing corridors (including bypassing a parked player), and executes bounded reverse-first stuck recovery before falling back to a traffic-checked `+3.0 s` penalized reset.

| Skill Parameter | `Blue (Expert)` | `Green (Intermediate)` | `Yellow (Rookie)` |
|---|---|---|---|
| Corner Speed Fraction | `0.97` | `0.91` | `0.84` |
| Extra Braking Margin @ `100 km/h` | `2.0 m` | `7.0 m` | `14.0 m` |
| Decision Latency | `0.10 s` (`12` ticks) | `0.20 s` (`24` ticks) | `0.32 s` (`38` ticks) |
| Typical Lateral Variation | `±0.08 m` | `±0.20 m` | `±0.38 m` |
| Corner Exit Throttle Aggression | `0.98` | `0.90` | `0.80` |
| Standing-Water Avoidance Weight | `0.92` | `0.60` | `0.25` |
| Overtake Commitment Confidence | `0.92` | `0.72` | `0.48` |

### 3.2 Measured Clear-Air AI Skill Separation (5 Paired Seeds, Identical Vehicle)

| AI Profile | Seed `101` Flying Lap | Seed `202` | Seed `303` | Seed `404` | Seed `505` | **Median Flying Lap** | Failures / Resets |
|---|---|---|---|---|---|---|---|
| **Blue (Expert)** | `73.42 s` | `73.42 s` | `73.43 s` | `73.40 s` | `73.43 s` | **`73.42 s`** | `0 / 5` |
| **Green (Intermediate)** | `77.03 s` | `77.01 s` | `76.99 s` | `77.04 s` | `76.98 s` | **`77.01 s`** | `0 / 5` |
| **Yellow (Rookie)** | `83.01 s` | `83.05 s` | `83.15 s` | `83.19 s` | `83.18 s` | **`83.15 s`** | `0 / 5` |

### 3.3 Measured 4-Car Race & Stalled-Player Simulations

- **5 Seeded Full 4-Car, 2-Lap Races (`Seeds 42, 77, 123, 256, 512`)**: **`5 / 5`** completed all **`4 / 4`** cars across 2 full laps with **`49` total overtakes**, **`0` stuck deadlocks**, and **`0` resets** (`Seed 42`: `P1 = 154.16 s`, `P2 = 155.70 s`, `P3 = 161.16 s`, `P4 = 172.81 s`).
- **Stalled-Player Avoidance Test**: With Car 0 parked stationary in the middle of the road at `s = 240 m`, **`3 / 3`** AI opponents cleanly detected, shifted laterally around, and passed the stationary player on both Lap 1 and Lap 2 (`Blue 169.00 s`, `Green 162.75 s`, `Yellow 173.70 s`).
- **3D OBB SAT Car-to-Car Contact Solver**: Verified across side-by-side wheel-rubbing, `160 vs 70 km/h` rear-end braking impact (swept mid-step anti-tunneling, `0` tunneling), and barrier-pinch squeeze tests (`maxOuterLat = 7.62 m < 9.5 m` barrier limit, `0` NaNs).

---

## 4. Shared Water-Depth Field, Grip/Hydroplaning & Wheel Spray

All rendering, physics, AI planning, particle emission, and `F3` telemetry sample the single shared `Track::evaluateRoadWaterDepthMm(s, lateralOffsetM)` field (`0.0–12.0 mm`, stored normalized in road vertex `color.a` for zero-divergence shader access):

| Zone # | Sector Name | Track `s` (`m`) | Basin Lateral Offset (`m`) | Peak Depth (`mm`) | Drier Safe Corridor |
|---|---|---|---|---|---|
| **1** | Coastal Turn 1 Braking Pool | `332 m` | `-1.60 m` (left braking lane) | `9.5 mm` | Right-center (`+1.8 m`) |
| **2** | Seafront Sweeper Apex Basin | `572 m` | `+2.15 m` (inside right camber) | `8.0 mm` | Outside left (`-2.0 m`) |
| **3a / 3b** | Shaded S-Bend Twin Drainage Pools | `828 m` / `884 m` | `-2.10 m` / `+2.05 m` | `10.5 mm` / `9.0 mm` | Alternating opposite lane |
| **4** | Valley Compression Dip | `1,065 m` | `-0.85 m` (low crown hollow) | `7.5 mm` | Outer right (`+2.6 m`) |
| **5** | Uphill Climb Runoff Basin | `1,218 m` | `+2.35 m` (right gutter) | `6.5 mm` | Left-center (`-1.8 m`) |
| **6** | Hairpin Approach Braking Pool | `1,368 m` | `-1.70 m` (left braking zone) | `11.5 mm` | Right entry (`+1.9 m`) |
| **7** | Gallery Exit Apron Seepage | `2,015 m` | `+1.95 m` (rock-wall runoff) | `5.5 mm` | Left lane (`-2.0 m`) |

- **Measured `80–0 km/h` Stopping Distances**:
  - **Dry Asphalt (`0.0 mm`)**: **`24.31 m`**
  - **Damp Film (`0.6 mm`)**: **`30.78 m`** (`+26.6%`)
  - **Standing Water Pool (`8.5 mm`, partial hydroplaning + hydrodynamic drag)**: **`37.02 m`** (`+52.3%`)
- **Asymmetric Split-Grip & Wet-Tire Drying**: Single-side `9 mm` puddle entry at `135 km/h` produces finite pull toward the wet side (`omegaY = -0.0344 rad/s`); split-grip braking produces controllable yaw (`|omegaY| = 0.1672 rad/s`). Exiting a deep pool saturates tire tread (`tireWetness = 0.94`), depositing temporary fading dark wet tracks (`862` quads) across `~45 m` of dry pavement while grip smoothly recovers to `mu = 1.050`.

---

## 5. Hybrid Vulkan 1.3 Hardware Ray Tracing & Raster Fallback

### 5.1 Architecture

- **Capabilities & Mode Selection**: `VulkanContext` probes `VK_KHR_acceleration_structure`, `VK_KHR_ray_query`, `VK_KHR_deferred_host_operations`, and `VkPhysicalDeviceVulkan12Features::bufferDeviceAddress`.
  - `--rt auto` (default): Enables Hardware RT automatically on capable GPUs; falls back silently to raster otherwise.
  - `--rt on`: Enables Hardware RT when supported; if unsupported (or `--simulate-no-rt`), launches cleanly in raster mode with an explicit English HUD/log notice (`Simulated missing RT capabilities`).
  - `--rt off`: Skips all RT device extensions, feature structs, RT shader loads, BLAS/TLAS allocations, and RT dispatches (verified running cleanly with `rt_reflections.comp.spv` and `rt_reconstruct.comp.spv` removed from `bin\x64\Release\shaders\`).
- **BLAS / TLAS Strategy**: All static track sections (`lod0`), start arch/villas, terrain chunks (`lod0`), 4 foliage species (`lod0`), and 4 car archetypes (`bodyOpaque`, `bodyGlass`, `wheelRotating`, `brakeCaliper`) are packed once at startup into unified device-addressable vertex/index buffers and sub-allocated into one 256-byte-aligned device-local BLAS pool (`~62` immutable BLASes). Each frame in flight rebuilds its own dynamic TLAS (`~1,159` active instances including all 4 moving cars' bodies, glass, 16 spinning/steering wheels, 16 non-rotating calipers, static world, and nearby `<= 240 m` instanced trees) in **`0.150 ms`** with zero `vkDeviceWaitIdle` calls.
- **Ray Budget, Hit Shading & Temporal Reconstruction**:
  1. Main MSAA Pass 4 outputs resolved linear HDR (`hdrResolvedImg_`) plus an MSAA-resolved reflection guide (`reflGuideResolvedImg_`, encoding `N_refl * energyConservingWeight` and `roughness`) while subtracting the exact ray-traced Fresnel/clearcoat share from raster `envSpecular` so reflections are never double-counted. Cabin glass writes outer window depth so ray origins reconstruct on the glass surface rather than interior seats.
  2. `shaders/rt_reflections.comp` dispatches at half resolution (`960×540` at `1080p`), picking the highest-weight subpixel in each `2×2` quad so thin puddle rims and window pillars never drop out, tracing single-bounce `rayQueryEXT` rays (`tMax = 280 m`), and shading actual hit triangles (interpolated vertex attributes, procedural textures, 3-cascade sun shadows, 4-car dynamic brake/reverse/headlight emission, point lights, and atmospheric perspective, or full procedural sky on miss).
  3. `shaders/rt_reconstruct.comp` upsamples to native `1920×1080` via a `3×3` plane-distance & normal-weighted bilateral filter (`sigma = 0.82` on mirror water/clearcoat to keep rival silhouettes razor-sharp) + virtual-reflected-point temporal reprojection with `3×3` neighborhood variance clamping and instant history clears on camera cuts (`C`), safe resets (`R`), race restarts (`Enter`), resize, and `F6` RT toggles.
- **Physics & Standings Invariance**: Verified byte-identical 4-car positions, velocities, lap clocks, checkpoint gates, and standings at tick `2,400` (`--seed 42`) between `--rt on` and `--rt off`.

---

## 6. Hardware Details & 60-Second Uncapped 4-Car Race Benchmarks

- **Test System**: Windows 11 x64 · **`NVIDIA GeForce RTX 4060 Laptop GPU`** (`7,956 MB` device-local VRAM, Vulkan `1.4.351`, Driver `616.64.0`) · Visual Studio 2026 (`MSVC 19.52.37032`) · Vulkan SDK `1.4.350.0`.
- **Benchmark Conditions**: `1920×1080`, `VK_PRESENT_MODE_IMMEDIATE_KHR` (uncapped), `4x MSAA`, `2048×2048` 3-cascade shadows, 4 active cars racing through all wet zones, wheel spray, and overtakes (`--benchmark --race --seed 42`), **`3.50 s` warmup excluded**, **`60.00 s` measured duration**.

| Metric | `--rt off` (Raster Probe + Planar) | `--rt on` (Hardware KHR Ray Query) | Delta (`RT On` vs `RT Off`) |
|---|---|---|---|
| Active Reflection Path | `Raster Probe + Planar` | `Hardware KHR Ray Query` | — |
| Internal RT Resolution | `N/A` | `960×540` (+ `1920×1080` upsample) | — |
| Total Measured Frames (`60.00 s`) | `29,036` | `27,170` | `-6.4%` |
| **Average FPS** | **`483.93 FPS`** | **`452.82 FPS`** | **`-6.4%`** (`> 7.5×` 60 FPS target) |
| **Average Frame Time** | `2.066 ms` | `2.208 ms` | `+0.142 ms` |
| **Median Frame Time (P50)** | **`2.067 ms`** (`483.7 FPS`) | **`2.205 ms`** (`453.4 FPS`) | `+0.138 ms` |
| **99th Percentile Frame Time (P99)** | **`2.763 ms`** (`361.9 FPS`) | **`2.882 ms`** (`346.9 FPS`) | `+0.119 ms` |
| Min / Max Frame Time | `0.677 ms` / `3.761 ms` | `1.024 ms` / `3.872 ms` | — |
| GPU AS Update / RT Pass Time | `N/A` | `0.150 ms` TLAS + `0.087 ms` RT (`1,159` inst) | `+0.237 ms` GPU |
| Allocated GPU Memory | `521.6 MB` | `622.8 MB` | `+101.2 MB` |
| Vulkan Validation Errors / Warnings (Debug) | `0` errors / `0` warnings | `0` errors / `0` warnings | Clean |
| Per-Frame CSV Output | `Results/benchmark_race_rt_off.csv` | `Results/benchmark_race_rt_on.csv` | — |

---

## 7. Captured `1920×1080` Evidence in `Results/`

All screenshots in `Results/` are authentic `1920×1080` swapchain captures rendered directly by `CostaVeloce.exe`:

1. **Round 1 Unmodified Baselines vs Round 2 Matched After-Views**:
   - `Results/baseline_01_start_and_coast.png` → `Results/after_01_start_and_coast.png` (fine `512×512` asphalt aggregate, umbrella pines/cypresses, ray-traced start-arch light bars on trunk/roof, English HUD).
   - `Results/baseline_02_wet_and_spray.png` → `Results/after_02_wet_and_spray.png` (off-center localized standing-water basin with dry bypass lane, fine translucent mist spray & concentric water wake ring replacing thick white smoke blobs).
   - `Results/baseline_03_hairpin_and_hillside.png` → `Results/after_03_hairpin_and_hillside.png` (C2 cloud noise eliminating zenith cubic grid lines, hairpin braking puddle reflecting hillside trees & `100 m` board).
   - `Results/baseline_04_gallery_interior.png` → `Results/after_04_gallery_interior.png` (transverse concrete ceiling beams, world-scaled rock UVs, yellow safety wall band, projected headlights).
2. **Round 2 Gameplay & Matched Hardware RT vs Raster Captures**:
   - `Results/01_four_car_grid.png` — Four distinct car silhouettes settled on the staggered starting grid (`P1 Yellow`, `P2 Green`, `P3 Blue`, `P4 Player`) with 4 distinct minimap markers.
   - `Results/02_close_overtake.png` — Close wheel-to-wheel inside overtake on `Fulmine RS3` (`-0.08 s` gap) at `102 km/h` with `Maranello GT4` and `Tempesta MR-X` battling ahead.
   - `Results/03_braking_zone_puddle.png` — High-speed (`179 km/h`) approach into the Turn 1 standing-water braking pool alongside the drier right-lane corridor.
   - `Results/04_rival_wheel_spray.png` — Rival cars splashing through the coastal seafront pool at `134 km/h`, throwing 3-layer backlit wheel spray with mirror ray-traced car reflections on the water surface.
   - `Results/05_hood_view.png` — Hood camera view (`C`) showing flush fender contours (zero headlight pokethrough), ray-traced rival reflections across the red hood, and water wake rings ahead.
   - `Results/06_finish_classification_table.png` — Live post-finish 4-car classification table showing `POS`, `DRIVER / CAR`, `BEST LAP`, `TOTAL`, `PENALTY`, `GAP`, and active finish-window status.
   - `Results/07_matched_puddle_rt_on.png` & `Results/08_matched_puddle_rt_off.png` — Exact same tick and camera at the uphill `11.5 mm` Hairpin pool where the bright yellow `Fulmine RS3` (`RS-03YL`) is **100% off-screen above the top frustum edge**, yet reflected inside the puddle (and on the curved red rear fender/wheel rim of the `Aurelia V6RS` in `07` `--rt on` vs `08` `--rt off`).
   - `Results/09_matched_race_rt_on.png` & `Results/10_matched_race_rt_off.png` — Exact same live-race tick (`2,496`) and camera comparing per-pixel Hardware RT puddle & bodywork reflections (`09`) against the coplanar raster fallback (`10`).

---

## 8. Commands Executed & Known Limitations

### Commands Verified End-to-End
- `build.bat Release` and `build.bat Debug` (clean rebuilds from wiped `build/` & `bin/`, 25 SPIR-V shaders + 3 C++ projects, `0` warnings, `0` errors)
- `tests.bat` (`40 passed, 0 failed`)
- `bin\x64\Debug\CostaVeloce.exe --verify-lifecycle` across `--rt auto`, `--rt on`, `--rt off`, `--rt on --simulate-no-rt`, and `--time-trial` (`VK_LAYER_KHRONOS_validation` active: `0` errors, `0` warnings across resize `1920×1080 ↔ 1280×720`, minimize/restore, camera cuts, `R` recovery, `F6` RT toggles, pause, and restart)
- `run.bat --rt off --verify-lifecycle` with `rt_reflections.comp.spv` and `rt_reconstruct.comp.spv` removed from disk (verified clean execution without RT shader binaries)
- `run.bat --benchmark --race --rt off --seed 42` and `run.bat --benchmark --race --rt on --seed 42`

### Known Limitations
- Hardware ray tracing traces single-bounce opaque/glass geometry at half internal resolution (`960×540` at `1080p`) with full-resolution spatial/temporal reconstruction; translucent spray billboards do not appear inside ray-traced secondary bounces.
- Starting with `--rt off` intentionally omits KHR ray-tracing extensions from `VkDevice` creation; switching into Hardware RT requires launching with default `--rt auto` or `--rt on` (where live `F6` / Pause Menu toggling between Hardware RT and Raster is supported at any time).
