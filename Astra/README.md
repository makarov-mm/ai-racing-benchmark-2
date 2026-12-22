# ASTRA / Costa Sol

Drive the red Astra 7 against three rivals for two laps of a 2,755.74 m coastal circuit. The daylight race starts above the sea, drops past a lighthouse and climbs through a rock gallery. The cars, track, scenery, lettering and effects are generated locally. The game runs offline and has no audio.

**Start with `run.bat`.** Hold W through the countdown. You start fourth on the right, with Green in front and Blue on your left. The first pair of wet patches lies just beyond the arch. Leave room to brake before the long left at the lighthouse. The right side of the hairpin approach holds deeper water.

## Install or build

The portable game needs Windows 11 x64, a Vulkan 1.3 driver with Win32 presentation, dynamic rendering, maintenance4, shader demote, anisotropic sampling, RGBA16F and D32. Keep `Astra.exe` together with its `shaders` directory. Extract the portable archive into a writable folder before opening the executable. The CRT is linked statically. The Vulkan SDK is only needed to build or validate.

Open `Astra.slnx` with Visual Studio 2026 and select x64. Install the Desktop development with C++ workload, Windows SDK and official Vulkan SDK. The batch build detects the latest matching VS 18 installation using vswhere. Set VULKAN_SDK if needed. MSBuild uses v145, `/std:c++latest /permissive- /utf-8 /W4` and glslc targeting Vulkan 1.3. Debug enables the Khronos validation layer when available.

Run these commands from the project directory in Command Prompt.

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

Append `Rebuild` to a build command to force a rebuild. Output goes to `bin\x64\Release` or `bin\x64\Debug`. The launcher starts Release, passes all arguments through and returns immediately. Wait for a benchmark to exit before launching another. The next launch overwrites `astra.log` beside the executable.

## Controls

| Key | Action |
|---|---|
| W | Accelerate, or brake while reversing |
| S | Brake. Hold below 0.35 m/s for 0.32 s to select reverse |
| A / D | Steer left / right |
| Space | Lock the rear wheels. Throttle and steering remain available |
| C | Toggle chase and hood views |
| R | Recover behind validated progress for a 3 s penalty |
| Enter | Restart immediately, including during live results, or confirm a menu choice |
| Esc | Pause or resume |
| W / S or Up / Down | Select a pause menu item |
| F3 | Show frame times, gear, tire loads, slip, travel, water in mm, gates, particle counts and graphics diagnostics |

Inputs use physical scan codes. Losing focus clears held keys and pauses racing. On the pause screen, select **Graphics** and press Enter to cycle Auto, On and Off. Recreating the renderer can briefly stop drawing. Simulation remains paused. Esc resumes the same race.

## Race timing

Yellow, Green, Blue and the player start 4.5, 8.5, 12.5 and 16.5 m behind the timing line, respectively. Their columns are 4.4 m apart, with 8 m between cars in each column. The springs settle before the three-second countdown. Total time starts at GO. A driver's first forward crossing starts lap one. Each lap requires 48 ordered gates including the finish. Crossing fractions split a physics step at the line.

The leaderboard shows validated progress and gaps in metres relative to you. Positive means ahead. LEVEL means within half a metre. The map shows a red player arrow and three colored dots. Closely spaced dots spread apart slightly for visibility. Progress uses completed laps, the last accepted gate and signed distance along the active segment. A cut, missed gate or backward crossing cannot earn a lap. Follow the on-screen recovery prompt. R checks for traffic before placing the car. A blocked request costs nothing.

Finishers are classified by elapsed time plus penalties. The results show road order, corrected place, best lap, penalty, adjusted total and gap to the leader. A penalty can change position. Remaining drivers have up to 30 seconds from your finish before a DNF. Press Enter at any time to start over.

**Time trial** preserves the original one-car start 4.5 m before the line, two laps and best-lap file `record.txt` beside the executable. Its first timed lap begins at GO. R adds 3 seconds to the current lap. A competition never reads or writes that record.

## Rivals and driving model

| Driver | Shape and driving style | Corner fraction | Extra braking at 100 km/h | Decision interval | Line variation | Throttle ceiling |
|---|---|---:|---:|---:|---:|---:|
| Blue / Expert | Low, wide mid-engine car. Late braking and decisive passes | 0.97 | 2 m | 0.10 s | 0.08 m | 100% |
| Green / Intermediate | Long-hood fastback GT. Consistent corner exits | 0.91 | 7 m | 0.20 s | 0.20 m | 89% |
| Yellow / Rookie | Upright hatchback. Earlier braking and occasional line errors | 0.84 | 14 m | 0.32 s | 0.38 m | 76% |

The `skills` table in [driving.cpp](driving.cpp) also defines water preference and the automated test driver. All drivers use the same rear-drive, six-speed drivetrain, engine, tires, suspension, barriers and collision solver. Throttle ceilings limit pedal input. The AI compares lines at both tire tracks and propagates braking and acceleration limits around the course. Feedback for yaw, slip, speed and nearby traffic runs at 120 Hz. Slow, seeded deviations vary with distance. Each driver steers and pedals through a pass or a recovery. [Driver verification](AI.md) covers the tuning, obstacles and measured results.

Vehicle physics uses SI units and 120 fixed steps per second with at most 12 catch-up steps per rendered frame in normal play. Rendering interpolates the last two states. F3 reports dropped ticks. Visual randomness is separate. Model dimensions in [physics.h](physics.h) set each wheelbase, track width and collision footprint.

## Reading the road

The existing 2,755.74 m circuit retains its dry stretches. The table gives the first and last sampled distances with at least 0.15 mm of water anywhere across the road. The test scans every 0.25 m along the centerline and every 0.125 m across it. Damp fringes can extend a little farther.

| From start (m) | Location | Peak depth (mm) |
|---|---|---:|
| 24.00–50.25 | Shallow crossing after the grid, left then right | 2.69 |
| 612.50–638.00 | Left side at the exit of the long bend | 2.70 |
| 1071.50–1106.50 | Right half of the hairpin braking approach | 8.01 |
| 1601.50–1618.50 | Gallery, left | 2.26 |
| 1634.25–1655.00 | Gallery, right | 6.71 |
| 1665.00–1697.50 | Gallery exit, left then right | 5.70 |
| 1966.00–1988.25 | Inside of the left apex | 1.92 |
| 2135.50–2165.00 | Flatter transition between bends, left | 10.80 |
| 2641.25–2658.50 | Return straight, right | 5.50 |
| 2679.00–2706.75 | Return straight, left | 11.80 |

Overlapping hollows and three scales of deterministic lattice noise form an irregular surface in road coordinates. The road crown, banking, grade and shoulder drainage affect depth. The original alternating wet areas in the gallery remain. Every cross-section with at least 7 mm of standing water has at least 2.7 m of continuous dry asphalt alongside it. The field represents retained water and shallow films without simulating rainfall or flow.

`Track::waterDepth` supplies the renderer, AI and four independent wheel contacts. The tire solver interpolates the original dry and wet curves according to depth, speed and the amount of water left on the tread. Between 1.6 and 10 mm of water and 10 and 40 m/s, a smooth load reduction models partial hydroplaning. At its strongest it reduces longitudinal friction by a further 31% and lateral friction by 38%. Water adds rolling resistance and a bounded displacement force at each contact. Split-grip yaw follows from the individual forces. Wet tread sheds water as it rolls and evaporates slowly while stationary.

Each loaded tire emits a low fan, short strands that separate into droplets, and fine mist. Swept width, ground speed, depth, slip and load control emission. The initial velocity includes vehicle motion. Drag, gravity and ground impacts act at 120 Hz. A tire leaves a widening wake for 0.49 s and prints that fade over 4.5 s on dry asphalt. The per-car limits are 1,024 particles and 4,800 temporary trail segments. Effects use a separate random stream per car.

## Reflections and quality settings

The default `--rt auto` tries hardware ray queries. `--rt on` requests the same path explicitly. The device needs VK_KHR_acceleration_structure, VK_KHR_ray_query and VK_KHR_deferred_host_operations, buffer device address, the relevant features, limits, procedures and enough device memory. Where available, VK_EXT_memory_budget supplies current heap headroom. Otherwise the check conservatively takes half the local heap. The initial reserve threshold is 768 MiB. On failure the game cleans up and creates a raster device. Look for a warning at the start, on pause or in F3 and the full reason in `astra.log`. Forced `--rt off` skips the RT setup and both RT-specific shader binaries.

Both paths rasterize the native frame with four-sample MSAA where supported, two 2048² shadow cascades, HDR lighting, contact shading, sun occlusion, bloom and tone mapping. At 1920×1080 the supplemental reflection image is 960×540.

* **RT** traces one scene bounce from visible clearcoat, glass and water. The immutable world and vehicle geometry occupy 13 bottom-level structures. Each frame slot updates its own top level with 37 instances in a race or 10 in solo. The shader reads the hit triangle and material, shades the surface and uses the sky for misses. Depth and normal weights reconstruct reflections without temporal history.
* **Raster** uses a mipmapped 256² cubemap per driver. The owner's mesh is excluded. The default updates two player faces per frame and staggers rival updates. Compatible local pools share a clipped mirror view. More distant or differently sloped pools transition to the sky. Reflection views exclude the HUD and recursive reflections.

Original options remain available. `--low-shadows` selects 1024², `--high-shadows` selects 3072², `--no-msaa` disables MSAA, and `--one-face` or `--full-probe` changes the player probe update rate.

## Tests and measurement

* `tests.bat` runs the Release headless suite and writes `tests.log` in the project root. `bin\x64\Release\Astra.exe --ai-study` writes `ai-study.log` in the working directory. Both exit with a nonzero code on failure.
* `run.bat --smoke` sends repeatable scan-code events through the window handler and saves BMPs and a log. Add `--rt on --switch` for a paused graphics switch or `--rt on --simulate-no-rt` to exercise fallback.
* `run.bat --benchmark` keeps the original fixed-camera-route graphics lap and writes `benchmark.csv` and `benchmark.txt`. Add `--captures` for seven warm-up views. `--compare` takes those views and exits.
* `--benchmark --race` uses the full field, a physics-driven test player and chase camera. After at least three seconds of unmeasured rendering it times 7,200 simulation ticks from GO over 60 seconds with no software cap. The surface prefers IMMEDIATE, then MAILBOX, then FIFO. The output filenames use the **active** path, `race-raster` or `race-rt`, with .csv and .txt extensions. Frame time includes CPU work, fence waits and presentation. GPU queries time the TLAS and reflection passes separately and arrive when a frame slot is reused. A negative query value means unavailable. Allocation totals cover application Vulkan allocations, excluding swapchain and driver internals.
* `run.bat --showcase --rt on --seed 42` plays the two-lap test race using fixed steps with frequent capture near the pass and water. It switches to the hood temporarily. This accelerated capture run includes disk readback and is unsuitable for performance measurement. `--fixture` saves or loads `pool-test.bin` for a stationary off-screen reflection test. All graphics checks write beside the executable. Keep separate folders or copy out results before repeating a capture.

## Known limitations

Road water is static. The shader samples a 10 cm lattice of the continuous tire field, so very thin edges may differ slightly. The tire, clutch, traction control and hydroplaning models are approximations. Body contact uses oriented boxes with yaw response, without deformable panels or mirror collision. Tight contact or a sudden human block can still make an AI driver recover.

Thin fence wires and small reflected highlights can shimmer. Raster probe faces may lag each other in motion. A single nearby mirror plane cannot cover every bend. Ray hits use simplified one-bounce shading, opaque secondary glass and geometric vegetation. Wire mesh sheets are excluded from the acceleration structure. No vendors' upscalers, denoisers or external assets are used.

See [Round 2 results](ROUND2.md) for reproduction details, reference observations, capture paths and measured performance.
