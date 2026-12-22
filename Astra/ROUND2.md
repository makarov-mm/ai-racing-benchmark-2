# ASTRA / Costa Sol · Round 2

The default game is a two-lap race from P4. `run.bat --time-trial` retains the solo run and original lap record format. See [the controls and setup guide](README.md) and [the driver study](AI.md). The images, logs and CSVs linked below live in the local, ignored [results directory](results/). They are separate from the source distribution and never serve as game assets.

## What changed on screen

I read the guide and examined all 30 reference images at their supplied resolution, comparing 01–03 in landscape and 04–06 in portrait. The hood views and edited portrait HUDs use different framing from the wide views. A still cannot identify the reflection technique, particle lifetime, grip, performance or temporal stability.

| Game | What the reference shows | Lesson applied to Costa Sol |
|---|---|---|
| **Astra · Costa Sol** | [Astra-02](References/Astra-02.jpg) has strong separation between the coupe, stripe and steel rail. The bright angular verge clumps repeat at nearly the same scale. In [Astra-06](References/Astra-06.jpg), round pale particles stand out against dark pavement and the seats almost disappear under cover. | Keep the recognizable roof, split lamps and rear diffuser. Vary and narrow the grass blades, add drivers, soften particle intersections and keep the exit readable. |
| **Fable · Halcyon Ridge** | [Fable-01](References/Fable-01.jpg) separates columnar and spreading crowns at the lighthouse. [Fable-05](References/Fable-05.jpg) retains inverted tree and light shapes in wet pavement alongside visible road paint. | Preserve crown shape into the distance. Use a reflected scene on compatible wet surfaces, and keep the underlying stripe and aggregate visible. |
| **Opus · Kromka** | Broken tree shadows and a warm pool of reflected brake light help ground the car in [Opus-01](References/Opus-01.jpg). [Opus-03](References/Opus-03.jpg) has broken rock edges, scrub and fine roadside detail. The gallery exit loses exterior detail in [Opus-06](References/Opus-06.jpg). | Project a contact patch below each car and each loaded tire. Restrain rear light spill and keep the gallery exposure bounded. Break up vegetation near cuts. |
| **Carbon · Costa Veloce** | The low sun and road relief in [Carbon-01](References/Carbon-01.jpg) read clearly, but the grain is large next to the thin paint. Grey smoke in [Carbon-05](References/Carbon-05.jpg) covers much of the rear contact area. | Use the tire width and stripe as scale references. Preserve the fine dry surface and make water replace smoke at the contact. |
| **Neon · Solaris Corsa** | The bright horizon in [Neon-02](References/Neon-02.jpg) still leaves a legible kerb and rail. [Neon-03](References/Neon-03.jpg) shows a long, clear sightline. Distinct puffs are easy to pick out in [Neon-05](References/Neon-05.jpg). | Keep signs and rails visible in glare, avoid floating labels over cars, and break a short sheet of spray into drops and a thinner wake. |

### Baseline and matched views

Before editing, I ran the existing Release executable and its shaders from a separate folder with `--benchmark --captures`. It produced seven 1920×1080 views and a full moving loop. The comparison uses the same legacy camera route and positions with `--compare --rt off` on the new build. Both use four samples and two 2048² shadow maps. The baseline image files are original game readbacks. The reference portraits are separate historical evidence.

| View and issue verified in the original build | Before | Updated raster build |
|---|---|---|
| Timing line, 3 m. The canopy and three strips merged into a white bar that also filled the rear window. A darker backing and narrower emitters separate the strips. | [![Original timing light](results/captures/before-arch.png)](results/captures/before-arch.png) | [![Separate lamp strips](results/captures/after-arch.png)](results/captures/after-arch.png) |
| Lighthouse, 225 m. Large angular trees sat against the sheer cut, with similar cones down the coast. Steep sites now reject trees or use low scrub. More branch tiers retain the crown at distance. | [![Original coast](results/captures/before-coast.png)](results/captures/before-coast.png) | [![Revised coast](results/captures/after-coast.png)](results/captures/after-coast.png) |
| Hairpin, about 1,218 m. Bright triangular clusters protruded from the verge. Narrow, tapered blades have darker roots and varied offsets. | [![Original hairpin](results/captures/before-hairpin.png)](results/captures/before-hairpin.png) | [![New verge](results/captures/after-hairpin.png)](results/captures/after-hairpin.png) |
| Gallery, 1,643 m. The right wet strip showed blurred yellow patches and little of the openings. The local mirror now shows columns, open sky and lamp rows. | [![Original gallery](results/captures/before-gallery.png)](results/captures/before-gallery.png) | [![New gallery](results/captures/after-gallery.png)](results/captures/after-gallery.png) |

The old camera-route benchmark does not drive the tires through the water. It confirms the lighting and geometry problems, but cannot reproduce the individual puffs in Astra-06. I checked spray on the moving, physics-driven grid. In early builds the grid camera cropped the bottom of the diffuser, brake spill covered too much dry road, and bright straight wake rims were easier to see than the mist. I increased low-speed chase clearance, narrowed the spill, reduced wake opacity and shortened drop streaks.

## Race and water verification

* **63/63 headless checks passed**, including the original regressions, 47 core checks in total and 16 competition checks. [Full test output](results/tests.log). Grid restraint lasts 360 ticks. A driver first crosses the line to start lap one and subsequently completes two ordered sets of 48 gates. Tests cover the seam, height, reverse direction, skipping, cuts, sub-tick timing, adjusted finish order, DNF deadline, recovery, pause and restart.
* Seed 42 finished at tick **22,263** including countdown in all three headless clock replays at 30, 60 and 144 FPS. Zero tolerance within the executable for finish and best times, ranks, positions, velocities, angular velocities and forward directions. All three had five passes, zero lost ticks and no contacts, resets or off-track incidents. The contact suite separately forced braking impacts, glancing blows, a wall pinch, a four-car pileup and a 68 m/s per car head-on test.
* Across five matched seeds, the clean flying-lap medians on the red car were **76.774 s Blue**, **81.264 s Green**, **88.459 s Yellow**. All 15 runs were clean. Five full races had **20 finishers and 23 passes**, with zero contacts, off-track incidents or resets. The test player finished ahead of Green three times. All nine rivals finished across the separate slow-car, blocked-line and stalled-player trials. The spinning-car test exercised reverse and a penalized safe recovery. See [raw study output](results/ai-study.log) and [per-seed tables and tuning](AI.md).
* From 80 km/h on a level track with equal initial wheel speeds and full braking, stopping distances to 0.025 m/s were **25.25 m dry**, **29.17 m at 0.45 mm**, and **34.60 m at 10 mm**. In the split test the front left entered first. At tick 43 left depths were 7.39 and 7.69 mm, right depths were zero and yaw was +0.0755 rad/s toward the dry right.
* The ten separated wet regions, coordinates and peak depths are in [Reading the road](README.md#reading-the-road). At least 2.7 m of continuous dry asphalt was available beside the deepest water at the tested cross-sections. Reversing, water exit, fading prints, wet rear lock, stationary and airborne suppression passed. Four cars at 45 m/s in 12 mm of water produced a sampled peak of **4,058 / 4,096** particles at 10 Hz over three seconds. The windows and counts for this stress case differ from the actual race.
* All four cars passed the finite geometry, valid normal, triangle and wheel clearance checks. Wheelbase, track width and collision extent follow the individual profiles. Shadow and glass rendering, independent wheel transforms, lights, particles and marks apply to all drivers.

## Graphics verification

The Release capture runs replayed the same simulation from seed 42. The log records tick, validated distance, particles, passes, active path, instance count and GPU timings. In the two runs the player reached live results at tick 20,584 and the table finalized at tick 22,263. Color and layout checks included the grid, both views, F3, pause and results at 1280×720 and 1920×1080. The fallback warning was checked at 720p. I corrected a signed zero in the gap display as the two cars drew level.

| Matched primary view | Raster | Ray query |
|---|---|---|
| Grid, tick 0 | [Raster](results/captures/grid-rt-off.png) | [RT](results/captures/grid-rt-on.png) |
| Green throwing spray, tick 900 | [Raster](results/captures/spray-0900-rt-off.png) | [RT](results/captures/spray-0900-rt-on.png) |
| Yellow alongside, tick 2,088 | [Raster](results/captures/pass-2088-rt-off.png) | [RT](results/captures/pass-2088-rt-on.png) |
| Hairpin braking pool, tick 4,560 | [Raster](results/captures/braking-4560-rt-off.png) | [RT](results/captures/braking-4560-rt-on.png) |
| Yellow above the frustum, saved test state | [Raster](results/captures/offscreen-rt-off.png) | [RT](results/captures/offscreen-rt-on.png) |

[Pass approach](results/captures/pass-2052.png) · [Pass exit](results/captures/pass-2112.png) · [Hood view](results/captures/hood-2220.png) · [Wheel depths](results/captures/tire-depth-0944.png) · [Water exit](results/captures/wet-exit-4620.png) · [Graphics menu](results/captures/graphics.png) · [Live results](results/captures/live-results.png) · [Final classification](results/captures/classification.png)

I reviewed successive readbacks at ticks 892 through 920 in four-tick increments in both modes and the pass near ticks 2,052–2,124. Green's mist disperses behind the car, the blue car and stripes remain visible, and the reflection stays in the pool. No persistent duplicate car image or camera penetration was apparent in these sequences. Tiny bright reflections and fence wires still show sampling variation. These are short frame-by-frame checks. I did not review every frame of a full race at playback speed.

**Off-screen test.** Both runs reloaded byte-identical saved transforms at tick 0. The stationary camera is near 2,683 m and Yellow is at 2,696 m. The lowest tested corner of its conservative bounding footprint projected to 1.0984 with the top edge at 1. The upside-down yellow hatch, plate and lamps are visible in the puddle. The [raster capture](results/mirror/astra.log) measured 0.7816 ms for the reflection passes. The [RT capture](results/query/astra.log) measured 0.2863 ms for the ray pass and 0.0174 ms for the 37-instance top level. These timings describe one capture each.

**Validation.** The first integration run exposed an invalid raster image binding, which I corrected before performance testing. The four final Debug runs enabled Khronos validation and passed 12 window and control assertions each, with zero warning or error callbacks. [Forced raster without either RT shader](results/validation-off/astra.log), [auto](results/validation-auto/astra.log), [on with a paused switch](results/validation-switch/astra.log), [simulated missing support](results/validation-fallback/astra.log). The switch preserved tick 644, P3 and distance 0.326347 m. The tests exercised acceleration, pause, resize, both cameras, handbrake, recovery, restart, minimize, restore, focus loss and exit. [Missing RT shader files with On](results/missing/astra.log) also started in raster with an English warning. [Solo smoke](results/solo/astra.log) used 10 instances. All 15 SPIR-V modules in each configuration passed `spirv-val --target-env vulkan1.3`.

## Release measurements

Windows 11 x64 26H2 build 26300.10251, AMD Ryzen 9 7940HX, NVIDIA GeForce RTX 4060 Laptop GPU, driver 616.64. Visual Studio 2026 Community 18.13.2, v145 tools 14.52.37025, compiler 19.52.37032, Windows SDK 10.0.28000.0, Vulkan SDK 1.4.350.0 and shaderc 2026.2. Both configurations built from empty output folders and were rebuilt after the last HUD change.

Each run used a native **1920×1080** primary frame, IMMEDIATE presentation, four samples, two 2048² shadow maps, chase view, all four drivers, test input seed 42 and 7,200 measured ticks starting at GO. No readbacks or software limiter were enabled. The RT reflection pass and raster pool mirror each used 960×540. Raster also updated 256² cubemap faces. Both runs saw four passes and multiple wet sections. Both ended in the order Blue, Green, player, Yellow with identical logged gates, world positions, progress and penalties. The player reached 1,845.5913 m. Frame counts and percentiles were checked against the CSVs.

| Effective path | Warm-up excluded | Measured | Frames | Mean FPS | Median ms | p99 ms | Mean reflection ms | Mean TLAS ms | Peak sampled allocation MiB |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| [Raster](results/race-raster.csv) | 3.0006 s | 60.0054 s | 20,577 | 342.92 | 2.8790 | 4.5565 | 0.6940 | — | 265.26 |
| [RT](results/race-rt.csv) | 3.0019 s | 60.0031 s | 22,650 | 377.48 | 2.6314 | 4.0515 | 0.2629 | 0.0173 | 327.64 |

[Raster summary](results/race-raster.txt) · [RT summary](results/race-rt.txt) · [Capture manifest](results/captures/readbacks.txt)

QueryPerformanceCounter measures application frame intervals through the return from present. FPS divides frame count by wall time. The median averages the two central samples for an even count and p99 uses the ceiling rank. Timestamp pairs bracket the separate GPU work, excluding reconstruction in the main material shader. They are read after the frame-slot fence. Memory totals track Vulkan allocations made by the renderer. The raster reflection pass here draws several probe faces and sometimes a mirror. The RT pass traces only selected materials at reduced resolution. These measurements do not predict the relative speed on other hardware. FPS shown during capture includes disk I/O and should be ignored for performance comparisons.

## Reproduction and audit

Commands used from the project root included the following. I also ran the window and capture checks on isolated executable copies under `results` to keep outputs separate. The first benchmark with captures used the original executable.

```bat
Astra.exe --benchmark --captures
build.bat Release
build.bat Debug
build.bat Release Rebuild
build.bat Debug Rebuild
tests.bat
bin\x64\Release\Astra.exe --ai-study
run.bat
run.bat --time-trial
run.bat --rt off
run.bat --rt on
run.bat --benchmark --race --rt off --seed 42
run.bat --benchmark --race --rt on --seed 42
Astra.exe --smoke --rt off
Astra.exe --smoke
Astra.exe --smoke --1080 --rt on --switch
Astra.exe --smoke --rt on --simulate-no-rt
Astra.exe --smoke --time-trial --rt auto
Astra.exe --smoke --rt on
Astra.exe --compare --rt off
Astra.exe --showcase --rt off --seed 42
Astra.exe --showcase --rt on --seed 42
Astra.exe --showcase --rt auto --720 --seed 42
Astra.exe --fixture --rt off
Astra.exe --fixture --rt on
```

All four normal launcher invocations opened responsive 1600×900 FIFO windows. Auto used hardware queries on this system. The native output images are lossless PNG encodings of the game's BMP swapchain readbacks. I checked their dimensions. No reference was imported into a game asset.

I replaced the original Russian README and audited filenames, source, shader and script text, logs, generated lettering, license plates, HUD glyphs and assembled messages. The project text scan found zero Cyrillic or Cyrillic escape matches. No exceptions were needed. The supplied reference pack remains unchanged and is excluded from distribution. The workspace has no Git metadata. I compared the source against the previous source archive and reviewed the changed files and ignore rules instead. [Local change inventory](results/source-review.txt).

**Limits of verification.** The test GPU supports RT. Missing hardware capability was simulated and a second test omitted shader files. I did not run on a physical non-RT device or RTX 3060, test every graphics driver, complete a human-driven two-lap run, or verify a new solo record across two finished sessions. The race replays use a physics-driven test player. The game retains the rendering and physics approximations listed in the [README](README.md#known-limitations).
