# AI Racing Benchmark · Round 2
## Four cars, wet asphalt and hardware ray tracing

Continue developing the existing racing game in your assigned project directory. This is a second attempt on the same game. Work directly in its source tree, build it, play it, test it and fix the issues you find. Deliver a playable Windows game in this session. A plan, a design document or a rendering prototype alone does not complete the task.

Use English exclusively from your first response onward. Read the entire brief and the supplied reference pack before making design decisions.

### 1. Scope and language

Keep the existing game title, track layout, player car identity, driving feel, cameras and working features. Make a four-car, two-lap race the default experience. Keep the original solo time trial available through `--time-trial`. Keep its records separate from race results. Preserve existing build, launch and test commands.

This brief supersedes any earlier requirements for a single car only, a time trial only, no opponents, no ray tracing or non-English documentation. Keep all other compatible constraints. In particular, keep the game offline, self-contained and silent. Do not add multiplayer, a garage, a second track, a weather system or unrelated features.

- Translate all remaining non-English project content into natural English. Audit the game title treatment, menus, pause and results screens, HUD, diagnostics, generated signs, license plates, error dialogs, logs, tests, scripts, shader comments, code comments, identifiers, filenames and documentation. Use English names or consistent Latin transliterations for proper nouns. Keep legal notices intact.
- Use English for all new work, including your reports. Preserve file references, saved data compatibility, format placeholders, units and keyboard behavior. Check for hard-coded glyphs, escaped Unicode, strings assembled at runtime and text drawn into procedural textures. Verify text alignment, font coverage and clipping at 1280×720 and 1920×1080.
- Search the finished project for residual Cyrillic and report any necessary exceptions. The supplied reference images are historical evidence. Keep them unchanged and outside the game assets. Limit edits to your assigned project. Do not inspect or modify another entry's implementation.

### 2. Learn from the five original games

The accompanying `References/` directory contains `Guide.md` and 30 actual gameplay frames. Open the guide and inspect the images themselves. The five prefixes are Astra, Fable, Opus, Carbon and Neon. Each has three landscape chase views (01–03), a portrait hood view (04) and two portrait detail views (05–06). For example, open `References/Opus-02.jpg` and `References/Carbon-05.jpg`. The optional local `Gallery.html` presents the same files.

Identify your entry by game title. Before changing it, take baseline captures of its normal build. Compare all five entries at full resolution. Study silhouette and scale, wheel contact, paint and glass, road texture frequency, lane markings, guardrails, trees, rocks, distant terrain, shadows, exposure, reflected light, particles, camera framing and HUD readability. Pay particular attention to bright tunnel exits, low sun, repeated assets, overly large smoke particles and whether the car appears grounded.

Record a short review in English in `ROUND2.md`. Cite at least one specific image from every entry. Describe one thing worth learning from each. Identify at least three concrete shortcomings in your own game, verify them in your build and fix them. Show corresponding before/after views. Distinguish visible evidence from hypotheses. A still frame cannot establish frame rate, temporal stability, handling, the rendering algorithm or the cause of an artifact. Recording builds had adjusted cameras and HUDs. Recheck apparent problems in motion before changing production behavior.

Use visual lessons only. Implement your own solutions. Never import another project's code, use a screenshot as a texture, trace a car mesh from an image or display a reference as live gameplay. If an attachment is genuinely unavailable, identify it and continue with the available material. Do not claim to have inspected unseen files.

### 3. Technical contract

- Windows 11 x64, Visual Studio 2026, latest installed MSVC, `/std:c++latest /permissive- /utf-8 /W4`. Keep the Visual Studio solution, C++ projects, MSBuild, x64 Debug and Release. Report actual compiler and SDK versions.
- Write game logic, math, physics, procedural assets and renderer code in C++. Use Vulkan 1.3 through the official C API, GLSL compiled to SPIR-V with glslc or glslangValidator, and the official Vulkan SDK and validation layers. Draw everything, including text and HUD, with Vulkan.
- Permitted dependencies are the C++ standard library, CRT, Windows SDK, Win32 for system services, official Vulkan headers, loader and tools, Windows batch files and built-in PowerShell for build and test automation.
- No engines, middleware, third-party libraries, header-only packages, external asset tools, downloaded assets, online services or vendor-specific upscalers and denoisers. No DirectX, OpenGL or GDI rendering. Use the existing in-house math, rendering, collision and generation systems. Generate all additions reproducibly from code or manually specified project data.
- Preserve the fixed-step simulation. Use 120 Hz for vehicle physics, SI units, bounded catch-up and interpolated rendering. Keep race logic, AI and tire contacts independent of render frame rate and graphics mode. Separate random streams for driving and visuals.

### 4. A race the player can read at a glance

Start with the familiar third-person chase camera behind the player. Frame the car, the first turn and the three rivals ahead. Keep the hood camera. Use a staggered two-column grid behind the existing start line, ordered P1 yellow, P2 green, P3 blue, P4 player. Use at least one car length plus 2 m between rows and enough lateral clearance for mirrors. Align each car with the local road and settle the suspension before the countdown.

| Driver | Body and finish | Driving style |
| --- | --- | --- |
| Player | Existing coupe in glossy deep red, retaining its recognizable design | Human control |
| Blue / Expert | Low, wide mid-engine sports car, short nose, side intakes, slim horizontal tail lamps, dark rear diffuser, metallic cobalt blue | Precise line, late braking, decisive clean passes |
| Green / Intermediate | Long-hood fastback GT, tapered roof, paired round lamps, silver multi-spoke wheels, emerald green | Balanced pace, moderate safety margin, consistent exits |
| Yellow / Rookie | Compact upright performance hatchback, short rear overhang, roof spoiler, vertical lamps, bright racing yellow | Earlier braking, gentler throttle, wider margins and occasional recoverable line errors |

Make the silhouettes recognizable in grayscale at racing distance. Build independent body profiles, glazing, wheel arches, bumpers, lighting signatures and wheel designs. Reusing shared material, wheel, suspension and mesh-building code is encouraged. Changing only color, scaling the same mesh or attaching a spoiler is insufficient. Fit each collision shape, wheelbase, track width and camera-visible details to its geometry. All four cars need steering and spinning wheels, suspension motion, contact shadows, glass, clearcoat, brake lights, skid marks, dust, smoke, wet tires, spray and visible reflections.

Use a 3–2–1–GO countdown with every car restrained until GO. Count two complete laps per driver through ordered gates. The first crossing after the grid starts the lap. Reject skipped gates, reverse crossings, cuts and reset exploits. Compute rank from completed laps, validated gates and continuous progress on the active segment. Handle the finish-line seam, stacked road sections and close finishes. Interpolate crossing time within a physics step. Show live road position and pending time penalties. Classify finishers by elapsed time plus penalties. Explain any ranking change.

Show position (for example 2/4), lap, race clock, speed, gear, penalties, nearby gaps and four distinct minimap markers with a separate player shape. Keep the road clear of large permanent labels. At the player's finish, show a live table with place, driver, best lap, total, penalties and gap. Allow the remaining drivers to finish for up to 30 seconds, then mark unfinished cars DNF. Allow immediate restart. Never force the player to wait for a stuck opponent.

Keep W throttle, S brake then reverse, A/D steering, Space handbrake, C camera, R safe recovery (+3 s), Enter restart or confirm, Esc pause and F3 diagnostics. Keep existing alternate keys. Pause every driver, timer and emitter together. Restart clears race state, wheel tracks, particles, temporary wet trails and stale reflection history.

### 5. Real opponents with different skills

All three AI drivers must use the same vehicle simulation, friction limits, barriers, timing rules, penalties and contact solver as the player. Give them comparable engine performance and tire quality. Separate skill from vehicle performance. No hidden grip, teleporting, speed boosts, player-relative rubber banding or direct writing of racing transforms. A spline is a planning aid. AI outputs are steering, throttle, brakes and permitted driving controls.

Build a distance-indexed racing line with road width, curvature, grade, banking, visible water depth and safe lateral bounds. Estimate corner speed from available grip and curvature. Propagate braking constraints backward and acceleration limits forward around the closed loop. Use speed-dependent lookahead and feedback for lateral error, heading, slip and speed. Avoid steering oscillation. Replan for slower traffic and blocked exits.

Use these starting parameters and tune them by driving the full circuit. Keep final values together in a documented configuration.

| Parameter | Blue | Green | Yellow |
| --- | ---: | ---: | ---: |
| Fraction of estimated safe corner speed | 0.97 | 0.91 | 0.84 |
| Extra braking margin at 100 km/h | 2 m | 7 m | 14 m |
| Decision latency | 0.10 s | 0.20 s | 0.32 s |
| Typical lateral line variation | 0.08 m | 0.20 m | 0.38 m |

Apply slowly varying, seeded errors. Never inject independent random steering noise each frame. Keep emergency collision avoidance responsive for every skill level. Check braking distances on wet approaches. Allow faster drivers to take a shallower puddle line when safe.

Predict nearby car motion, evaluate inside and outside passing corridors, signal intent through gradual positioning, leave room alongside and abandon unsafe passes. Cover starts, traffic queues, side-by-side cornering, rejoining after a spin and a stationary player blocking part of the track. Use bounded recovery for a stuck car. Attempt controlled reversing first. If a reset is necessary, select a clear position behind the last valid progress point, check approaching traffic, apply the same penalty and log it. Do not silently advance the car.

Resolve car-to-car contacts with oriented shapes, contact points, mass, inertia, relative velocity, friction, low restitution and stable penetration correction. Apply equal and opposite impulses including yaw torque. Prevent tunneling with swept tests or appropriate substeps. Test glancing touches, rear-end braking, squeezing against a wall and four-car pileups. Keep the chase camera from clipping through rivals or walls.

### 6. Hardware ray tracing with a complete raster fallback

Implement a hybrid Vulkan renderer. Keep rasterized primary visibility and existing high-quality shadows, lighting and post-processing. The required ray-traced feature is real, single-bounce scene reflection on vehicle paint, glass and standing water. Other cars and off-screen geometry must appear in reflections where geometrically visible. Spend remaining GPU time on quality and stability before adding other ray effects.

Support `--rt auto`, `--rt on` and `--rt off`. Default to auto. Add a graphics menu option displaying requested and effective modes, plus the reason for any fallback. Preserve existing shortcuts. On unsupported hardware even a request for on must launch in raster mode with a clear English warning. Never silently label raster reflections as RT.

1. Prefer inline Vulkan ray queries using VK_KHR_acceleration_structure, VK_KHR_ray_query and VK_KHR_deferred_host_operations. Check all dependencies for the chosen Vulkan version, buffer device address, actual feature bits, properties, limits, device procedures and memory budget before use. A full VK_KHR_ray_tracing_pipeline implementation is also acceptable if correctly supported and justified. Do not require both paths.
2. Keep the existing Vulkan 1.3 raster device viable without any RT extensions. Separate optional feature chains, device creation, shaders, pipeline layouts and descriptor types. In forced-off mode skip RT initialization, shader module loading, acceleration structure allocation and commands entirely. Test the raster path without RT-specific shader binaries present. Handle optional initialization failure cleanly and release partial resources.
3. Build static bottom-level acceleration structures for road, barriers, buildings, terrain and representative vegetation. Reuse geometry for repeated instances. Include all four moving cars with appropriate body, glass and wheel geometry. Share immutable structures and update per-frame instance transforms in the top-level structure. Keep geometry and material IDs available for hit shading. Use correct scratch alignment, barriers, per-frame lifetimes and synchronization. Avoid rebuilding the static world or calling device-wide idle every frame.
4. Trace from consistent world-space surface positions with scale-aware origin bias and valid visibility masks. Handle cutout foliage and self-intersection. Shade the actual hit using its material, normal and lighting. Use the sky for misses. Apply Fresnel, roughness, normal detail and energy-conserving clearcoat. Avoid double-counting the same reflection from multiple methods.
5. Budget rays using material masks, reflection distance, roughness and reduced resolution. Reconstruct with depth- and normal-aware filtering. If using history, reproject moving cars correctly, reject disocclusions, clamp outliers and clear history on camera cuts, resize, reset, restart and mode changes. Preserve sharp nearby car reflections in still water.
6. In raster mode provide a dynamic local cubemap for each visible car or an equivalently convincing shared probe solution with parallax correction. Use a clipped mirrored camera for nearby visible puddles, grouped by compatible local planes. Fall back to the environment for distant or steep surfaces. Render other cars into the reflection passes. Avoid recursive reflections, omit the HUD and exclude the owner from its own probe. Stagger updates by visibility and importance. Refresh after resets.
7. Test both modes from an identical saved simulation state, including a colored car outside the camera frustum that is visible in a puddle. Record active mode and timing. For RT, expose instance counts, acceleration structure update time and reflection GPU time when timestamp queries permit. If the machine cannot run RT, compile the shaders, test the capability logic and report the missing hardware coverage honestly.

### 7. Puddles, grip and wheel spray

Keep the existing daylight and mostly dry coastal track. Add at least six distinct wet zones per lap, with dry stretches between them. Include a shallow patch after the start, an uneven pair on a straight, a partially wet braking zone, a puddle near a corner apex, a shaded patch near a gallery or rock wall and a shallow patch on corner exit. Adapt locations to the existing circuit. Leave a safe dry line around the deepest pools. Document each zone's distance from the start.

Generate irregular connected pools in plausible depressions. Use road coordinates, crown, banking, grade, drainage, existing wet masks and deterministic multi-scale noise. Keep standing water out of steep slopes, vertical walls and open air. Use a single shared water-depth field for rendering, contact physics, AI planning and effects. Sample it independently at each tire contact. Include damp edges, shallow films and small pools roughly 2–12 mm deep. Show water depth in millimeters for each wheel in F3.

- Darken damp asphalt gradually while preserving aggregate, road paint, cracks, repairs and skid marks beneath the water. Smooth the normal toward the water plane as depth increases. Use angle-dependent reflections with broken edges, local ripples and subtle thickness variation. Avoid a uniformly shiny road, flat blue decals, hard rectangular borders, z-fighting and reflections floating above sloped pavement.
- Reduce longitudinal and lateral grip smoothly with depth and speed. Add limited rolling drag and progressive partial hydroplaning in deeper water at higher speed. Make one-sided contact produce a believable yaw response through tire forces. Avoid binary grip switches and scripted spins. Wet tires should dry gradually and leave short fading dark tracks on dry asphalt.
- Emit spray from each loaded tire where it actually displaces water. Use depth, contact width, speed, slip, direction of travel and load to control volume. Support reverse motion. Use a low outward fan of larger droplets, a rearward sheet breaking into smaller drops and a fine mist that hangs briefly in the wake. Carry some vehicle velocity into the droplets, then apply gravity, drag and ground impact. Generate fading disturbance rings or a short wake where the tires cross water.
- Use small, lit, translucent, depth-tested particles with soft intersections. Scale opacity and size with distance and lighting. Add backlit sparkle without flashing white blobs. Spray should be visible when following another car without hiding the track for long. Dry wheels, stationary tires and airborne wheels emit no fresh water spray. Suppress conflicting tire smoke at wet contacts. Bound all pools and reuse memory. Four cars crossing together must remain stable.

### 8. Quality, performance and verification

Treat this as a full development iteration. Inspect, implement, compile, drive, capture, compare and refine. Do not impose an arbitrary token, file, line-count or time budget on yourself. Use the available session for the best working result. Prioritize a complete playable race and robust fallback early, then implement and validate real RT, wet driving and visual polish. Keep a working build between milestones. Do not stop after the first successful compile or substitute TODOs, canned footage, fake counters or scripted race outcomes for working systems.

Target 60 FPS at native 1920×1080 in Release on an RTX 3060-class GPU in raster mode and strive for the same with optimized RT. Report any internal reflection resolution separately. Do not lower output resolution or disable opponents to reach the target. Use spatial indexing, frustum culling, LOD, instancing, bounded transient buffers and GPU timestamps where available. Prioritize stable frame pacing.

Preserve these commands and make the following invocations work from the project root. Forward arguments through the launcher. Keep the existing benchmark usable and add a repeatable four-car race benchmark.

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

Include the following verification in this attempt.

- **Build and regression.** Build both configurations from clean output folders. Run the existing tests without weakening them. Add automated headless tests for grid restraint, two complete laps, per-car gates, wraparound, overtakes, classification, penalties, pause, recovery and restart. Replay identical tick inputs at 30, 60 and 144 render FPS and compare outcomes within documented tolerances.
- **AI.** Run each profile on the same car in clear air over five paired seeds. Record median clean flying lap times and failures. Blue should be fastest, green next and yellow slowest, with a measurable gap. Then run at least five full four-car simulations with a physics-driven test driver. Record finishes, passes, contacts, off-track incidents and resets. Include a slower car ahead, a blocked line and a stalled player. Fix deadlocks, chronic collisions and invalid laps. Do not force the finishing order.
- **Water and contacts.** Measure stopping distances from 80 km/h on dry, damp and pooled asphalt under equal conditions. Check split grip, a single wheel crossing an edge, reversing, braking, water exit, a stationary car, airborne tires and all cars spraying together. Verify finite forces, bounded particle counts and recovery to dry grip. Exercise side impacts, heavy braking and barrier pinches.
- **Graphics.** Run Debug with Vulkan validation where installed. Test forced raster, auto, RT on if available, simulated missing capabilities, resize, minimization, focus loss, recovery, both cameras and race restart. Track errors and warnings. Review moving footage for flicker, ghost reflections, clipped rivals, overly bright spray and unreadable text. Verify physics and standings are unchanged by switching rendering modes.
- **Performance.** Use the same race seed, camera, inputs, settings and simulation interval for both modes. Exclude at least 3 seconds of warm-up and measure 60 seconds with the limiter disabled. Include all cars, a pass and a wet section. Record hardware, driver, active path, presentation mode, resolution, settings, frame count, average FPS, median and p99 frame times, memory usage where available and any validation findings. Save separate CSV files. Never present fallback results as RT measurements.

### 9. Deliverables

Leave the working game in its existing project. Update the English README with requirements, commands, controls, driving profiles, tuning parameters, water model, renderer selection, fallback behavior, benchmark method and known limitations. Include the reference review, changes, measured results, commands actually run, test counts and unresolved issues in `ROUND2.md`.

Save real, clearly named 1920×1080 captures in a separate local results directory. Include the grid with all four cars, a close overtake, a braking-zone puddle, another car throwing spray, a hood view, a finish table and matched RT-on/off views from the same camera and tick where supported. Include the three baseline comparisons requested above. Do not fabricate unavailable views. Keep captures, binaries, intermediate files, personal data, logs, benchmark CSVs and reference materials out of source control. Check the project's ignore rules and final diff. Never erase unrelated user work.

Finish with a concise English report of what runs, what you measured and what remains unverified. If a hardware feature is unavailable, complete and test all independent work. Clearly distinguish implemented, compiled, executed and visually verified features.

