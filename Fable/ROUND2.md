# Halcyon Ridge – Round 2 report

Four cars, wet asphalt and hardware ray tracing. This file records the review of the reference
pack, what was changed in the game, what was measured, which commands were actually run, and what
remains open. `README.md` describes how to build, run and tune the game.

Entry: **Fable** (game title *Halcyon Ridge*). Project directory: `C:\AiBenchmark\Fable`.

Where a result is quoted, its origin is given:

* **device** – the user's Windows 11 machine: NVIDIA GeForce RTX 4060 Laptop GPU, driver 616.64,
  Vulkan 1.4.351, Visual Studio 18 Insiders [12515.351], MSVC tool set 14.52.37025 (compiler
  19.52.37035 for x64), Vulkan SDK 1.4.350.0, display 3440×1440. The MSVC build of this tree was
  built, tested and run there, unattended, through `tools\ci_run.bat`.
* **sandbox** – a Linux build of the same sources with g++ 13 and the software rasteriser lavapipe
  (no GPU). Used for development tools that are not part of the deliverable (race sweeps, traces)
  and for early visual checks. Sandbox numbers are never presented as performance results.

The words used below follow the brief: *implemented* = the code is in the tree; *compiled* = built
without errors by MSVC on the device; *executed* = run on the device with the result quoted;
*visually verified* = I looked at the resulting frames (downscaled 1920×1080 captures from the
device) and describe what they show.

---

## 1. Reference review

### What was inspected

`References\Guide.md`, the text of `Gallery.html`, and all 30 frames (`Astra-01..06`,
`Carbon-01..06`, `Fable-01..06`, `Neon-01..06`, `Opus-01..06`), each opened at full resolution.
Frames 01–03 are landscape chase views, 04 a portrait hood view, 05–06 portrait detail views.
My entry is the set `Fable-*` (the frames show the title *Halcyon Ridge*, the red Avocet coupé and
the plate HR 26 AVC). Nothing else of the other entries was looked at: no source, no build, no
project folder. (Their folder names are visible in File Explorer next to mine; the contents were
not opened.) No reference image is used by the game in any form.

Before changing anything, the unmodified first-round build was captured on the device:
`results\baseline\*.bmp`, 18 frames at 1920×1080 from fixed places on the track.

### Observations by entry

Everything in this table is **visible evidence** from the cited frames. Explanations of *why* a
frame looks the way it does are marked as hypotheses in the text after the table.

| Entry | Frames cited | What the frames show | Worth learning |
| --- | --- | --- | --- |
| Astra | `Astra-01`, `Astra-02`, `Astra-03`, `Astra-04`, `Astra-06` | Layered sandstone cliffs, crisp chevron boards, a double centre line and kerbs, distant mountains fading into haze; the tail lamps read as a clear shape from behind (01–03). A clean sky reflection on the hood (04). A wet gallery floor with lamp reflections, but the smoke is a row of separate round puffs (06). | A strong, consistent art direction: every surface has one clear idea, and the car's light signature stays readable at racing distance. |
| Opus | `Opus-01`, `Opus-02`, `Opus-03`, `Opus-05`, `Opus-06` | Dappled tree shadows across road and paint, fine asphalt aggregate with a crack network, natural-looking pines (01). A low sun that does not wash the frame out (02). A rock wall with netting (03). In 01 and 03 the red pool of tail-lamp light on the road is very strong for daylight. Soft launch smoke with tyre marks (05). The gallery exit is blown out (06). | Shade as a pattern of light and dark instead of a flat dark shape – the road stays readable under trees. |
| Carbon | `Carbon-01`, `Carbon-02`, `Carbon-03`, `Carbon-04`, `Carbon-05` | Low-polygon cone and mushroom trees, asphalt relief that is large compared with the tyres, a lens-flare ghost over the car, ring-shaped moiré on the sea (01–03). The sun sits right above the hood (04). Smoke covers half the frame, but the wet road under it mirrors the tree line plausibly (05). | A wet road that reflects the actual scene behind it (the tree line), not a generic gloss – and a warning how quickly a flare ghost over the car hurts readability. |
| Neon | `Neon-01`, `Neon-02`, `Neon-03`, `Neon-04`, `Neon-05`, `Neon-06` | Clean bright haze, almost textureless asphalt, card-like trees, strong tail-lamp bloom; reflector posts along the road give a good sense of depth and speed (01–03). A pixelated hood reflection (04). Oversized cotton-ball particles (05). A well-balanced gallery: the interior is readable and the exit is not blown out (06). | Exposure under cover: the gallery reads clearly at both ends. And small roadside markers as depth cues. |
| Fable (mine) | `Fable-01` … `Fable-06` | Blobby tree crowns and one large hard-edged, undetailed tree shadow; asphalt in the shade is nearly black (01). Sun glare whites out the upper part of the frame, a flare ghost sits on the car, white wavy crack-seal lines look cartoonish, the tail lamps glow as red blobs (02). The back-lit road has a harsh specular sparkle and the car's rear is a red smear (03). The hood view is acceptable; a repair patch is a flat dark rectangle (04). The gallery interior is very dark and the wet patch is a hard-edged black mirror (05). Mottled asphalt (06). | See the next section. |

`Guide.md` gives one hint for my entry: check how tree shadows, glare and the transition under
cover affect the readability of the car and the road. The frames confirm all three.

Hypotheses (not verifiable from still frames): that Opus' shadow pattern comes from alpha-tested
or noise-modulated shadow casters; that Neon's gallery uses a local exposure or fill light; that
the red light pool in `Opus-01`/`03` and my own red blobs come from lamps that are not dimmed in
daylight. I acted only on what I could verify in my own build.

### Shortcomings in my own game: verified, fixed, shown

Each item was first reproduced in the baseline frames of my own first-round build, then fixed,
then re-captured from the same camera with `run.bat --time-trial --shots results\after --rt off`.
The pairs have the same file name in `results\baseline\` (before) and `results\after\` (after).

| # | Shortcoming (reference frame → my baseline frame) | Fix | Before / after pair | What the "after" frame shows (visually verified, device) |
| --- | --- | --- | --- | --- |
| 1 | Hard-edged, solid tree shadows and near-black asphalt in the shade (`Fable-01` → `05_sweeper`, `11_climb`) | Tree shadow casters let light through gaps in the foliage (`shaders\tree_shadow.frag`: world-anchored noise in the light's plane, bark stays solid); shaded surfaces receive ground bounce light (`ambientLight` in `common.glsl`); gentler toe of the tone curve | `05_sweeper.bmp`, `11_climb.bmp` | Dappled shade with sunlit patches; aggregate and road markings stay visible inside the shadow; the car is readable in it. |
| 2 | Flare ghost discs over car and HUD, white glossy crack-seal lines, lamps glowing as red blobs in daylight (`Fable-02`, `Fable-03` → `08_braking_boards`, `01_grid_chase`) | Flare ghosts reduced to 40 % and the halo weakened (`tonemap.frag`); crack sealant is matt bitumen (roughness 0.35 → 0.72) instead of a gloss that turned into white lines against the low sun (`road.frag`); tail lamps are dimmed in daylight and glow only when braking or in the gallery; clear-coat sun glint is clamped (`car.frag`) | `08_braking_boards.bmp`, `01_grid_chase.bmp` | No disc over the gauge or the car; the road ahead shows the wet half of the braking zone instead of white lines; lamps read as lamps. |
| 3 | Under-exposed gallery and a wet patch that is a hard-edged black mirror (`Fable-05` → `06_gallery`, `10_damp_patch`) | Stronger, longer-reaching gallery lamps and bounce light; the wet patch is no longer a decal but comes from the shared water-depth field (damp edges, thin film, deeper centre, reflections by angle) | `06_gallery.bmp`, `10_damp_patch.bmp` | Walls, beams and road surface are readable inside the gallery and the exit is not blown out; the water has soft irregular edges and reflects the scene. |
| 4 | Non-English HUD, menus, gantry text and documentation (`Fable-01`…`06` → every baseline frame with HUD) | All text translated; the font is reduced to Latin capitals, digits and punctuation | `01_grid_chase.bmp`, `14_pause_menu.bmp`, `15_results.bmp`, `16_diagnostics.bmp` | English HUD, control hints, gantry ("START / FINISH"), pause menu, results and diagnostics. |
| 5 | Orange-red paint where the brief asks for glossy deep red | Paint colour of the player's car changed to a deep red; body mesh unchanged (mesh hash `bbe799ec899ed0cb`) | `02_car_rear_quarter.bmp` | Deeper red with the same body. |

---

## 2. What changed in round 2

**Race.** The default mode is a four-car, two-lap race; the solo time trial is `--time-trial` with
its own records file. Staggered two-column grid P1 yellow, P2 green, P3 blue, P4 player; every car
restrained during 3–2–1–GO; per-car ordered gates; position from laps, gates and continuous
progress (finish seam and stacked road sections handled); crossing times interpolated inside a
physics step; penalties; classification by time plus penalties with notes where it differs from the
road order; 30 s grace then DNF; immediate restart; pause stops everything together.

**Cars.** Three new procedurally built cars with their own bodies, glazing, arches, bumpers, lamps
and wheels: Kestrel R (blue, mid-engine), Merlin GT (green, fastback), Wren RS (yellow, hatchback).
Collision box, wheelbase, track and weight distribution of the physics follow each body.

**Rivals.** Racing line, speed profile, tracking and traffic logic as described in the README; the
drivers use the player's vehicle simulation and produce only driving controls. Work done on
robustness in this round, each step measured with full-race sweeps: speed limit of a road-parallel
path for a car that is off the racing line (including the water on that path), smooth limit of a
pass offset by the room to the edge, a road-edge guard in the steering law, brakes that give way to
the steering when a change of line needs lateral grip, yaw-rate tracking.

**Contacts.** Car-to-car solver with oriented boxes, friction, low restitution, equal and opposite
impulses with yaw torque, swept test.

**Water.** One shared water-depth field for rendering, tyre contacts, AI planning and effects;
nine wet zones; smooth wet-grip and partial-aquaplaning model per wheel; tread wetness with drying
and damp tyre tracks; spray (fan, sheet, mist, rings) from each loaded tyre.

**Reflections.** Hybrid renderer: inline ray queries for one-bounce reflections on paint, glass and
water, with acceleration structures for world, trees and all four cars; complete raster fallback
with per-car probes and a mirrored puddle camera; `--rt auto|on|off`, menu entry, reasons, warning.

**HUD and language.** Position, lap, race clock, penalties, gaps, four-marker map, notices, live
results table; everything in English.

**Verification tools inside the game.** `--shots` (race captures in two passes: a scan run finds
the best frame of each situation, an identical second run saves them; plus a staged scene for the
reflection comparison), `--only sequence`, `--window-test`, `--rt-simulate-missing`, the race
benchmark with a state hash and a run-status line.

Difference to the first-round tree (source, shaders, scripts, project files, README): see the
numbers in section 6.

---
## 3. Measured results

### Build (device, executed)

`build.bat Release` and `build.bat Debug` from a tree without intermediates, executables or shader
binaries: both exit code 0, no compiler warning at `/W4`.

```
[build] Visual Studio 18 Insiders [12515.351]: "C:\Program Files\Microsoft Visual Studio\18\Insiders"
[build] MSVC tool set: 14.52.37025
Microsoft (R) C/C++ Optimizing Compiler Version 19.52.37035 for x64
[build] Vulkan SDK: "C:\VulkanSDK\1.4.350.0"
[shaders] 25 shaders and 3 ray-tracing variants compiled
```

### Head-less tests (device, executed)

`tests.bat`: **229 checks in 25 sections, 0 failed** ("ALL TESTS PASSED"), about 13 s. The 13
sections of the first round are unchanged in what they require; sections 14–25 are new. The same
suite also passes in the sandbox build (g++), 229 of 229.

Selected values from the device run:

| Area | Result |
| --- | --- |
| Grid | order P1 YELLOW, P2 GREEN, P3 BLUE, P4 YOU; row pitch 8.00 m (longest car 4.70 m + 2 m required); 1.30 m between the columns including mirrors; closest nose 11.76 m before the line; heading error ≤ 0.02°; cars at rest with wheel loads within 0.1 % of the weight before the countdown; 0.00000 m movement during 3–2–1 with the throttle held |
| Race rules | per-car gates; skipped gate, reverse crossing and a cut from the grid to gate 20 give nothing; same-tick finish separated by 0.00417 s (half a physics step) through interpolation; finish seam and the two sections 54 m apart ranked by distance along the track; +3 s penalty moves the first car across the line to P3; race closes 30.01 s after the player's finish, the rest DNF by distance |
| Pause / restart / recovery | 5 s paused: state hash, tick and race clock unchanged; resume without catch-up burst (1 step in the first frame); R adds 3 s at once and never advances the car, the reset spot is clear of traffic (nearest car 25.2 m), repeated resets gain nothing; an AI car nose-first in the barrier reverses once and drives on after 9.0 s without a reset; an AI car on its roof is reset after 8.5 s with the same penalty, logged, 30 m behind its progress; restart clears clocks, gates, penalties, statistics and puts every car back on its slot |
| Frame-rate independence | the same per-tick inputs at 30 / 60 / 144 FPS: poses, velocities, gates and standings of all four cars are **bit-identical** (state hash `9075b43cceca3483` three times; documented tolerance: none) |
| Clear-air laps, same car, five paired seeds | median flying lap Blue **74.09 s** < Green **77.67 s** < Yellow **85.76 s** (gaps 3.57 s and 8.09 s); 0 of 15 runs with a barrier contact or an off-track excursion; each driver in its own car (seed 1): 74.11 / 77.78 / 85.72 s; engine torque per kilogram of the AI cars within 0.0 % of the player's, shared tyre friction table |
| Five full races, seeds 42–46, test driver in the player's car | every car finishes both laps in 5 of 5; 19 position changes on the road; 10 car contacts in total (hardest closing speed 2.2 m/s, deepest overlap 14 mm); **0 resets, 0 off-track excursions, 0 barrier contact steps**; winners Blue 2, Green 3 (not prescribed); the same seed reproduces the same state hash, another seed gives another race |
| Traffic situations | stalled car on the racing line at 300 m: all three AI cars pass it on both laps without a touch; car parked on the hairpin apex: re-planned, no touch; Green spun in traffic at 334 m: rejoins, hardest contact 0.4 m/s, no reset |
| Contacts | glancing touch at 108 km/h: 19 contact steps, overlap ≤ 8 mm, both cars keep their speed, no spin, momentum conserved to 1e-7; rear-end at 12.7 m/s closing speed: separation at 1.21 m/s, energy removed; a car moving 4.5 m per step sideways is caught by the swept test; squeeze against a wall: overlap < 9 mm, nobody pushed through the wall; four-car pile-up: 508 contact events, all values finite, max overlap 18 mm, the solver never adds energy |
| Water: field | renderer texture and physics sampler differ by 0.00000 mm over 4000 points; the tyre ray casts read the same field (1726 wet hits, 0.00000 mm) |
| Water: braking 80–0 km/h | dry **25.7 m** < damp **29.9 m** < 2 mm film **32.2 m** < 7 mm pool **32.9 m** (+17 % damp, +28 % pooled) |
| Water: grip | falls monotonically with depth (largest step per 0.25 mm: 0.026); partial aquaplaning in 8 mm: grip factor 0.72 at 36 km/h, 0.26 at 162 km/h, never zero |
| Water: split grip, edges | left wheels in 8 mm, right wheels dry: the dry side grips 62 % better and the car yaws 14.3° towards it through the tyre forces alone, yaw rate below 0.29 rad/s; a single wheel over the edge of Z5: grip changes by at most 0.030 per step |
| Water: other cases | tread wetness 0.64 on leaving the water, full dry grip again after 2.5 s; reversing through 9 mm: 71–73 N of drag per wheel; stationary car in a pool: 0.00 N, no drift; airborne wheels report no water; a flying lap through every wet zone: 74.0 s without a barrier contact |
| Spray and tracks | 110 km/h through 4 mm: up to 258 droplets, 156 mist puffs, 149 rings; less water or less speed gives less; nothing from dry, stationary or airborne wheels; reversing throws water; no smoke on a wet contact; four cars in 9 mm for 10 s: peak 2174 of 7000 particles, none refused, no allocation after start-up; 45 s of the race with and without effects: same state hash |
| Rival cars | each collision box fits its body (for example Kestrel R: box 4.40 × 1.96 × 1.19 m, body 4.49 × 1.96 × 1.20 m); front wheels clear the arches at full lock; every pair of cars differs in side silhouette (smallest mean difference 4.2 % of the height after normalising length and height) and in plan outline; four different wheel meshes; generation is reproducible |
| Reflection path selection | each of the 10 simulated missing capabilities leads to the raster path with its reason, for `auto` and `on`; `on` that cannot be honoured always carries a warning; `off` never selects ray tracing; the raster path is never labelled as ray tracing |

### Twenty-race sweep (sandbox, executed)

Development tool `dev/ai_lap` (not part of the deliverable), seeds 42–61, test driver in the
player's car, final AI code: all 80 cars finish, 0 resets, 1–6 car contacts per race. 19 of 20
races have no barrier contact at all; in one (seed 51) the yellow car runs wide in the second
S-bend while being passed on the inside and scrapes the outer barrier for 0.7 s, then continues.
Winners: Green 16, Blue 4. At the start of this session the same sweep showed barrier contacts in
most races (1141 contact steps in eight races); the fixes listed in section 2 brought that down.

### Graphics verification (device, executed)

| Run | Result |
| --- | --- |
| Debug build, validation layers on, race captures at 1920×1080: `--rt off`, `--rt auto`, `--rt on` | exit code 0 each, **0 validation messages** each; "Vulkan validation layers enabled." in each log |
| Debug build, validation layers on, solo views: `--time-trial --shots … --rt off` and `--rt on` | exit code 0, 0 validation messages |
| Same simulation state in both modes | the captures of the raster and the ray-traced run are taken at the same ticks and report the same state hashes (for example tick 190 `68ce1ca85a9535ba`, tick 21612 `0ae9f524afdec97d`, staged reflection scene `b5acfa0bfaba9b5e`); the Debug and the Release build report the same hashes as well; both runs end with the same classification (GREEN 161.924 s, BLUE 162.357 s, YOU 163.639 s, YELLOW 175.612 s, no penalties, no resets) |
| Simulated missing capabilities, Release, each of the 10 names with `--rt on` and with `--rt auto` (20 runs) | exit code 0 each; raster path with the reason named in the log; with `on` additionally "WARNING: ray tracing was requested but is not possible: … The game runs with raster reflections." |
| Raster path without the ray-tracing shader binaries (`*_rt.frag.spv` moved away), `--rt off`, `auto`, `on` | exit code 0 each; `off` does not look for them; `auto` falls back with the reason "the ray-tracing shader binaries (*_rt.frag.spv) were not found"; `on` the same with the warning. The files were moved back afterwards. |
| `--window-test`, Debug build with validation, `--rt auto` | 29 of 29 steps PASS, 0 validation messages |
| `--window-test`, Release build, `--rt off`, `--rt auto`, and `--rt on --time-trial` | 29 of 29 steps PASS each |

What the window test does on the real window (log lines `Window test nn/29 … PASS`): start and
countdown; client area 1280×720, 800×500, 1920×1080; maximise (3440×1369 on this display) and
restore; minimise (nothing drawn, race stands still) and restore; loss of the keyboard focus
(the game pauses) and return; C twice (hood and chase camera); F3 on and off; R (penalties 0 → 1);
Enter (race restarts); pause menu, reflection mode changed three times with the device recreated
each time (auto → on → off → auto, the game stays paused, the race tick does not move); resume;
validation layers silent. After each step the swap chain size equals the client size.
The window is shown without activation so that an unattended run does not take the keyboard
focus; because it therefore never holds the focus, the loss of focus is delivered as the
`WM_KILLFOCUS` / `WM_SETFOCUS` messages the system sends (stated in the log).

### Commands of the brief (device, executed)

`build.bat Release`, `build.bat Debug`, `tests.bat`, `run.bat`, `run.bat --time-trial`,
`run.bat --rt off`, `run.bat --rt on`, `run.bat --benchmark --race --rt off --seed 42`,
`run.bat --benchmark --race --rt on --seed 42` and `run.bat --benchmark` were all run from the
project root. The four interactive commands were started, left running for 12 s with the rivals
racing, closed with a window-close request, and their logs checked: correct mode line ("four-car
race, two laps" / "time trial (solo)"), requested and active reflection path as expected, "Shutting
down (exit code 0, validation messages 0)". `run.bat --rt on --rt-simulate-missing feature-rq`
starts with the raster path and the warning.

### Captures (device, executed and visually verified)

All at 1920×1080, written by the game itself (`--shots`), in `results\` (not under source
control):

| File(s) | Content |
| --- | --- |
| `results\baseline\*.bmp` (18) | the first-round build before any change |
| `results\after\*.bmp` (18) | the same solo views with the current build; before/after pairs by file name (section 1) |
| `results\captures\raster\01_grid_four_cars.bmp`, `…\rt\…` | the grid with all four cars, countdown, reflection path named on screen |
| `…\02_start_first_corner.bmp` | the field after the start |
| `…\03_rival_spray.bmp` | the blue car ahead in the start film with a mist plume behind it; the film mirrors banner, fence and the yellow car |
| `…\04_close_overtake.bmp` | the player's car alongside the yellow hatchback at 136 km/h |
| `…\05_braking_zone_puddle.bmp` | the half-wet braking zone before the first hairpin under braking |
| `…\06_hood_view.bmp` | hood camera behind the blue and the green car |
| `…\07_wet_tyre_tracks.bmp` | just behind the start film: the dark tracks that the wet tyres of all four cars draw on the dry asphalt |
| `…\08_pause_menu.bmp`, `…\09_diagnostics.bmp` | pause menu with the reflection entry; F3 with per-wheel water depth |
| `…\10_finish_table.bmp` | the live results table |
| `…\11_reflection_offscreen_car.bmp` (raster and rt) | **matched pair**: same staged scene, same camera, same state hash; the yellow car stands beyond the top edge of the frame and is seen only as its mirror image in the pool – soft in the raster path (mirrored camera at half resolution), sharp with plate and lamps in the ray-traced path |
| `…\12_reflection_paint_glass.bmp` (raster and rt) | **matched pair**: the blue car's flank and engine cover at a grazing angle, the yellow car over the pool |
| `results\captures\sequence_raster\`, `…\sequence_rt\` (16 each) | consecutive stills 0.1 s apart through the start film |
| `results\captures\hud_1280x720\*.bmp` (9) | HUD, pause menu, diagnostics and both result screens at 1280×720 |

What I looked at and what it showed: every frame of the two capture sets, the before/after pairs,
four consecutive frames of each sequence and the 1280×720 frames, downscaled or cropped. Text is
aligned, complete and unclipped at both sizes (labels of 8–9 px at 1280×720 are small but
legible). In consecutive frames reflections, spray and tyre tracks move steadily; I saw no
flicker between frames, no z-fighting on the water and no reflection detached from its surface.
This is a review of stills, not of video: nobody watched the game in motion in this round (see
section 7).

