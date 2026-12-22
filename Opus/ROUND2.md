# Round 2: four cars, wet asphalt, hardware ray tracing

Entry: **Kromka** (prefix `Opus` in the reference pack). README.md explains how to use the game; this file records the review, the changes, the measurements and what remains open.

## 1. Reference review

All 30 frames were opened at full size. "Visible" is what the picture shows; "Guess" is a hypothesis that a still frame cannot prove.

| Entry | Frames cited | Visible | Lesson taken | Avoided |
|---|---|---|---|---|
| Astra | Astra-01, Astra-05, Astra-06 | Crisp white edge lines, saturated red and white kerbs on both sides and chevron boards draw every bend. In Astra-06 the water effect is a row of opaque white balls. | Edge paint and kerbs must carry the shape of the corner. | Opaque spray sprites |
| Fable | Fable-03, Fable-05 | Lit brake lamps have a clear halo and are readable in daylight at a distance. In Fable-05 lamps are mirrored in wet asphalt, but the pool ends in a hard rectangle. | Brake lamps are information for the driver behind; wet asphalt should mirror them. | Straight pool borders |
| Opus (own) | Opus-02, Opus-04, Opus-06 | The low sun in Opus-02 with its glow, long shadows and glitter on the road gives the frame depth; in Opus-04 the tree line is mirrored legibly on the bonnet. The weaknesses are listed in section 2. | Light direction and legible mirror images are the strength of this game: changes of exposure and reflections must not cost them. | Cream-white gallery exit (Opus-06) |
| Carbon | Carbon-01, Carbon-03, Carbon-05 | The wet stretch in Carbon-05 mirrors the tree line across the lane and reads as wet at a glance; kerbs in Carbon-03 frame the whole S-bend. The asphalt relief in Carbon-01 looks as large as cobbles next to the tyres. | A pool is recognised by the picture in it, not by its colour. | Oversized relief, smoke slabs that hide the car |
| Neon | Neon-02, Neon-05, Neon-06 | In Neon-06 the gallery floor, the lit walls and the landscape beyond the exit are readable together; edge lines in Neon-02 hold up to the vanishing point. Smoke in Neon-05 consists of separate balls. | Exposure in the gallery has to keep the road outside. | Ball-shaped smoke |

Guesses that were not used as facts: the frame rates of the other games, whether their reflections are planar, screen-space or probes, and the cause of the balls in the smoke.

## 2. Shortcomings of the Round 1 build

Verified in my own Round 1 build on the RTX 4060 with the capture tour before anything was changed. The same cameras were used afterwards.

| # | Visible in the reference | What the build showed | Fix |
|---|---|---|---|
| S1 | Opus-06: the gallery exit is cream white, road texture and paint are lost | Exposure adapted to the dark gallery clipped the sunlit road beyond the portal | Shorter exposure of the bright region while the eye is adapted to the dark gallery, weaker compensation of the exposure, faster closing of the eye |
| S2 | Opus-01, Opus-03: no rear tyres, a black void under the bumper, the car seems to float | The rear apron hid the tyres; fins of the diffuser hung below the hull | New tail section with visible tyre shoulders and floor, shorter matt fins |
| S3 | Opus-03: crimson pool on the road under braking | The brake lamps lit the sunny asphalt as if it were night | Lamp light scaled with the light of the surroundings; lenses and halo carry the signal instead |
| S4 | Opus-02, Opus-03: pale, thin edge lines, washed-out kerbs | Paint too close to the asphalt in brightness, too much wear | Wider and brighter lines; saturated, matt kerb paint that keeps its colour against the low sun; wear only in places |
| S5 | Opus-01: a dense black net of cracks | Too many cracks with too much contrast | Fewer, thinner cracks with less contrast |
| S6 | Opus-03: the guard rail is strongly blue in the shade | Steel mirrored the blue sky too clearly | Rougher galvanised steel |

Before and after, same cameras, 1920×1080, folder `results\captures\before_after`: `gallery` (S1), `start` (S2), `hairpin` (S4, S5), `pass` (S4, S6). S3 was rechecked in motion, see section 5.

## 3. Changes

- **Race.** Four-car race by default, staggered grid, 3-2-1-GO, gates and laps per car, live order, gaps, penalties, results table with a 30 s limit, DNF. The time trial remains with its own records.
- **Cars.** Three new cars with their own profiles, glass, lamps, wheels, hulls and wheelbases; the Merrow 265 keeps its shape and is now deep red.
- **Drivers.** Racing line and speed plan with water, look-ahead steering, traffic prediction, passing corridors, bounded recovery. Same vehicle model for everybody.
- **Contacts.** Oriented hulls, swept test, impulses with friction and yaw torque, stable separation.
- **Water.** One depth field for picture, tyres, drivers and spray; wet tyres, dark tracks, wakes, three kinds of spray.
- **Reflections.** Ray queries on lacquer, glass and standing water, complete raster fallback, runtime switch.
- **Interface.** Race status, four marker shapes on the map, countdown above the start arch, start lights that follow it, messages that stack, F3 table with water depth per wheel, menu with the requested and the active reflection mode.
- **Language.** Everything is English; the search for Cyrillic is described in section 6.

Kept: title, track geometry, cameras, keys, records of the time trial, physics of the Merrow (the reference values of Round 1 are still part of the tests and did not change).

## 4. Measured results

22 December 2026. AMD Ryzen 9 7940HX, 31 GB RAM, NVIDIA GeForce RTX 4060 Laptop GPU, driver 616.64, Windows 11 Pro 10.0.26300, mains power. Visual Studio 2026 (18 Community), MSVC 14.52.37025, Windows SDK 10.0.28000.0, Vulkan SDK 1.4.350.0, glslc.

### Performance

Four-car race, seed 42, chase camera, Release, 1920×1080, 4× MSAA, shadow maps 2048, present mode IMMEDIATE, no limiter, validation off, 6 s warm-up excluded.

| | Raster (`--rt off`) | Ray traced (`--rt on`) |
|---|---:|---:|
| Active path | cube maps and mirrored view | ray queries at 1920×1080 |
| Measured time, frames | 60.01 s, 10,686 | 60.01 s, 7,299 |
| Average FPS | 178.1 | 121.6 |
| Frame time median / p99 / worst | 5.651 / 7.021 / 7.789 ms | 7.943 / 11.032 / 12.219 ms |
| GPU time per frame | 5.603 ms | 8.208 ms |
| of which reflections | 0.833 ms | 3.313 ms |
| Structure update, instances | none | 0.236 ms, 6,771 instances |
| Video memory of the game | 940 MB | 1,229 MB |
| Passes, contacts, frames with water under a tyre | 3, 0, 13 % | 3, 0, 13 % |
| Simulation fingerprint at tick 7800 | `1090e97b50d3ab4b` | `1090e97b50d3ab4b` |
| Lost physics steps, log errors, warnings | 0, 0, 0 | 0, 0, 0 |

Tables: `results\benchmark\race_raster.csv` and `race_raytraced.csv`. The time trial benchmark (orbiting camera, ray traced) gives 140.8 FPS on average, median 7.003 ms, p99 9.213 ms; Round 1 had 207.6 FPS, 4.72 ms and 6.98 ms with raster reflections, one car and a dry road.

The target of 60 FPS is met in both modes on this computer. An RTX 3060 was not available.

### Driving model

| | Value |
|---|---|
| 0–100 and 0–200 km/h, top speed | 5.39 s, 16.8 s, 258 km/h |
| 100–0 km/h on dry asphalt, wet asphalt, gravel, grass | 43.5, 65.6, 63.5, 78.1 m |
| 80–0 km/h on dry, damp, 1.5 mm film, 8 mm pool | 29.0, 36.6, 44.4, 49.8 m |
| Grip kept in 8 mm of water at 36 and 144 km/h | 62 %, 23 % |
| Braking with the left wheels in water | the car turns 6.4° towards the dry side |

### Drivers

Same car, clear air, five paired seeds, flying lap:

| Profile | Median | Clean runs |
|---|---:|---:|
| Blue, Expert | 83.427 s | 5 of 5 |
| Green, Intermediate | 86.613 s | 5 of 5 |
| Yellow, Rookie | 91.762 s | 5 of 5 |

The same driver needs 83.41 to 83.47 s in all four cars: the gap comes from the profile, not from the vehicle.

Five complete races with the physics-driven test driver in the player's car (`tests.bat`):

| Seed | Finishers | Passes | Contacts | Off track | Resets | Blue | Green | Player | Yellow |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 42 | 4 | 4 | 0 | 0 | 0 | 173.3 s | 178.8 s | 183.0 s | 188.9 s |
| 43 | 4 | 4 | 0 | 0 | 0 | 176.4 s | 178.7 s | 180.3 s | 189.2 s |
| 44 | 4 | 4 | 1 (1.2 m/s) | 0 | 0 | 173.2 s | 179.0 s | 182.8 s | 188.0 s |
| 45 | 4 | 4 | 2 (3.4 m/s) | 0 | 0 | 173.2 s | 179.1 s | 179.5 s | 188.4 s |
| 46 | 4 | 4 | 1 (1.1 m/s) | 0 | 0 | 173.2 s | 179.2 s | 179.8 s | 188.9 s |

A player who crawls at 8 m/s, or stands in the S-bend, at the hairpin apex, on the climb, across the gallery or in the braking zone, is passed by all rivals: six cases, one touch at 0.3 m/s, no reset.

## 5. Verification

All of it ran on the laptop with `scripts\check.bat` and the final sources: first the clean Release build and the benchmarks, then the other steps. The summaries are `results\logs\check_benchmark.txt` and `check.txt`.

| Step | Command | Result |
|---|---|---|
| Clean Release build | `build.bat Release clean` | 0 warnings, 0 errors |
| Clean Debug build | `build.bat Debug clean` | 0 warnings, 0 errors |
| Copy in a folder with spaces | `build.bat Release`, `tests.bat` | passed |
| Headless tests | `tests.bat` | 140 checks, 0 failed: the 52 of Round 1 and 88 new ones |
| Window self-test, time trial | `run.bat --selftest` | 39 of 39 |
| Window self-test, race, ray traced | `run.bat --selftest --race` | 48 of 48 |
| Window self-test, race, forced raster | `run.bat --selftest --race --rt off` | 48 of 48 |
| Debug with synchronisation validation, time trial and race | `Kromka.exe --selftest [--race] --validation` | 39 of 39 and 48 of 48, no validation message |
| Reflection modes and missing capabilities | `run.bat --check-graphics --rt auto\|on\|off`, `--simulate-missing NAME` | 14 of 14 as expected, table below |
| Raster without `trace_*.spv` | copy of the game without these files | `--rt off` unaffected, `--rt on` falls back with a reason |
| Captures | `run.bat --captures`, `run.bat --captures --race --rt off\|on --seed 42` | 13 and 2 × 23 pictures |
| Benchmarks | `run.bat --benchmark`, `run.bat --benchmark --race --rt off\|on --seed 42` | section 4 |

The window self-tests press keys through Windows messages and cover the grid, the countdown, pause, both cameras, F3, recovery with penalty, restart, switching the reflection mode in the menu while the race is frozen, resizing (1280×720, 900×640, 1920×1080), minimising, full screen, loss of focus, the finish and the results table.

**Frame rate independence.** The same controls at 30, 60 and 144 frames per second give identical positions, for the solo car and for four cars after 45 s: difference 0.000000 m. The tolerance of the test is zero.

**Rendering never touches the race.** The capture runs in both modes print the tick and a hash of the complete simulation next to each picture; all 23 pairs are equal. So are the fingerprints of the benchmarks.

| Case | Active mode | Reason shown |
|---|---|---|
| `auto`, `on` | ray traced, 6,615 instances | |
| `off` | raster, device without ray tracing part | |
| `extensions`, `ray-query`, `deferred-host` | raster | name of the missing extension |
| `features`, `device-address` | raster | name of the missing feature |
| `limits`, `procedures`, `memory` | raster | what is too low or missing |
| `shaders` | raster | name of the missing file |
| `build` (failure in the middle of the setup) | raster, partial resources released | the error |
| `device-lost` (after some seconds of tracing) | device created again, raster | device lost |

**Motion.** Four scenes of 60 consecutive frames (corner with pool, gallery, bonnet view in the forest, spray behind a car at 158 km/h) were rendered in both modes as in the running game. The share of pixels that change for a single frame only is a measure of flicker:

| Scene | Raster | Ray traced |
|---|---:|---:|
| Corner with pool | 2.29 % | 2.28 % |
| Gallery | 0.81 % | 0.80 % |
| Bonnet view | 4.82 % | 5.26 % |
| Spray | 2.86 % | 2.82 % |

A map of these pixels shows them on trees, rocks, barriers and patches of sunlight that rush past. In the bonnet view the traced mirror images of the trees are sharper than those of the cube map and therefore change a little more. No ghosts, no clipped rivals and no bright flashes in the spray were seen; the filter uses no earlier frames. The drive out of the gallery was checked in 80 consecutive frames on a software renderer: the exposure follows without a jump.

**Problems found by looking at the pictures and films, and fixed:**

- Leaves sparkled in reflected pools: up to four rays are now used where leaves are met.
- The sun was a hard white disc in front of the clouds, and the shading made for the gallery exit greyed the sky around it everywhere. It now acts only in the gallery, and clouds scatter the light of the disc into a glow.
- With ray tracing, a lamp mirrored in the bonnet had a square halo: the blurred part of the reflection is now magnified with a cubic filter.
- Spokes stood still at 150 km/h: the four samples of a pixel now see a fast wheel at different moments, so the spokes blur.
- The start lights stayed red at GO: they now light up in pairs with 3, 2, 1 and turn green.
- The sun flare stayed for a moment after a cut, a gap jumped to zero for cars closer than 8 m, the countdown digit covered the start sign, map markers lay below the player's arrow.

**A test that depended on the load of the computer.** In one run another program was using the graphics card and the Debug self-test missed "Braking to a stop" (1.2 m/s left instead of less than 0.5). Frames of up to 0.1 s had shifted the key presses of the script, so the car was faster than planned when braking began. A replay without a window reproduced it. Script and game now advance by at most 1/30 s per frame in the self-test: no miss in 1,200 replays with random frame lengths. The limits of the check are those of Round 1.

## 6. Language

All 216 project files were searched for Cyrillic letters in contents, names and escaped forms (`\u04xx`, UTF-8 bytes): none left, no exceptions needed. The game title, the plates (M 265 KR, V 040 LN, S 280 GT, I 016 SK) and place names use Latin letters. The built-in font covers every character that the game prints, including ×, °, —, ← and →. Text was checked for clipping at 1280×720 and 1920×1080 in the race display, the menu, F3 and the results table.

## 7. Local results

The folder `results` stays out of source control, like `bin`, `build`, logs, CSV files and the reference pack (`.gitignore`). The project folder is not a git repository; the final comparison was made against a copy of the Round 1 sources: 193 files changed, 11,664 lines added and 3,991 removed, no binary files. `Prompt.md`, `Gallery.html` and `References` are unchanged.

`results\captures\race_raytraced`, 1920×1080, in brackets the requested view:

`grid` (grid with all four cars), `grid_front`, `launch`, `spray_side`, `hood` (hood view), `overtake` and `overtake_side` (close overtake: blue passes yellow), `corner_puddle`, `gallery`, `gallery_exit`, `braking_puddle` (braking-zone puddle), `spray_hairpin`, `spray` (another car throwing spray), `diagnostics`, `wet_tracks`, `player_passes`, `finish_table`, `final_table` (finish table), `penalty_table` (a penalty changes the order), `hidden_car`, `hidden_car_context`, `gallery_hood`, `gallery_paint`.

`results\captures\race_raster` has the same names at the same ticks (`states.txt` in both folders). `hidden_car` is the required test: the yellow car stands outside the picture and is visible in the pool; `hidden_car_context` shows where it is. For the last four pictures the cars were placed by the script, all others come from the running race. `interface` contains the menu, the finish of the time trial and F3 with live times. The player's car is driven by the test driver of the benchmark.

## 8. State of the features

| Feature | Implemented | Compiled | Executed on the RTX 4060 | Looked at |
|---|---|---|---|---|
| Four-car race, rules, results, time trial | yes | yes | yes | yes |
| Drivers, contacts, recovery | yes | yes | yes, headless and in the game | yes |
| Water, wet tyres, spray, tracks, wakes | yes | yes | yes | yes |
| Ray-traced reflections | yes | yes | yes | yes, stills and consecutive frames |
| Raster reflections | yes | yes | yes | yes, stills and consecutive frames |
| Fallback after a missing capability | yes | yes | yes, simulated | menu and log text |
| Fallback after a lost device | yes | yes | yes, simulated once | no |

## 9. Open points

- Only one computer was available. Not verified: RTX 3060, AMD and Intel cards, a graphics card that really lacks ray tracing, a real device loss.
- The race was driven by the computer drivers, the test driver and key messages. Nobody has judged the feel of the race with a real keyboard since the changes.
- Ray-traced hits do not trace a second bounce; particles, grass and moving leaves are missing in traced reflections.
- In raster mode only the nearest pools mirror the scene and paint reflections lag a few frames.
- `auto` does not judge the speed of the graphics card.
