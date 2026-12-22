# Costa Sol race and driver verification

All 20 entrants finished the five paired races. The test driver beat Green three times and finished behind Green twice. Blue was quickest on the same car in clear air, followed by Green and Yellow.

## Reproduction

Run `build.bat Release` and `tests.bat` from the project root. For the longer headless study, run `bin\x64\Release\Astra.exe --ai-study` from a batch file and read `ai-study.log`. The two entry points are `runRaceTests()` and `runAIStudy()` in [race_tests.cpp](race_tests.cpp). I also built and ran these functions directly with the VS 2026 x64 compiler using `/std:c++latest /permissive- /utf-8 /W4 /EHsc /O2 /MT` against the same competition, driving, timing, track and physics sources.

## Driver settings

The `skills` table in [driving.cpp](driving.cpp) holds all profile differences. The fourth profile drives the red player car only for automated runs and after the player crosses the finish.

| Driver | Safe speed fraction | Brake margin at 100 km/h | Decision interval | Line variation scale | Maximum throttle | Water cost weight |
|---|---:|---:|---:|---:|---:|---:|
| Blue | 0.97 | 2 m | 0.10 s | 0.08 m | 100% | 1.00 |
| Green | 0.91 | 7 m | 0.20 s | 0.20 m | 89% | 0.60 |
| Yellow | 0.84 | 14 m | 0.32 s | 0.38 m | 76% | 0.10 |
| Test driver | 0.94 | 4 m | 0.15 s | 0.14 m | 95% | 0.65 |

Each driver samples the course at the road mesh spacing, about 1.5 m. The planner compares 11 lateral choices at each sample using distance from the preferred line and the deeper of the two predicted wheel tracks. It smooths the selected offsets and calculates the speed envelope from curvature, banking and shared tyre grip. A backward pass limits braking on the wet or sloped approaches. A forward pass limits acceleration. Both passes continue through the start-line seam.

The driver takes the configured interval to launch and refreshes its target speed at that interval. Feedback for steering, slip, yaw, speed and immediate traffic conflicts runs every 1/120 s. The lookahead in metres is 5 plus 0.49 times speed in m/s. Seeded waves vary the line gradually with distance, with an occasional larger offset for Yellow. Only throttle, braking, handbrake and steering requests go to the common car simulation.

The traffic planner considers both sides and the centre, projected gaps, imminent overlap, space to complete a pass and the other drivers’ intended lanes. Lateral changes are rate limited. A slower or stationary car can be detected far enough ahead to plan a pass on the braking approach. A stuck driver checks behind and attempts to reverse before requesting recovery. An invalid gate requires recovery. The recovery search starts 2 m behind valid progress, checks three lateral positions and looks for approaching traffic. A successful reset costs 3 seconds. No car gains distance from a reset.

## Matched flying laps

All profiles used model 0, the red coupe, at the same solo start. The simulation discarded the standing lap and measured the second lap in seconds. A failed gate, unfinished run, recovery or centre of mass beyond the asphalt edge disqualifies a run from the clean median.

| Driver | Seed 42 | Seed 43 | Seed 44 | Seed 45 | Seed 46 | Median | Failures |
|---|---:|---:|---:|---:|---:|---:|---:|
| Blue | 76.774 | 76.871 | 76.771 | 76.867 | 76.765 | 76.774 | 0 |
| Green | 81.264 | 81.262 | 81.273 | 81.248 | 81.282 | 81.264 | 0 |
| Yellow | 88.459 | 88.410 | 88.595 | 88.465 | 88.358 | 88.459 | 0 |

## Four-car races

The grid starts behind the line in staggered columns with 8 m between cars in the same column. The race clock starts at GO. Each driver must cross the start plane and then complete two sets of 48 gates. The approach counts toward total time only. The table shows total seconds including penalties. No driver incurred a penalty in these runs.

| Seed | Player | Blue | Green | Yellow | Finishes | Passes | Contacts | Off track | Resets |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 42 | 168.456 | 159.080 | 169.836 | 182.524 | 4 | 5 | 0 | 0 | 0 |
| 43 | 167.528 | 159.275 | 169.366 | 182.438 | 4 | 5 | 0 | 0 | 0 |
| 44 | 169.116 | 159.076 | 168.336 | 182.806 | 4 | 4 | 0 | 0 | 0 |
| 45 | 167.534 | 159.275 | 169.326 | 182.544 | 4 | 5 | 0 | 0 | 0 |
| 46 | 169.498 | 159.067 | 168.330 | 182.273 | 4 | 4 | 0 | 0 | 0 |

A pass counts after a pair changes order and the leading car opens 4.8 m of validated progress while both are racing. Lapping a slow car does not change overall order. A contact counts once per pair until the cars have separated for 0.5 s. An off-track incident starts when the car centre crosses the 5.3 m half-width. A tyre on the kerb alone does not count.

A separate development sweep used the same automated grid and `Competition::step` for seeds 0 through 59, including the five seeds above. It recorded 240 finishes and 283 passes, with no contacts, off-track incidents or resets. The stock study runs the smaller paired set. These are deterministic test inputs. A human can still cause impacts or block a lane suddenly.

## Obstacle runs

All three runs used seed 42. The player car started from P4 and received only driving inputs. Each run ended when all three rivals finished, with the player intentionally left on the circuit. Each had three changes of race order, zero contacts, zero off-track incidents and zero resets.

| Player action | Player state at end | Blue | Green | Yellow |
|---|---|---:|---:|---:|
| Hold 12 m/s near the centre | 2,169.6 m at 43.2 km/h | 162.313 s | 170.244 s | 183.161 s |
| Drive to the middle, brake after 60 m and hold | 71.3 m, lateral offset 0.00 m at 0.1 km/h | 162.492 s | 169.951 s | 182.944 s |
| Hold the handbrake from the grid | 15.8 m behind the line at 0.0 km/h | 160.296 s | 169.548 s | 183.646 s |

Early runs showed that a late move to the outside of a corner could send a driver onto the shoulder. The controller now checks projected lateral movement and preserves extra cornering grip for high closing speeds. These changes removed the measured excursions and a glancing contact with the moving obstacle.

## Wet braking approach

For seed 42 on lap one, the study records the first brake application after 1,050 m and the peak water under any tyre from there to the 1,218.21 m hairpin reference point. Distance to the apex measures the available approach, including any coasting and reapplication of throttle.

| Driver | Brake point | Speed there | Distance to apex | Peak water | Apex speed |
|---|---:|---:|---:|---:|---:|
| Test driver | 1,077.3 m | 153.4 km/h | 141.0 m | 7.99 mm | 55.7 km/h |
| Blue | 1,082.5 m | 160.4 km/h | 135.7 m | 1.48 mm | 60.0 km/h |
| Green | 1,087.4 m | 151.6 km/h | 130.8 m | 1.52 mm | 53.8 km/h |
| Yellow | 1,064.2 m | 138.8 km/h | 154.0 m | 2.69 mm | 49.3 km/h |

## Fixed-step and impact checks

The 16 race checks passed. The same seed-42 driver inputs at 30, 60 and 144 simulated render FPS produced exactly 22,263 ticks including the countdown, five passes and zero dropped ticks per run. The checks use zero tolerance within the same executable for finish and best-lap times, rank, car positions, velocities, angular velocities and forward directions. This test exercises the clock without creating a graphics device.

The car solver uses body-sized oriented rectangles on a shared tangent plane, a height separation check, clipped contact points and normal and friction impulses with yaw torque. It substeps close relative translation and iterates rail constraints for pinches. The model approximates body contact and does not simulate panel deformation or the individual mirrors. Tests cover a glancing strike, braking rear-end impact, rail pinch, four-car pileup and a head-on encounter at 68 m/s per car. Additional checks exercise countdown restraint, independent gate starts, pause, recovery, restart, the seam, penalty reclassification, the 30-second cutoff and a backwards-facing driver entering reverse before a penalized reset.

