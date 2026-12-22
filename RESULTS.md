# Round 2 results

[Overview and screenshots](./README.md) · [Assignment](./Prompt.md) · [Astra driver study](./Astra/AI.md)

## Independent checks

These results come from clean source copies. The Astra, Carbon and Neon checks were recorded when those entries were imported. Fable and Opus were rebuilt after their development sessions stopped. Each row links to the model's own report. The reports may refer to local logs, captures and measurement files excluded from this repository.

| Entry | Release x64 | Debug x64 | Headless tests | Four-car finish in simulation | Window checks |
| --- | --- | --- | ---: | --- | --- |
| [Costa Sol](./Astra/ROUND2.md) | Pass | Pass | 63 / 63 | Pass | — |
| [Halcyon Ridge](./Fable/ROUND2.md) | Pass | Pass | 229 / 229 | Pass | 29 / 29 |
| [Kromka](./Opus/ROUND2.md) | Pass | Pass | 140 / 140 | Pass | 48 / 48 |
| [Costa Veloce](./Gemini/ROUND2.md) | Pass | Pass | 40 / 40 | Pass | — |
| [Solaris Corsa](./Neon/ROUND2.md) | Pass | Pass | 35 / 35 | Pass | — |

A dash means no independent window test is recorded here. For each project the build commands are `build.bat Release` and `build.bat Debug`. Run `tests.bat` for the Release checks.

## Claude projects

I used Visual Studio 2026 Insiders, MSVC 19.52.37035, Vulkan SDK 1.4.350.0 and an NVIDIA GeForce RTX 4060 Laptop GPU with driver 616.64. The first sandboxed MSVC run reported C1902. Both clean builds succeeded outside the sandbox with a separate compiler database endpoint. No source changes were required.

- **Halcyon Ridge** — `run.bat --window-test --rt auto` exercised resizing, focus changes, both cameras, recovery, restart and switching reflection modes from the pause menu.
- **Kromka** — `run.bat --selftest --race --rt auto` exercised the starting grid, renderer changes, recovery with a three-second penalty, a race finish and exit through the menu.

Both games presented frames in raster and ray-traced modes. Automatic selection enabled hardware ray tracing. The test machine supports ray tracing, so switching it off manually does not establish how automatic fallback behaves on unsupported hardware.

### Two-lap races

Both suites drove the player's car automatically for seeds 42–46. All 20 starts per game ended in finishes, with no resets. Passes and contacts use each game's own definitions.

| Game | Winners in seed order | Passes | Contacts |
| --- | --- | ---: | ---: |
| Halcyon Ridge | Green, Green, Blue, Blue, Green | 19 | 10 |
| Kromka | Blue, Blue, Blue, Blue, Blue | 20 | 4 |

### Braking from 80 km/h

| Game | Dry | Damp | Water film | Pool |
| --- | ---: | ---: | ---: | ---: |
| Halcyon Ridge | 25.7 m | 29.9 m | 32.2 m at 2 mm | 32.9 m at 7 mm |
| Kromka | 29.0 m | 36.6 m | 44.4 m at 1.5 mm | 49.8 m at 8 mm |

Both simulations increased stopping distance with water depth. The depths and vehicles differ. These tests measure simulated grip. They cannot establish the visual quality of spray or reflections.

## Additional evaluation protocol

The following checks describe how to extend the comparison. No independent paired GPU timing runs are included here.

## Driving and visual evidence

- **Driver skill.** Compare median clean flying laps for the three profiles in the same car over five paired seeds. Record failed laps and the number of usable samples. In five full races, count finishes, passes, contacts, off-track incidents and resets. A fixed finish order would undermine the test.
- **Water.** Compare braking distances from 80 km/h on dry, damp and pooled asphalt. Check a single tire crossing a puddle, residual wet tracks and a rival throwing spray. Verify that stationary or airborne tires stop emitting fresh spray.
- **Rendering.** Check forced raster mode, automatic selection and an RT request. Verify the effective path in diagnostics and inspect matched frames with a reflected car outside the camera view. Record whether fallback was tested on unsupported hardware or simulated by disabling capabilities.
- **Visual changes.** Pair the same camera and track locations before and after each fix. Identify the reference image that motivated the change. Review motion for shimmer, ghosting and exposure changes. Keep raw captures local and publish only selected evidence.

## Performance

Use x64 Release at native 1920×1080. Record CPU, GPU, driver, presentation mode, graphics settings, internal reflection resolution and frame cap. Exclude at least three seconds of warm-up and measure 60 seconds with the limiter disabled. Use the same race, inputs, camera and seed for each pair.

```bat
run.bat --benchmark --race --rt off --seed 42
run.bat --benchmark --race --rt on --seed 42
```

Record frame count, median frame time, memory use when available and validation findings in each entry's report. Lower p99 frame time indicates fewer long frames. If the RT request falls back to rasterization, leave RT measurements unavailable and explain the reason. The target of 60 FPS on an RTX 3060-class GPU is a goal until measured.
