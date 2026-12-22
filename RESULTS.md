# Round 2 evaluation

[Experiment overview](./README.md) · [Full assignment](./Prompt.md)

The table below records independent checks on clean source copies. See the [Astra report](./Astra/ROUND2.md), [Astra driver study](./Astra/AI.md), [Carbon report](./Gemini/ROUND2.md) and [Neon report](./Neon/ROUND2.md) for model-reported results. Raw captures and logs referenced there remain local. A dash means **unverified**. Use **N/A** only for a condition that cannot apply, and explain why. Keep model-reported measurements separate from independent reruns.

## Build and gameplay checks

| Game | Release | Debug | Tests passed / run | Four-car finish | Wet grip and spray | Raster fallback | RT reflections |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Costa Sol | Pass | Pass | 63 / 63 | Pass (simulation) | — | — | — |
| Halcyon Ridge | — | — | — | — | — | — | — |
| Kromka | — | — | — | — | — | — | — |
| Costa Veloce | Pass | Pass | 40 / 40 | Pass (simulation) | Pass (simulation) | — | — |
| Solaris Corsa | Pass | Pass | 35 / 35 | Pass (simulation) | Pass (simulation) | Selection logic only | — |

For each game, record the tested revision, Windows version, MSVC and Vulkan SDK versions, hardware, driver and any manual changes. Start with clean output directories. Run the following in that game's folder.

```bat
build.bat Release
build.bat Debug
tests.bat
run.bat --time-trial
run.bat --rt auto
```

Verify a complete two-lap race, ordered checkpoints, overtaking, car contact, reset penalties, classification and restart. Check the original time trial separately. Review the English interface at 1280×720 and 1920×1080.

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

| Game | Raster avg FPS | Raster p99 ms | RT avg FPS | RT p99 ms | Evidence and limitations |
| --- | ---: | ---: | ---: | ---: | --- |
| Costa Sol | — | — | — | — | — |
| Halcyon Ridge | — | — | — | — | — |
| Kromka | — | — | — | — | — |
| Costa Veloce | — | — | — | — | — |
| Solaris Corsa | — | — | — | — | — |

Record frame count, median frame time, memory use when available and validation findings in each entry's report. Lower p99 frame time indicates fewer long frames. If the RT request falls back to rasterization, leave RT measurements unavailable and explain the reason. The target of 60 FPS on an RTX 3060-class GPU is a goal until measured.
