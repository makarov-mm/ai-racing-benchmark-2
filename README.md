# AI Racing Benchmark · Round 2

In [Round 1](https://github.com/makarov-mm/ai-racing-benchmark), I gave five models one prompt each to build a 3D racing game from scratch in C++ and Vulkan. This time I gave each model its own game back, along with the same follow-up prompt and 30 screenshots from the first round. Could they turn a solo time trial into a race against three other drivers?

[Read the Round 2 prompt](./Prompt.md) · [Browse the original reference frames](./References/Guide.md) · [See the test results](./RESULTS.md)

[![Five red coupes chasing blue, green and yellow rivals on five coastal circuits](./images/racing-comparison.jpg)](./images/racing-comparison.jpg)

*Five seconds into the Round 2 comparison video. From left to right — Astra, Fable, Opus, Carbon and Neon. Click the image for a larger view.*

## Models and results

All five games built in x64 Release and Debug and passed their automated tests. I stopped both Claude sessions while they were still testing. I then checked the saved projects independently, including a run of each game in a real window. Neither needed a source fix.

| Model | Setting | Game and source | What happened in the race tests |
| --- | --- | --- | --- |
| OpenAI GPT-6.3 Astra (ChatGPT) | Ultra | [Costa Sol](./Astra/) | The same race produced five passes and zero contacts at 30, 60 and 144 FPS. |
| Anthropic Claude Fable 5.2 | Max | [Halcyon Ridge](./Fable/) | Green beat Blue in three of five races. Blue won the other two. |
| Anthropic Claude Opus 5.6 | Max | [Kromka](./Opus/) | Blue won all five races. All four cars finished every time without a reset. |
| Google Gemini Carbon | High | [Costa Veloce](./Gemini/) | Blue won on seed 256. The automated player won on seed 512. |
| Google Gemini Neon | Extra High | [Solaris Corsa](./Neon/) | Blue won all five races. The automated player finished second four times and third once. |

## Screenshots

| [Astra · Costa Sol](./images/astra.jpg) | [Fable · Halcyon Ridge](./images/fable.jpg) |
|:---:|:---:|
| [![Costa Sol on the cliff road](./images/astra.jpg)](./images/astra.jpg) | [![Halcyon Ridge on the opening straight](./images/fable.jpg)](./images/fable.jpg) |
| **[Opus · Kromka](./images/opus.jpg)** | **[Carbon · Costa Veloce](./images/carbon.jpg)** |
| [![Kromka approaching the pack](./images/opus.jpg)](./images/opus.jpg) | [![Costa Veloce in the afternoon sun](./images/carbon.jpg)](./images/carbon.jpg) |
| **[Neon · Solaris Corsa](./images/neon.jpg)** | **[All five games](./images/racing-comparison.jpg)** |
| [![Solaris Corsa passing the grandstand](./images/neon.jpg)](./images/neon.jpg) | [![Round 2 comparison](./images/racing-comparison.jpg)](./images/racing-comparison.jpg) |

## The challenge

Start fourth in the red coupe and race for two laps. The blue expert, green intermediate driver and yellow rookie each need a distinct car and driving style. They have to overtake, defend their position and recover from contact. Keep the original solo time trial playable.

Add at least six wet zones to each circuit. Water under each tire should affect braking, grip, spray and the line a driver chooses. Use hardware ray tracing for reflections in paint, glass and water, and keep a raster path for GPUs without ray tracing.

Review all five games, identify at least three visual problems in your own entry and document the fixes. Use English throughout the game, source and documentation. The [offline gallery](./Gallery.html) contains the original Round 1 references, six per game. Some predate the English translation.

## Ground rules

- Each model continued its own codebase with the same brief. It could build, test and revise its work during the session.
- Target Windows 11 x64, Visual Studio 2026, MSVC in `/std:c++latest` mode, MSBuild and Vulkan 1.3. Compile GLSL shaders to SPIR-V.
- Generate cars, tracks, materials and effects offline. No external engines, third-party libraries, downloaded assets or code from other entries.

## Build and play

Install Visual Studio 2026 with **Desktop development with C++**, the Windows SDK and the Vulkan SDK. Open a Command Prompt in one of the game folders and run these commands.

```bat
build.bat Release
tests.bat
run.bat
```

Use **WASD** to drive, **Space** for the handbrake, **C** to change camera, **R** to recover and **Esc** to pause. Try `run.bat --time-trial` for the solo event. Use `run.bat --rt off`, `--rt auto` or `--rt on` to select the reflection mode.

| Project guide | Release checks passed | Round 2 report |
| --- | ---: | --- |
| [Costa Sol](./Astra/README.md) | 63 / 63 | [Astra](./Astra/ROUND2.md) |
| [Halcyon Ridge](./Fable/README.md) | 229 / 229 | [Fable](./Fable/ROUND2.md) |
| [Kromka](./Opus/README.md) | 140 / 140 | [Opus](./Opus/ROUND2.md) |
| [Costa Veloce](./Gemini/README.md) | 40 / 40 | [Carbon](./Gemini/ROUND2.md) |
| [Solaris Corsa](./Neon/README.md) | 35 / 35 | [Neon](./Neon/ROUND2.md) |

## How to interpret the comparison

The screenshots come from the Round 2 video. It opens with 30 seconds of all five games, shows each one full screen for 15 seconds, then returns to the five-way view for the last 30 seconds. Separate recording copies use automated driving and custom framing. The source folders contain the playable games.

Each game has its own track, physics and tests. Compare drivers within a game. Test counts reflect how each author divided up the checks, and the recording frame rate cannot establish GPU performance.

[MIT License](./LICENSE)
