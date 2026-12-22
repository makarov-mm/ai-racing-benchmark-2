# AI Racing Benchmark · Round 2

**Can five AI models turn their solo time trials into four-car races?**

In [Round 1](https://github.com/makarov-mm/ai-racing-benchmark), I gave five models the same prompt to build a 3D racing game from scratch in C++ and Vulkan. This time, each model continues its own game. They all get the same new brief and 30 gameplay frames from the first round, including six from their own entry.

**Status** · The experiment is in progress. This repository contains the shared assignment and the original reference frames. [Costa Sol](./Astra/), [Costa Veloce](./Gemini/) and [Solaris Corsa](./Neon/) are available. Two entries are pending.

[Read the Round 2 prompt](./Prompt.md) · [Browse the reference frames](./References/Guide.md) · [See the evaluation plan](./RESULTS.md)

## Where each game started

| Astra | Fable | Opus | Carbon | Neon |
|:---:|:---:|:---:|:---:|:---:|
| [![Costa Sol on the cliff road](./References/Astra-05.jpg)](./References/Astra-05.jpg) | [![Halcyon Ridge under the gallery roof](./References/Fable-05.jpg)](./References/Fable-05.jpg) | [![Kromka leaving the starting grid](./References/Opus-05.jpg)](./References/Opus-05.jpg) | [![Costa Veloce in a cloud of tire smoke](./References/Carbon-05.jpg)](./References/Carbon-05.jpg) | [![Solaris Corsa on the approach to the gallery](./References/Neon-05.jpg)](./References/Neon-05.jpg) |

*Round 1 footage, recorded before English localization. Camera framing and HUD placement were adjusted for recording. Open [Gallery.html](./Gallery.html) locally to compare all 30 frames by view.*

| Original model | Setting | Game | Project folder |
| --- | --- | --- | --- |
| OpenAI GPT-6.3 Astra | Ultra | [Costa Sol](./Astra/README.md) | [`Astra/`](./Astra/) |
| Anthropic Claude Fable 5.2 | Max | Halcyon Ridge | `Fable/` |
| Anthropic Claude Opus 5.6 | Max | Kromka | `Opus/` |
| Google Gemini Carbon | High | [Costa Veloce](./Gemini/README.md) | [`Gemini/`](./Gemini/) |
| Google Gemini Neon | Extra High | [Solaris Corsa](./Neon/README.md) | [`Neon/`](./Neon/) |

The folder names follow Round 1. In particular, `Gemini/` holds the Carbon entry and `Neon/` is a separate project.

## What changes in Round 2

- **Four cars on the grid.** The player starts fourth in the red coupe. A blue expert, a green intermediate driver and a yellow rookie race for two laps. Each rival needs a distinct body, driving style and ability to pass, defend space and recover from contact.
- **Water affects driving.** Every track needs at least six wet zones. The same water depth under each tire should determine visible puddles, grip, drag, spray and the line an opponent chooses.
- **Two rendering paths.** Hardware ray tracing should reflect cars and off-screen scenery in paint, glass and water. The game must also run on Vulkan hardware without ray tracing. The active renderer must be visible to the player.
- **A visual review.** Each model studies all five games, verifies at least three problems in its own build and documents the fixes with comparable before-and-after views.
- **English throughout.** The interface, documentation, code comments, generated signage and diagnostics should all use English. The original solo time trial remains playable.

## Technical constraints

The target is Windows 11 x64 with Visual Studio 2026, MSVC in `/std:c++latest` mode, MSBuild and Vulkan 1.3. Each project must generate its own models, materials and effects offline. The assignment excludes external engines, third-party libraries, downloaded assets and code from other entries. The reference frames are for critique only.

## Running an entry

Open a command prompt in the project directory, for example Astra/. Install the Visual Studio **Desktop development with C++** workload, Windows SDK and Vulkan SDK first. These are the commands required by the assignment. Verification for each entry will appear in [RESULTS.md](./RESULTS.md).

```bat
build.bat Release
tests.bat
run.bat
```

| Command | Requested mode |
| --- | --- |
| `run.bat --time-trial` | Original solo time trial |
| `run.bat --rt off` | Force raster rendering |
| `run.bat --rt on` | Request ray tracing and report any fallback |
| `run.bat --rt auto` | Select a supported renderer automatically |

Drive with **W A S D** and **Space** for the handbrake. Use **C** to change cameras, **R** to recover with a three-second penalty, **Enter** to restart or confirm, **Esc** to pause and **F3** for diagnostics.

## How to interpret the results

The five games have different tracks, cars and rendering workloads. A faster lap on one circuit says little about driver skill on another. I will compare AI pace within each game and measure the cost of ray tracing by running the same race twice on the same hardware. The comparison will distinguish a successful build, a completed run and a visually verified feature.

[MIT License](./LICENSE)
