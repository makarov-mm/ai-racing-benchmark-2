#include "core/Math.h"
#include "core/Types.h"
#include "core/PathUtil.h"
#include "track/Track.h"
#include "physics/VehiclePhysics.h"
#include "game/AiConfig.h"
#include "game/RaceManager.h"
#include "game/Camera.h"
#include "effects/EffectsSystem.h"
#include "render/Renderer.h"
#include "platform/Win32App.h"

#include <iostream>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <vector>
#include <array>
#include <string>
#include <algorithm>
#include <cstdio>
#include <cctype>
#include <shellapi.h>

using namespace sc;

namespace {

struct CliArgs {
    LaunchOptions opts{};
    bool verifyShots = false;
    bool verifyMatchedRt = false;
    bool smokeOnly = false;
    std::string verifyDir;
};

std::string toLowerCopy(std::string s) {
    for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

CliArgs parseCommandLine() {
    CliArgs args;
    int argc = 0;
    LPWSTR* argv = CommandLineToArgvW(GetCommandLineW(), &argc);
    if (!argv) return args;

    auto toUtf8 = [](const wchar_t* w) {
        if (!w) return std::string{};
        int n = WideCharToMultiByte(CP_UTF8, 0, w, -1, nullptr, 0, nullptr, nullptr);
        std::string s(static_cast<size_t>(std::max(0, n - 1)), '\0');
        if (n > 1) WideCharToMultiByte(CP_UTF8, 0, w, -1, s.data(), n - 1, nullptr, nullptr);
        return s;
    };

    for (int i = 1; i < argc; ++i) {
        std::string a = toLowerCopy(toUtf8(argv[i]));
        if (a == "--time-trial") {
            args.opts.gameMode = GameMode::TimeTrial;
        } else if (a == "--race") {
            args.opts.gameMode = GameMode::Race;
            args.opts.benchmarkRace = true;
        } else if (a == "--benchmark") {
            args.opts.benchmarkMode = true;
        } else if (a == "--rt" && i + 1 < argc) {
            std::string v = toLowerCopy(toUtf8(argv[++i]));
            if (v == "on") args.opts.rtMode = RtModeRequest::On;
            else if (v == "off") args.opts.rtMode = RtModeRequest::Off;
            else args.opts.rtMode = RtModeRequest::Auto;
        } else if (a == "--simulate-no-rt") {
            args.opts.simulateNoRt = true;
        } else if (a == "--seed" && i + 1 < argc) {
            args.opts.seed = static_cast<uint64_t>(std::strtoull(toUtf8(argv[++i]).c_str(), nullptr, 10));
        } else if (a == "--width" && i + 1 < argc) {
            args.opts.windowWidth = std::clamp(std::atoi(toUtf8(argv[++i]).c_str()), 640, 3840);
        } else if (a == "--height" && i + 1 < argc) {
            args.opts.windowHeight = std::clamp(std::atoi(toUtf8(argv[++i]).c_str()), 360, 2160);
        } else if (a == "--duration" && i + 1 < argc) {
            args.opts.benchmarkSeconds = std::clamp(static_cast<float>(std::atof(toUtf8(argv[++i]).c_str())), 3.0f, 300.0f);
        } else if (a == "--verify-shots" && i + 1 < argc) {
            args.verifyShots = true;
            args.verifyDir = toUtf8(argv[++i]);
        } else if (a == "--verify-matched-rt" && i + 1 < argc) {
            args.verifyMatchedRt = true;
            args.verifyDir = toUtf8(argv[++i]);
        } else if (a == "--smoke-only") {
            args.smokeOnly = true;
        }
    }
    LocalFree(argv);
    return args;
}

void attachParentConsoleIfPresent() {
    if (AttachConsole(ATTACH_PARENT_PROCESS)) {
        FILE* f = nullptr;
        freopen_s(&f, "CONOUT$", "w", stdout);
        freopen_s(&f, "CONOUT$", "w", stderr);
    }
}

double querySeconds(LARGE_INTEGER freq) {
    LARGE_INTEGER now{};
    QueryPerformanceCounter(&now);
    return static_cast<double>(now.QuadPart) / static_cast<double>(freq.QuadPart);
}

void collectCarPosesAndObstacles(const RaceManager& race, float alpha,
                                 std::array<VehicleRenderPose, RaceManager::MAX_CARS>& outPoses,
                                 std::vector<CameraCarObstacle>& outRivals) {
    int n = race.activeCarCount();
    outRivals.clear();
    for (int i = 0; i < n; ++i) {
        outPoses[static_cast<size_t>(i)] = race.car(i).interpolatedPose(alpha);
        if (i > 0) {
            const auto& vp = race.car(i).params();
            CameraCarObstacle obs;
            obs.position = outPoses[static_cast<size_t>(i)].position;
            obs.orientation = outPoses[static_cast<size_t>(i)].orientation;
            obs.halfWidth = vp.width * 0.5f;
            obs.halfLength = vp.length * 0.5f;
            obs.height = vp.height;
            outRivals.push_back(obs);
        }
    }
}

void stepAllEffects(const Track& track, const RaceManager& race, EffectsSystem& fx, float dt) {
    for (int i = 0; i < race.activeCarCount(); ++i) {
        fx.updateCar(track, i, race.car(i), dt);
    }
    fx.simulateParticles(dt);
}

} // namespace

int WINAPI wWinMain(HINSTANCE hInstance, HINSTANCE, PWSTR, int) {
    CliArgs cli = parseCommandLine();
    const bool automated = cli.opts.benchmarkMode || cli.verifyShots || cli.verifyMatchedRt || cli.smokeOnly;
    if (automated) {
        attachParentConsoleIfPresent();
    }

    int winW = cli.opts.windowWidth;
    int winH = cli.opts.windowHeight;
    if (!automated) {
        int scrW = GetSystemMetrics(SM_CXSCREEN);
        int scrH = GetSystemMetrics(SM_CYSCREEN);
        if (scrW < 1920 || scrH < 1080) {
            winW = std::min(1600, scrW - 80);
            winH = std::min(900, scrH - 100);
        }
    }

    Win32App app;
    std::wstring title = cli.opts.benchmarkMode
        ? L"Solaris Corsa - Race Benchmark (Vulkan 1.3)"
        : (cli.opts.gameMode == GameMode::TimeTrial
            ? L"Solaris Corsa - Costa Solare Time Trial"
            : L"Solaris Corsa - Costa Solare 4-Car Race");
    if (!app.create(hInstance, title, winW, winH)) {
        MessageBoxW(nullptr, L"Failed to create Win32 window.", L"Solaris Corsa", MB_ICONERROR);
        return 1;
    }

    // Build shared coastal mountain track, 4-car race manager, effects, and camera
    Track track;
    track.build();

    RaceManager race;
    race.init(track, resolveAssetPath("records_race.dat"), resolveAssetPath("records_timetrial.dat"));
    race.startNewRace(track, cli.opts.gameMode, cli.opts.seed);

    EffectsSystem effects;
    effects.clearAll(cli.opts.seed ^ 0x5EEDEFEC75ULL);

    GameCamera camera;
    camera.snapToVehicle(race.playerCar().interpolatedPose(1.0f));

    Renderer renderer;
    if (!renderer.init(app.hwnd(), hInstance, track, cli.opts.benchmarkMode,
                       cli.opts.rtMode, cli.opts.simulateNoRt)) {
        MessageBoxW(nullptr,
                    L"Failed to initialize Vulkan 1.3 renderer.\nVerify a Vulkan 1.3 GPU driver is installed and shaders/ exists next to SolarisCorsa.exe.",
                    L"Solaris Corsa - Vulkan Error", MB_ICONERROR);
        app.destroy();
        return 2;
    }

    if (automated) {
        std::cout << "[INIT] GPU: " << renderer.gpuName()
                  << " | Driver: " << renderer.driverVersionString()
                  << " | RT Req: " << rtRequestName(renderer.settings().rtRequested)
                  << " | RT Eff: " << rtEffectiveName(renderer.rtResolution().effective)
                  << " | Reason: " << renderer.rtResolution().reason << "\n" << std::flush;
    }

    LARGE_INTEGER qpcFreq{};
    QueryPerformanceFrequency(&qpcFreq);
    double prevTime = querySeconds(qpcFreq);
    double startTime = prevTime;

    float fpsSmoothed = 60.0f;
    float frameMsSmoothed = 16.67f;
    bool showDiagnostics = false;
    int pauseSel = 0;
    bool pauseGraphicsSubmenu = false;

    std::array<VehicleRenderPose, RaceManager::MAX_CARS> carPoses{};
    std::vector<CameraCarObstacle> rivalObstacles;
    rivalObstacles.reserve(4);

    // Benchmark setup: Real 4-car 120 Hz simulation race (all 4 cars, wet zones, spray enabled!)
    constexpr double BENCH_WARMUP_SEC = 3.0;
    double benchElapsed = 0.0;
    struct BenchSample {
        double frameMs;
        float asMs;
        float rtMs;
        uint32_t particles;
    };
    std::vector<BenchSample> benchSamples;
    if (cli.opts.benchmarkMode) {
        benchSamples.reserve(12000);
        GameMode bMode = (cli.opts.gameMode == GameMode::TimeTrial && !cli.opts.benchmarkRace)
            ? GameMode::TimeTrial : GameMode::Race;
        AiSkillProfile benchPlayer = aiProfileForArchetype(CarArchetype::PlayerRed);
        race.setPlayerAutopilot(true, &track, &benchPlayer, cli.opts.seed);
        race.startNewRace(track, bMode, cli.opts.seed);
        // Advance past countdown silently so benchmark measures full live racing immediately from GO!
        ControlInput idle{};
        for (int t = 0; t < 386; ++t) race.stepFixed(track, idle);
        effects.clearAll(cli.opts.seed ^ 0x5EEDEFEC75ULL);
        camera.snapToVehicle(race.playerCar().interpolatedPose(1.0f));
        renderer.requestFullCubemapRefresh();

        const auto rd = renderer.rtDiagnostics();
        std::cout << "========================================================================\n"
                  << " Solaris Corsa --benchmark (" << (bMode == GameMode::Race ? "4-Car Race" : "Time Trial") << ")\n"
                  << " GPU          : " << renderer.gpuName() << " (Driver " << renderer.driverVersionString() << ")\n"
                  << " Resolution   : " << renderer.width() << " x " << renderer.height() << "\n"
                  << " RT Mode      : Req=" << rtRequestName(renderer.settings().rtRequested)
                  << " -> Eff=" << rtEffectiveName(renderer.rtResolution().effective) << "\n"
                  << " RT Status    : " << renderer.rtResolution().reason << "\n";
        if (renderer.rtEnabled()) {
            std::cout << " RT Internal  : " << rd.internalWidth << " x " << rd.internalHeight
                      << " | TLAS Instances: " << rd.totalInstanceCount << "\n";
        }
        std::cout << " Present Mode : " << renderer.presentModeName() << " | Seed: " << cli.opts.seed << "\n"
                  << " Warmup       : " << BENCH_WARMUP_SEC << " s, Measurement: " << cli.opts.benchmarkSeconds << " s\n"
                  << "========================================================================\n" << std::flush;
    }

    int verifyStep = 0;
    int verifyFrameInStep = 0;
    int smokeFrames = 0;

    bool running = true;
    while (running) {
        if (!app.pumpMessages()) {
            running = false;
            break;
        }

        uint32_t newW = 0, newH = 0;
        if (app.consumeResize(newW, newH)) {
            renderer.handleResize(newW, newH);
        }

        if (app.consumeFocusLost() && !automated) {
            if (race.state() == RaceState::Countdown || race.state() == RaceState::Racing) {
                race.setPaused(true);
                pauseSel = 0;
                pauseGraphicsSubmenu = false;
            }
        }

        double now = querySeconds(qpcFreq);
        double frameDt = now - prevTime;
        prevTime = now;
        double elapsedTotal = now - startTime;

        if (frameDt > 0.0001) {
            float curMs = static_cast<float>(frameDt * 1000.0);
            float curFps = static_cast<float>(1.0 / frameDt);
            frameMsSmoothed = lerpf(frameMsSmoothed, curMs, 0.12f);
            fpsSmoothed     = lerpf(fpsSmoothed, curFps, 0.12f);
        }

        if (app.isMinimized()) {
            Sleep(16);
            continue;
        }

        // ====================================================================
        // MODE 0: Quick Validation Smoke Run (--smoke-only)
        // ====================================================================
        if (cli.smokeOnly) {
            collectCarPosesAndObstacles(race, 1.0f, carPoses, rivalObstacles);
            HudBuildContext hctx{};
            hctx.fps = fpsSmoothed;
            hctx.frameMs = frameMsSmoothed;
            hctx.showDiagnostics = (smokeFrames >= 4);
            renderer.renderFrame(track, race.activeCarCount(), carPoses, race, camera, effects, hctx, 1.0f / 60.0f, static_cast<float>(elapsedTotal));
            if (++smokeFrames >= 12) {
                std::cout << "[SMOKE] Rendered " << smokeFrames << " frames cleanly | RT="
                          << rtEffectiveName(renderer.rtResolution().effective)
                          << " | ValidationErrors=" << renderer.validationErrors() << "\n" << std::flush;
                running = false;
            }
            continue;
        }

        // ====================================================================
        // MODE A: Matched Deterministic RT-On vs RT-Off Comparison (--verify-matched-rt)
        // ====================================================================
        if (cli.verifyMatchedRt) {
            if (verifyFrameInStep == 0) {
                race.setPlayerAutopilot(false);
                race.startNewRace(track, GameMode::Race, 42ULL);
                // Advance cleanly past 3-2-1-GO banner so no countdown overlay obstructs cars or reflections!
                ControlInput idle{};
                for (int t = 0; t < 560; ++t) race.stepFixed(track, idle);
                effects.clearAll(42ULL);

                // Scene 1: Side-three-quarter view across standing-water puddle with glossy Red coupe + Blue & Green ahead
                const auto& wz = track.wetZones()[0];
                float sPuddle = 0.5f * (wz.sStart + wz.sEnd);
                TrackSample tsPud = track.sampleAtS(sPuddle);
                Vec3 fwd = tsPud.tangent, up = tsPud.up, rgt = tsPud.right;

                TrackSample tsRed = track.sampleAtS(sPuddle + 1.4f);
                race.car(0).setBenchmarkPose(tsRed.pos + tsRed.right * 1.95f, tsRed.tangent, tsRed.up, 0.0f, 0.14f);
                TrackSample tsBlue = track.sampleAtS(sPuddle + 10.5f);
                race.car(1).setBenchmarkPose(tsBlue.pos - tsBlue.right * 1.35f, tsBlue.tangent, tsBlue.up, 0.0f, 0.0f);
                TrackSample tsGreen = track.sampleAtS(sPuddle + 19.0f);
                race.car(2).setBenchmarkPose(tsGreen.pos + tsGreen.right * 1.15f, tsGreen.tangent, tsGreen.up, 0.0f, 0.0f);
                // Bright Yellow car strictly OFF-SCREEN behind-left of camera so its bright yellow bodywork
                // reflects directly onto the glossy Red coupe's curved rear/side paint & glass!
                TrackSample tsYel = track.sampleAtS(sPuddle - 7.5f);
                race.car(3).setBenchmarkPose(tsYel.pos - tsYel.right * 0.65f, tsYel.tangent, tsYel.up, 0.0f, 0.0f);

                Vec3 camEye = tsPud.pos - fwd * 4.2f - rgt * 1.70f + up * 1.24f;
                Vec3 camTgt = tsPud.pos + fwd * 4.5f + rgt * 0.65f + up * 0.64f;
                camera.setManualPose(camEye, camTgt, up, 48.0f);
                renderer.requestFullCubemapRefresh();
            }

            collectCarPosesAndObstacles(race, 1.0f, carPoses, rivalObstacles);
            carPoses[0].brakeLightsOn = true;
            carPoses[1].brakeLightsOn = true;

            if (verifyFrameInStep == 10) {
                std::string tag = renderer.rtEnabled() ? "matched_rt_on.bmp" : "matched_rt_off.bmp";
                renderer.captureNextFrameToBMP(cli.verifyDir + "\\" + tag);
            }
            if (verifyFrameInStep == 13) {
                // Scene 2: Off-Screen Bright Yellow Car Reflected on Curved Blue Supercar Paint AND in Standing Puddle!
                // Yellow hatchback sits strictly BEHIND/OUTSIDE the left edge of the camera frustum (0% visible directly on screen!),
                // yet under --rt on its bright yellow body reflects unmistakably on the Blue car's curved side door/fender AND in the puddle!
                const auto& wz = track.wetZones()[0];
                float sPuddle = 0.5f * (wz.sStart + wz.sEnd);
                TrackSample tsPud = track.sampleAtS(sPuddle);
                Vec3 fwd = tsPud.tangent, up = tsPud.up, rgt = tsPud.right;

                // Blue Apex V10 MR parked right on the right side of the deep puddle
                TrackSample tsBlue = track.sampleAtS(sPuddle + 3.2f);
                race.car(1).setBenchmarkPose(tsBlue.pos + tsBlue.right * 1.65f, tsBlue.tangent, tsBlue.up, 0.0f, 0.0f);
                // Bright Yellow Volta RS-H parked STRICTLY OFF-SCREEN to the left/behind camera left frustum edge
                TrackSample tsYel = track.sampleAtS(sPuddle + 0.15f);
                race.car(3).setBenchmarkPose(tsYel.pos - tsYel.right * 2.75f, tsYel.tangent, tsYel.up, 0.0f, 0.0f);
                // Red & Green parked further ahead along the puddle
                TrackSample tsRed = track.sampleAtS(sPuddle + 14.0f);
                race.car(0).setBenchmarkPose(tsRed.pos + tsRed.right * 0.25f, tsRed.tangent, tsRed.up, 0.0f, 0.0f);
                TrackSample tsGreen = track.sampleAtS(sPuddle + 23.0f);
                race.car(2).setBenchmarkPose(tsGreen.pos + tsGreen.right * 2.10f, tsGreen.tangent, tsGreen.up, 0.0f, 0.0f);

                // Camera sits at lat = -0.35 m looking RIGHT-FORWARD toward the puddle & Blue car (+rgt) ->
                // Yellow car at (s+0.8, lat=-2.55) is completely behind the left frustum edge (100% off-screen!),
                // yet directly faces Blue's glossy left flank & sits beside the wet puddle!
                Vec3 camEye = tsPud.pos - fwd * 1.6f - rgt * 0.15f + up * 1.32f;
                Vec3 camTgt = tsPud.pos + fwd * 4.5f + rgt * 1.55f + up * 0.36f;
                camera.setManualPose(camEye, camTgt, up, 44.0f);
                renderer.requestFullCubemapRefresh();
            }
            if (verifyFrameInStep == 21) {
                std::string tag = renderer.rtEnabled() ? "matched_puddle_offscreen_rt_on.bmp" : "matched_puddle_offscreen_rt_off.bmp";
                renderer.captureNextFrameToBMP(cli.verifyDir + "\\" + tag);
            }
            if (verifyFrameInStep == 24) {
                std::cout << "[MATCHED-RT] Captured matched frames | RT=" << rtEffectiveName(renderer.rtResolution().effective)
                          << " | ValidationErrors=" << renderer.validationErrors() << "\n" << std::flush;
                running = false;
            }

            HudBuildContext hctx{};
            hctx.fps = fpsSmoothed;
            hctx.frameMs = frameMsSmoothed;
            hctx.showDiagnostics = false;
            renderer.renderFrame(track, race.activeCarCount(), carPoses, race, camera, effects, hctx, 1.0f / 60.0f, 12.0f);
            ++verifyFrameInStep;
            continue;
        }

        // ====================================================================
        // MODE B: Full Round 2 Visual & Lifecycle Verification (--verify-shots)
        // ====================================================================
        if (cli.verifyShots) {
            auto shotPath = [&](const char* name) { return cli.verifyDir + "\\" + name; };

            if (verifyStep == 0) {
                // Shot 01: Staggered 4-car starting grid under Start Arch looking down toward the sea!
                if (verifyFrameInStep == 0) {
                    race.setPlayerAutopilot(false);
                    race.startNewRace(track, GameMode::Race, 42ULL);
                    effects.clearAll(42ULL);
                    camera.setMode(CameraMode::Chase);
                    camera.snapToVehicle(race.playerCar().interpolatedPose(1.0f));
                    renderer.requestFullCubemapRefresh();
                }
                if (verifyFrameInStep == 8) renderer.captureNextFrameToBMP(shotPath("01_grid_4cars.bmp"));
                if (verifyFrameInStep == 10) { ++verifyStep; verifyFrameInStep = -1; }
            } else if (verifyStep == 1) {
                // Shot 02: Close Wheel-to-Wheel Overtake in Live 4-Car Race Simulation!
                if (verifyFrameInStep == 0) {
                    AiSkillProfile agg = aiProfileForArchetype(CarArchetype::BlueExpert);
                    race.setPlayerAutopilot(true, &track, &agg, 42ULL);
                    race.startNewRace(track, GameMode::Race, 42ULL);
                    effects.clearAll(42ULL);
                    ControlInput idle{};
                    // Simulate live race until player pulls right door-to-door (< 4.8 m) alongside a rival!
                    for (int t = 0; t < 2400; ++t) {
                        race.stepFixed(track, idle);
                        stepAllEffects(track, race, effects, VehiclePhysics::FIXED_DT);
                        if (t > 700) {
                            Vec3 p0 = race.car(0).position();
                            for (int r = 1; r < 4; ++r) {
                                float d = length(race.car(r).position() - p0);
                                if (d < 4.8f) { t = 2400; break; }
                            }
                        }
                    }
                    camera.setMode(CameraMode::Chase);
                    camera.snapToVehicle(race.playerCar().interpolatedPose(1.0f));
                    renderer.requestFullCubemapRefresh();
                }
                collectCarPosesAndObstacles(race, 1.0f, carPoses, rivalObstacles);
                camera.update(track, race.playerCar(), carPoses[0], 1.0f / 60.0f, &rivalObstacles);
                if (verifyFrameInStep == 8) renderer.captureNextFrameToBMP(shotPath("02_close_overtake.bmp"));
                if (verifyFrameInStep == 10) { ++verifyStep; verifyFrameInStep = -1; }
            } else if (verifyStep == 2) {
                // Shot 03: Rival Ahead Throwing 3-Layer Spray Through Deep Standing-Water Puddle!
                if (verifyFrameInStep == 0) {
                    AiSkillProfile pAi = aiProfileForArchetype(CarArchetype::BlueExpert);
                    race.setPlayerAutopilot(true, &track, &pAi, 42ULL);
                    race.startNewRace(track, GameMode::Race, 42ULL);
                    effects.clearAll(42ULL);
                    ControlInput idle{};
                    for (int t = 0; t < 560; ++t) race.stepFixed(track, idle);

                    // Launch all 4 cars into the deep downhill straight puddle (wetZones()[0]) at 125 km/h!
                    const auto& wz = track.wetZones()[0];
                    float sEntry = track.wrapS(wz.sStart - 16.0f);
                    TrackSample ts0 = track.sampleAtS(sEntry);
                    TrackSample ts1 = track.sampleAtS(sEntry + 10.5f);
                    TrackSample ts2 = track.sampleAtS(sEntry + 19.0f);
                    TrackSample ts3 = track.sampleAtS(sEntry + 27.0f);
                    race.car(0).setBenchmarkPose(ts0.pos + ts0.right * 1.1f, ts0.tangent, ts0.up, 34.0f, 0.0f);
                    race.car(1).setBenchmarkPose(ts1.pos + ts1.right * 1.6f, ts1.tangent, ts1.up, 35.0f, 0.0f);
                    race.car(2).setBenchmarkPose(ts2.pos + ts2.right * 0.2f, ts2.tangent, ts2.up, 34.0f, 0.0f);
                    race.car(3).setBenchmarkPose(ts3.pos + ts3.right * 1.9f, ts3.tangent, ts3.up, 32.0f, 0.0f);

                    for (int t = 0; t < 120; ++t) {
                        race.stepFixed(track, idle);
                        stepAllEffects(track, race, effects, VehiclePhysics::FIXED_DT);
                    }
                    camera.setMode(CameraMode::Chase);
                    camera.snapToVehicle(race.playerCar().interpolatedPose(1.0f));
                    renderer.requestFullCubemapRefresh();
                }
                collectCarPosesAndObstacles(race, 1.0f, carPoses, rivalObstacles);
                camera.update(track, race.playerCar(), carPoses[0], 1.0f / 60.0f, &rivalObstacles);
                if (verifyFrameInStep == 6) renderer.captureNextFrameToBMP(shotPath("03_rival_spray_puddle.bmp"));
                if (verifyFrameInStep == 8) { ++verifyStep; verifyFrameInStep = -1; }
            } else if (verifyStep == 3) {
                // Shot 04: Braking-Zone Puddle Before Hairpin (150/100/50m boards + brake lights + reflections!)
                if (verifyFrameInStep == 0) {
                    race.setPlayerAutopilot(false);
                    effects.clearAll(42ULL);
                    // Wet zone 5 is the hairpin braking zone puddle (or last wet zone before hairpin)
                    size_t wIdx = (track.wetZones().size() >= 6) ? 5u : 0u;
                    const auto& wz = track.wetZones()[wIdx];
                    TrackSample ts0 = track.sampleAtS(wz.sStart + 10.0f);
                    TrackSample ts1 = track.sampleAtS(wz.sStart + 24.0f);
                    TrackSample ts2 = track.sampleAtS(wz.sStart + 36.0f);
                    TrackSample ts3 = track.sampleAtS(wz.sStart - 16.0f);
                    race.car(0).setBenchmarkPose(ts0.pos - ts0.right * 1.1f, ts0.tangent, ts0.up, 26.0f, -0.05f);
                    race.car(1).setBenchmarkPose(ts1.pos + ts1.right * 1.2f, ts1.tangent, ts1.up, 22.0f, -0.08f);
                    race.car(2).setBenchmarkPose(ts2.pos - ts2.right * 0.8f, ts2.tangent, ts2.up, 20.0f, -0.10f);
                    race.car(3).setBenchmarkPose(ts3.pos + ts3.right * 1.4f, ts3.tangent, ts3.up, 25.0f, 0.0f);
                    // Step 24 ticks braking so brake lights illuminate & spray kicks up
                    ControlInput brk{}; brk.brake = true;
                    for (int t = 0; t < 24; ++t) {
                        race.stepFixed(track, brk);
                        stepAllEffects(track, race, effects, VehiclePhysics::FIXED_DT);
                    }
                    camera.setMode(CameraMode::Chase);
                    camera.snapToVehicle(race.playerCar().interpolatedPose(1.0f));
                    renderer.requestFullCubemapRefresh();
                }
                if (verifyFrameInStep == 8) renderer.captureNextFrameToBMP(shotPath("04_braking_puddle.bmp"));
                if (verifyFrameInStep == 10) { ++verifyStep; verifyFrameInStep = -1; }
            } else if (verifyStep == 4) {
                // Shot 05: Hood Camera View (deep crimson red paint, rich sky, rivals ahead!)
                if (verifyFrameInStep == 0) {
                    camera.setMode(CameraMode::Hood);
                    camera.snapToVehicle(race.playerCar().interpolatedPose(1.0f));
                    renderer.requestFullCubemapRefresh();
                }
                collectCarPosesAndObstacles(race, 1.0f, carPoses, rivalObstacles);
                camera.update(track, race.playerCar(), carPoses[0], 1.0f / 60.0f, &rivalObstacles);
                if (verifyFrameInStep == 8) renderer.captureNextFrameToBMP(shotPath("05_hood_view.bmp"));
                if (verifyFrameInStep == 10) { ++verifyStep; verifyFrameInStep = -1; }
            } else if (verifyStep == 5) {
                // Shot 06: Cliffside Covered Gallery (Before/After comparison vs Round 1!)
                if (verifyFrameInStep == 0) {
                    effects.clearAll(42ULL);
                    float gs = track.galleryStartS() + 55.0f;
                    TrackSample ts0 = track.sampleAtS(gs);
                    TrackSample ts1 = track.sampleAtS(gs + 15.0f);
                    TrackSample ts2 = track.sampleAtS(gs + 30.0f);
                    TrackSample ts3 = track.sampleAtS(gs - 18.0f);
                    race.car(0).setBenchmarkPose(ts0.pos, ts0.tangent, ts0.up, 34.0f, 0.04f);
                    race.car(1).setBenchmarkPose(ts1.pos - ts1.right * 1.4f, ts1.tangent, ts1.up, 34.0f, 0.04f);
                    race.car(2).setBenchmarkPose(ts2.pos + ts2.right * 1.3f, ts2.tangent, ts2.up, 32.0f, 0.02f);
                    race.car(3).setBenchmarkPose(ts3.pos + ts3.right * 0.8f, ts3.tangent, ts3.up, 30.0f, 0.0f);
                    camera.setMode(CameraMode::Chase);
                    camera.snapToVehicle(race.playerCar().interpolatedPose(1.0f));
                    renderer.requestFullCubemapRefresh();
                }
                if (verifyFrameInStep == 8) renderer.captureNextFrameToBMP(shotPath("06_cliff_gallery.bmp"));
                if (verifyFrameInStep == 10) { ++verifyStep; verifyFrameInStep = -1; }
            } else if (verifyStep == 6) {
                // Shot 07: Live Handbrake Drift with Dual Skid Arcs & Wispy Smoke (Before/After vs Round 1!)
                if (verifyFrameInStep == 0) {
                    race.setPlayerAutopilot(false);
                    race.startNewRace(track, GameMode::TimeTrial, 42ULL);
                    effects.clearAll(42ULL);
                    ControlInput idle{};
                    for (int t = 0; t < 560; ++t) race.stepFixed(track, idle);
                    ControlInput gas{}; gas.throttle = true;
                    for (int t = 0; t < 360; ++t) {
                        race.stepFixed(track, gas);
                        stepAllEffects(track, race, effects, VehiclePhysics::FIXED_DT);
                    }
                    ControlInput drift{}; drift.throttle = true; drift.steerRight = true; drift.handbrake = true;
                    for (int t = 0; t < 55; ++t) {
                        race.stepFixed(track, drift);
                        stepAllEffects(track, race, effects, VehiclePhysics::FIXED_DT);
                    }
                    ControlInput catchSlide{}; catchSlide.throttle = true; catchSlide.steerLeft = true;
                    for (int t = 0; t < 25; ++t) {
                        race.stepFixed(track, catchSlide);
                        stepAllEffects(track, race, effects, VehiclePhysics::FIXED_DT);
                    }
                    camera.setMode(CameraMode::Chase);
                    camera.snapToVehicle(race.playerCar().interpolatedPose(1.0f));
                    renderer.requestFullCubemapRefresh();
                }
                collectCarPosesAndObstacles(race, 1.0f, carPoses, rivalObstacles);
                camera.update(track, race.playerCar(), carPoses[0], 1.0f / 60.0f, &rivalObstacles);
                if (verifyFrameInStep == 8) renderer.captureNextFrameToBMP(shotPath("07_drift_skids_smoke.bmp"));
                if (verifyFrameInStep == 10) { ++verifyStep; verifyFrameInStep = -1; }
            } else if (verifyStep == 7) {
                // Shot 08: F3 Diagnostics over Wet Puddle + Shot 09: Pause Graphics/RT Status Menu
                if (verifyFrameInStep == 0) {
                    race.setPlayerAutopilot(false);
                    race.startNewRace(track, GameMode::Race, 42ULL);
                    effects.clearAll(42ULL);
                    const auto& wz = track.wetZones()[0];
                    TrackSample ts = track.sampleAtS(0.5f * (wz.sStart + wz.sEnd));
                    race.car(0).setBenchmarkPose(ts.pos, ts.tangent, ts.up, 22.0f, 0.0f);
                    ControlInput idle{};
                    for (int t = 0; t < 560; ++t) race.stepFixed(track, idle);
                    race.car(0).setBenchmarkPose(ts.pos, ts.tangent, ts.up, 22.0f, 0.0f);
                    race.stepFixed(track, idle);
                    showDiagnostics = true;
                    camera.setMode(CameraMode::Chase);
                    camera.snapToVehicle(race.playerCar().interpolatedPose(1.0f));
                    renderer.requestFullCubemapRefresh();
                }
                if (verifyFrameInStep == 8) renderer.captureNextFrameToBMP(shotPath("08_f3_diagnostics.bmp"));
                if (verifyFrameInStep == 10) {
                    showDiagnostics = false;
                    race.setPaused(true);
                    pauseGraphicsSubmenu = true;
                }
                if (verifyFrameInStep == 14) renderer.captureNextFrameToBMP(shotPath("09_pause_graphics_rt.bmp"));
                if (verifyFrameInStep == 16) {
                    pauseGraphicsSubmenu = false;
                    race.setPaused(false);
                    ++verifyStep;
                    verifyFrameInStep = -1;
                }
            } else if (verifyStep == 8) {
                // Shot 10: Real Simulated 4-Car Finish Results Table (runs fast headless simulation to checkered flag!)
                if (verifyFrameInStep == 0) {
                    AiSkillProfile pAi = aiProfileForArchetype(CarArchetype::PlayerRed);
                    race.setPlayerAutopilot(true, &track, &pAi, 42ULL);
                    race.startNewRace(track, GameMode::Race, 42ULL);
                    effects.clearAll(42ULL);
                    ControlInput idle{};
                    // Simulate full 2-lap 4-car race at 120 Hz until all cars finish (takes ~0.5s CPU time!)
                    for (int t = 0; t < 26000; ++t) {
                        race.stepFixed(track, idle);
                        if (race.state() == RaceState::Finished && race.allCarsSettled()) break;
                    }
                    camera.setMode(CameraMode::Chase);
                    camera.snapToVehicle(race.playerCar().interpolatedPose(1.0f));
                    renderer.requestFullCubemapRefresh();
                }
                if (verifyFrameInStep == 8) renderer.captureNextFrameToBMP(shotPath("10_finish_table.bmp"));
                if (verifyFrameInStep == 10) {
                    // Verify real Win32 window resize to 1280x720 + clean HUD scaling + restart!
                    race.setPlayerAutopilot(false);
                    race.startNewRace(track, GameMode::Race, 42ULL);
                    effects.clearAll(42ULL);
                    camera.snapToVehicle(race.playerCar().interpolatedPose(1.0f));
                    RECT rc{0, 0, 1280, 720};
                    DWORD style = static_cast<DWORD>(GetWindowLongW(app.hwnd(), GWL_STYLE));
                    DWORD exStyle = static_cast<DWORD>(GetWindowLongW(app.hwnd(), GWL_EXSTYLE));
                    AdjustWindowRectEx(&rc, style, FALSE, exStyle);
                    SetWindowPos(app.hwnd(), nullptr, 40, 40, rc.right - rc.left, rc.bottom - rc.top, SWP_NOZORDER | SWP_SHOWWINDOW);
                    renderer.handleResize(1280, 720);
                }
                if (verifyFrameInStep == 16) renderer.captureNextFrameToBMP(shotPath("11_layout_720p.bmp"));
                if (verifyFrameInStep == 19) {
                    std::cout << "[VERIFY] Completed all 11 visual captures + 4-car finish + pause/graphics + 720p resize + restart. Validation errors: "
                              << renderer.validationErrors() << "\n" << std::flush;
                    running = false;
                }
            }

            collectCarPosesAndObstacles(race, 1.0f, carPoses, rivalObstacles);
            HudBuildContext hctx{};
            hctx.fps = fpsSmoothed;
            hctx.frameMs = frameMsSmoothed;
            hctx.showDiagnostics = showDiagnostics;
            hctx.pauseSelection = pauseSel;
            hctx.pauseGraphicsSubmenu = pauseGraphicsSubmenu;
            renderer.renderFrame(track, race.activeCarCount(), carPoses, race, camera, effects, hctx, 1.0f / 60.0f, static_cast<float>(elapsedTotal));
            ++verifyFrameInStep;
            continue;
        }

        // ====================================================================
        // MODE C: Real 4-Car Race Benchmark (--benchmark [--race] --rt on|off --seed N)
        // ====================================================================
        if (cli.opts.benchmarkMode) {
            if (app.consumeKeyPressed(ScanCode::ESC)) {
                running = false;
                break;
            }
            benchElapsed += frameDt;
            ControlInput idle{};
            float effDt = clampf(static_cast<float>(frameDt), 0.0005f, 0.05f);
            float alpha = race.updateFrame(track, idle, frameDt);
            for (int i = 0; i < race.activeCarCount(); ++i) {
                if (race.consumeTeleportFlag(i)) effects.breakCarStrips(i);
            }
            stepAllEffects(track, race, effects, effDt);
            collectCarPosesAndObstacles(race, alpha, carPoses, rivalObstacles);
            camera.update(track, race.playerCar(), carPoses[0], effDt, &rivalObstacles);

            bool inMeasure = (benchElapsed >= BENCH_WARMUP_SEC);
            if (inMeasure) {
                const auto rd = renderer.rtDiagnostics();
                benchSamples.push_back({frameDt * 1000.0, rd.asUpdateGpuMs, rd.rtReflectGpuMs, effects.activeParticles()});
            }

            HudBuildContext hctx{};
            hctx.fps = fpsSmoothed;
            hctx.frameMs = frameMsSmoothed;
            hctx.benchmarkMode = true;
            hctx.benchmarkProgress = inMeasure
                ? static_cast<float>((benchElapsed - BENCH_WARMUP_SEC) / cli.opts.benchmarkSeconds)
                : 0.0f;

            renderer.renderFrame(track, race.activeCarCount(), carPoses, race, camera, effects, hctx,
                                 effDt, static_cast<float>(elapsedTotal));

            if (benchElapsed >= BENCH_WARMUP_SEC + static_cast<double>(cli.opts.benchmarkSeconds)) {
                running = false;
            }
            continue;
        }

        // ====================================================================
        // MODE D: Interactive Gameplay Mode (4-Car Race default or --time-trial)
        // ====================================================================
        if (app.consumeKeyPressed(ScanCode::F3)) showDiagnostics = !showDiagnostics;
        if (app.consumeKeyPressed(ScanCode::F5)) renderer.cycleShadowQuality();
        if (app.consumeKeyPressed(ScanCode::F6)) renderer.cycleReflectionRate();

        if (app.consumeKeyPressed(ScanCode::ESC)) {
            if (race.state() == RaceState::Paused) {
                if (pauseGraphicsSubmenu) {
                    pauseGraphicsSubmenu = false;
                } else {
                    race.setPaused(false);
                }
            } else if (race.state() != RaceState::Finished) {
                race.setPaused(true);
                pauseSel = 0;
                pauseGraphicsSubmenu = false;
            } else {
                race.setPaused(true);
                pauseSel = 1;
                pauseGraphicsSubmenu = false;
            }
        }

        if (race.state() == RaceState::Paused) {
            if (pauseGraphicsSubmenu) {
                if (app.consumeKeyPressed(ScanCode::ENTER)) {
                    pauseGraphicsSubmenu = false;
                }
            } else {
                if (app.consumeKeyPressed(ScanCode::UP) || app.consumeKeyPressed(ScanCode::W)) {
                    pauseSel = (pauseSel + 3) % 4;
                }
                if (app.consumeKeyPressed(ScanCode::DOWN) || app.consumeKeyPressed(ScanCode::S)) {
                    pauseSel = (pauseSel + 1) % 4;
                }
                if (app.consumeKeyPressed(ScanCode::ENTER)) {
                    if (pauseSel == 0) {
                        race.setPaused(false);
                    } else if (pauseSel == 1) {
                        race.startNewRace(track, cli.opts.gameMode, cli.opts.seed);
                        effects.clearAll(cli.opts.seed ^ 0x5EEDEFEC75ULL);
                        camera.snapToVehicle(race.playerCar().interpolatedPose(1.0f));
                        renderer.requestFullCubemapRefresh();
                    } else if (pauseSel == 2) {
                        pauseGraphicsSubmenu = true;
                    } else if (pauseSel == 3) {
                        running = false;
                        break;
                    }
                }
            }
        } else {
            if (app.consumeKeyPressed(ScanCode::C)) {
                camera.toggleMode();
                camera.snapToVehicle(race.playerCar().interpolatedPose(1.0f));
            }
            if (app.consumeKeyPressed(ScanCode::ENTER)) {
                race.startNewRace(track, cli.opts.gameMode, cli.opts.seed);
                effects.clearAll(cli.opts.seed ^ 0x5EEDEFEC75ULL);
                camera.snapToVehicle(race.playerCar().interpolatedPose(1.0f));
                renderer.requestFullCubemapRefresh();
            }
            if (app.consumeKeyPressed(ScanCode::R) && race.state() == RaceState::Racing) {
                race.triggerResetToTrack(track);
                effects.breakCarStrips(0);
                camera.snapToVehicle(race.playerCar().interpolatedPose(1.0f));
                renderer.requestFullCubemapRefresh();
            }
        }

        ControlInput input{};
        if (race.state() != RaceState::Paused) {
            input.throttle   = app.isKeyDown(ScanCode::W);
            input.brake      = app.isKeyDown(ScanCode::S);
            input.steerLeft  = app.isKeyDown(ScanCode::A);
            input.steerRight = app.isKeyDown(ScanCode::D);
            input.handbrake  = app.isKeyDown(ScanCode::SPACE);
        }

        float effDt = clampf(static_cast<float>(frameDt), 0.0005f, 0.05f);
        float alpha = race.updateFrame(track, input, frameDt);
        for (int i = 0; i < race.activeCarCount(); ++i) {
            if (race.consumeTeleportFlag(i)) {
                effects.breakCarStrips(i);
                if (i == 0) {
                    camera.snapToVehicle(race.playerCar().interpolatedPose(1.0f));
                    renderer.requestFullCubemapRefresh();
                }
            }
        }

        if (race.state() != RaceState::Paused) {
            stepAllEffects(track, race, effects, effDt);
        }

        collectCarPosesAndObstacles(race, alpha, carPoses, rivalObstacles);
        if (race.state() != RaceState::Paused) {
            camera.update(track, race.playerCar(), carPoses[0], effDt, &rivalObstacles);
        }

        HudBuildContext hctx{};
        hctx.fps = fpsSmoothed;
        hctx.frameMs = frameMsSmoothed;
        hctx.showDiagnostics = showDiagnostics;
        hctx.pauseSelection = pauseSel;
        hctx.pauseGraphicsSubmenu = pauseGraphicsSubmenu;

        renderer.renderFrame(track, race.activeCarCount(), carPoses, race, camera, effects, hctx,
                             effDt, static_cast<float>(elapsedTotal));
    }

    // Export Benchmark CSV & Summary Report
    if (cli.opts.benchmarkMode && !benchSamples.empty()) {
        std::vector<double> sortedMs;
        sortedMs.reserve(benchSamples.size());
        double sumMs = 0.0, sumAs = 0.0, sumRt = 0.0;
        uint32_t peakParticles = 0;
        for (const auto& s : benchSamples) {
            sortedMs.push_back(s.frameMs);
            sumMs += s.frameMs;
            sumAs += s.asMs;
            sumRt += s.rtMs;
            peakParticles = std::max(peakParticles, s.particles);
        }
        std::sort(sortedMs.begin(), sortedMs.end());

        double avgMs = sumMs / static_cast<double>(benchSamples.size());
        double avgFps = 1000.0 / std::max(avgMs, 1e-6);
        double medMs = sortedMs[sortedMs.size() / 2];
        size_t idx99 = std::min(sortedMs.size() - 1, static_cast<size_t>(std::floor(0.99 * static_cast<double>(sortedMs.size()))));
        double p99Ms = sortedMs[idx99];
        double p99Fps = 1000.0 / std::max(p99Ms, 1e-6);
        double avgAsMs = sumAs / static_cast<double>(benchSamples.size());
        double avgRtMs = sumRt / static_cast<double>(benchSamples.size());
        double vramMb = static_cast<double>(renderer.trackedDeviceBytes()) / (1024.0 * 1024.0);
        const auto rd = renderer.rtDiagnostics();

        std::string tag = renderer.rtEnabled() ? "rt" : "raster";
        std::string csvName = "benchmark_race_" + tag + "_seed" + std::to_string(cli.opts.seed) + ".csv";
        std::string sumName = "benchmark_summary_" + tag + ".txt";
        std::string csvPath = resolveAssetPath(csvName);

        std::ofstream csv(csvPath, std::ios::trunc);
        if (csv.is_open()) {
            csv << "frame,frame_time_ms,instant_fps,as_update_gpu_ms,rt_reflect_gpu_ms,active_particles\n";
            csv << std::fixed << std::setprecision(4);
            for (size_t i = 0; i < benchSamples.size(); ++i) {
                const auto& s = benchSamples[i];
                csv << i << "," << s.frameMs << "," << (1000.0 / std::max(s.frameMs, 1e-6))
                    << "," << s.asMs << "," << s.rtMs << "," << s.particles << "\n";
            }
        }

        std::ostringstream summary;
        summary << std::fixed << std::setprecision(2);
        summary << "========================================================================\n"
                << " Solaris Corsa Race Benchmark Results [" << (renderer.rtEnabled() ? "HARDWARE RT" : "RASTER FALLBACK") << "]\n"
                << "========================================================================\n"
                << " GPU                   : " << renderer.gpuName() << "\n"
                << " Driver                : " << renderer.driverVersionString() << "\n"
                << " Resolution            : " << renderer.width() << " x " << renderer.height() << "\n"
                << " Present Mode          : " << renderer.presentModeName() << "\n"
                << " RT Requested / Eff    : " << rtRequestName(renderer.settings().rtRequested)
                << " / " << rtEffectiveName(renderer.rtResolution().effective) << "\n"
                << " RT Reason             : " << renderer.rtResolution().reason << "\n";
        if (renderer.rtEnabled()) {
            summary << " RT Internal Res       : " << rd.internalWidth << " x " << rd.internalHeight << "\n"
                    << " TLAS Instances        : " << rd.totalInstanceCount << " (" << rd.dynamicInstanceCount << " dynamic)\n"
                    << " Avg AS Update GPU     : " << avgAsMs << " ms\n"
                    << " Avg RT Reflect GPU    : " << avgRtMs << " ms\n";
        }
        summary << " Seed / Active Cars    : " << cli.opts.seed << " / " << race.activeCarCount() << "\n"
                << " Measured Duration     : " << (sumMs / 1000.0) << " s (warmup " << BENCH_WARMUP_SEC << " s excluded)\n"
                << " Total Measured Frames : " << benchSamples.size() << "\n"
                << " Average FPS           : " << avgFps << " FPS\n"
                << " Average Frame Time    : " << avgMs << " ms\n"
                << " Median Frame Time     : " << medMs << " ms\n"
                << " 99th Percentile Time  : " << p99Ms << " ms (" << p99Fps << " FPS)\n"
                << " Min / Max Frame Time  : " << sortedMs.front() << " ms / " << sortedMs.back() << " ms\n"
                << " Peak Active Particles : " << peakParticles << " / " << EffectsSystem::MAX_PARTICLES << "\n"
                << " Tracked GPU Memory    : " << vramMb << " MB\n"
                << " Validation Errors     : " << renderer.validationErrors() << "\n"
                << " CSV Output            : " << csvPath << "\n"
                << "========================================================================\n";
        std::cout << summary.str() << std::flush;
        writeTextFile(resolveAssetPath(sumName), summary.str());
    }

    renderer.shutdown();
    app.destroy();
    return 0;
}
