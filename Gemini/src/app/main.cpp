// ============================================================================
// Costa Veloce — Win32 Entry Point, Layout-Independent Scan Code Input,
// Default 4-Car Race + "--time-trial", "--rt auto|on|off", Focus/Resize
// Management & Uncapped 60-Second "--benchmark --race" Runner
// ============================================================================

#include "core/Math.h"
#include "core/Track.h"
#include "core/CarMesh.h"
#include "core/VehiclePhysics.h"
#include "core/RaceSession.h"
#include "core/Camera.h"
#include "core/EffectsSystem.h"
#include "render/VulkanContext.h"
#include "render/VulkanRenderer.h"

#include <windows.h>
#include <shellapi.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cwctype>
#include <cmath>
#include <string>
#include <vector>
#include <array>
#include <memory>
#include <fstream>
#include <algorithm>

using namespace cv;

namespace {

// Hardware PS/2 Set-1 Scan Codes (layout-independent across QWERTY / AZERTY / QWERTZ / Cyrillic)
constexpr uint8_t kScanEsc   = 0x01;
constexpr uint8_t kScanW     = 0x11;
constexpr uint8_t kScanR     = 0x13;
constexpr uint8_t kScanEnter = 0x1C;
constexpr uint8_t kScanA     = 0x1E;
constexpr uint8_t kScanS     = 0x1F;
constexpr uint8_t kScanD     = 0x20;
constexpr uint8_t kScanC     = 0x2E;
constexpr uint8_t kScanSpace = 0x39;
constexpr uint8_t kScanF3    = 0x3D;
constexpr uint8_t kScanF4    = 0x3E;
constexpr uint8_t kScanF5    = 0x3F;
constexpr uint8_t kScanF6    = 0x40;
constexpr uint8_t kScanUp    = 0x48;
constexpr uint8_t kScanLeft  = 0x4B;
constexpr uint8_t kScanRight = 0x4D;
constexpr uint8_t kScanDown  = 0x50;

struct CliOptions {
    SessionMode  sessionMode        = SessionMode::Race4Car; // Default launch = 4-car 2-lap race!
    RtMode       rtMode             = RtMode::Auto;          // Default = --rt auto
    uint64_t     seed               = 42ULL;
    uint32_t     initWidth          = 1920;
    uint32_t     initHeight         = 1080;
    bool         benchmarkMode      = false;
    bool         simulateNoRt       = false;
    bool         smokeLifecycleTest = false;
    bool         autoDrivePlayer    = false;
    bool         startHoodCam       = false;
    bool         startF3            = false;
    bool         capturePauseMenu   = false;
    bool         puddleOffscreenPose= false;
    bool         findPhotoTicks     = false;
    int          baselineViewId     = 0;     // 1..4 for matched Round 1 before/after camera poses
    int64_t      captureTick        = -1;    // >= 0: deterministic capture at exact simulation tick
    std::wstring captureOutPath;
    std::wstring dumpStatePath;
};

struct AppRuntime {
    HWND            hwnd           = nullptr;
    uint32_t        clientWidth    = 1920;
    uint32_t        clientHeight   = 1080;
    bool            minimized      = false;
    bool            pendingResize  = false;
    bool            shouldQuit     = false;
    bool            benchmarkMode  = false;
    bool            showF3Diag     = false;
    int             pauseSelection = 0; // 0 = Resume, 1 = Restart, 2 = Ray Tracing, 3 = Quit

    bool            scanDown[256]  = {};

    Track*          track          = nullptr;
    RaceSession*    session        = nullptr;
    Camera*         camera         = nullptr;
    EffectsSystem*  effects        = nullptr;
    VulkanRenderer* renderer       = nullptr;

    void clearAllKeys() {
        std::memset(scanDown, 0, sizeof(scanDown));
    }

    void snapCameraToPlayer() {
        if (!session || !camera || !track) return;
        VehicleState allCars[RaceSession::kMaxCars]{};
        int count = session->carCount();
        for (int c = 0; c < count; ++c) allCars[c] = session->renderCarState(c);
        camera->snapToVehicle(allCars[0], track, allCars, count, 0);
    }

    void triggerFullRestart() {
        if (!session || !effects || !camera || !track || !renderer) return;
        session->restartRace();
        for (int c = 0; c < session->carCount(); ++c) {
            session->consumeCarTeleportFlag(c);
        }
        effects->clear();
        snapCameraToPlayer();
        renderer->notifyTeleport();
    }

    void triggerSafeRespawn() {
        if (!session || !effects || !camera || !track || !renderer) return;
        if (session->isPaused() || session->phase() != RacePhase::Racing) return;
        session->respawnToSafeTrack();
        session->consumeCarTeleportFlag(0);
        effects->breakCarRibbons(0);
        snapCameraToPlayer();
        renderer->notifyTeleport();
    }

    void onFocusLost() {
        clearAllKeys();
        if (!benchmarkMode && session && session->phase() != RacePhase::Finished) {
            session->setPaused(true);
            pauseSelection = 0;
        }
    }
};

LRESULT CALLBACK mainWndProc(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam) {
    auto* app = reinterpret_cast<AppRuntime*>(GetWindowLongPtrW(hwnd, GWLP_USERDATA));

    switch (msg) {
        case WM_NCCREATE: {
            auto* cs = reinterpret_cast<CREATESTRUCTW*>(lParam);
            SetWindowLongPtrW(hwnd, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(cs->lpCreateParams));
            return DefWindowProcW(hwnd, msg, wParam, lParam);
        }

        case WM_CLOSE:
            if (app) app->shouldQuit = true;
            DestroyWindow(hwnd);
            return 0;

        case WM_DESTROY:
            if (app) app->shouldQuit = true;
            PostQuitMessage(0);
            return 0;

        case WM_KILLFOCUS:
            if (app) app->onFocusLost();
            return 0;

        case WM_ACTIVATEAPP:
            if (app && wParam == FALSE) {
                app->onFocusLost();
            }
            return 0;

        case WM_SIZE:
            if (app) {
                uint32_t nw = LOWORD(lParam);
                uint32_t nh = HIWORD(lParam);
                if (wParam == SIZE_MINIMIZED || nw == 0 || nh == 0) {
                    app->minimized = true;
                    app->onFocusLost();
                } else {
                    app->minimized     = false;
                    app->clientWidth   = nw;
                    app->clientHeight  = nh;
                    app->pendingResize = true;
                }
            }
            return 0;

        case WM_KEYDOWN:
        case WM_SYSKEYDOWN: {
            if (!app) break;
            uint8_t sc = static_cast<uint8_t>((static_cast<uint32_t>(lParam) >> 16u) & 0xFFu);
            bool wasDown = ((static_cast<uint32_t>(lParam) >> 30u) & 1u) != 0;
            app->scanDown[sc] = true;

            if (!wasDown) {
                if (sc == kScanF3) {
                    app->showF3Diag = !app->showF3Diag;
                } else if (sc == kScanF4 && app->renderer) {
                    app->renderer->cycleShadowQuality();
                } else if (sc == kScanF5 && app->renderer) {
                    app->renderer->cycleReflectionBudget();
                } else if (sc == kScanF6 && app->renderer) {
                    app->renderer->cycleRtMode(1);
                } else if (app->benchmarkMode) {
                    if (sc == kScanEsc) {
                        app->shouldQuit = true;
                    }
                } else if (app->session) {
                    if (sc == kScanEsc) {
                        bool nowPaused = !app->session->isPaused();
                        app->session->setPaused(nowPaused);
                        app->pauseSelection = 0;
                        app->clearAllKeys();
                    } else if (app->session->isPaused()) {
                        // 4-Item Pause & Graphics Menu Navigation
                        if (sc == kScanUp || sc == kScanW) {
                            app->pauseSelection = (app->pauseSelection + 3) % 4;
                        } else if (sc == kScanDown || sc == kScanS) {
                            app->pauseSelection = (app->pauseSelection + 1) % 4;
                        } else if (app->pauseSelection == 2 && (sc == kScanLeft || sc == kScanA) && app->renderer) {
                            app->renderer->cycleRtMode(-1);
                        } else if (app->pauseSelection == 2 && (sc == kScanRight || sc == kScanD) && app->renderer) {
                            app->renderer->cycleRtMode(1);
                        } else if (sc == kScanEnter || sc == kScanSpace) {
                            if (app->pauseSelection == 0) {
                                app->session->setPaused(false);
                                app->clearAllKeys();
                            } else if (app->pauseSelection == 1) {
                                app->triggerFullRestart();
                                app->clearAllKeys();
                            } else if (app->pauseSelection == 2 && app->renderer) {
                                app->renderer->cycleRtMode(1);
                            } else if (app->pauseSelection == 3) {
                                app->shouldQuit = true;
                            }
                        }
                    } else {
                        // Active Race & Finish Table Single-Shot Actions
                        if (sc == kScanEnter) {
                            app->triggerFullRestart();
                        } else if (sc == kScanR) {
                            app->triggerSafeRespawn();
                        } else if (sc == kScanC && app->camera) {
                            app->camera->toggleMode(app->session->renderVehicleState(), app->track);
                            if (app->renderer) app->renderer->notifyCameraCut();
                        }
                    }
                }
            }
            if (msg == WM_SYSKEYDOWN) {
                return DefWindowProcW(hwnd, msg, wParam, lParam);
            }
            return 0;
        }

        case WM_KEYUP:
        case WM_SYSKEYUP: {
            if (app) {
                uint8_t sc = static_cast<uint8_t>((static_cast<uint32_t>(lParam) >> 16u) & 0xFFu);
                app->scanDown[sc] = false;
            }
            return 0;
        }
    }

    return DefWindowProcW(hwnd, msg, wParam, lParam);
}

std::wstring getExecutableDirectory() {
    wchar_t pathBuf[MAX_PATH * 2]{};
    DWORD len = GetModuleFileNameW(nullptr, pathBuf, static_cast<DWORD>(MAX_PATH * 2));
    std::wstring full(pathBuf, len);
    size_t slash = full.find_last_of(L"\\/");
    return (slash != std::wstring::npos) ? full.substr(0, slash) : L".";
}

std::wstring toLowerW(std::wstring s) {
    for (auto& ch : s) ch = static_cast<wchar_t>(std::towlower(ch));
    return s;
}

CliOptions parseCommandLineOptions() {
    CliOptions opts{};
    int argc = 0;
    LPWSTR* argv = CommandLineToArgvW(GetCommandLineW(), &argc);
    if (!argv) return opts;

    for (int i = 1; i < argc; ++i) {
        std::wstring arg = toLowerW(argv[i]);
        if (arg == L"--time-trial") {
            opts.sessionMode = SessionMode::TimeTrialSolo;
        } else if (arg == L"--race") {
            opts.sessionMode = SessionMode::Race4Car;
        } else if (arg == L"--benchmark") {
            opts.benchmarkMode = true;
        } else if (arg == L"--simulate-no-rt") {
            opts.simulateNoRt = true;
        } else if (arg == L"--verify-lifecycle") {
            opts.smokeLifecycleTest = true;
        } else if (arg == L"--auto-drive") {
            opts.autoDrivePlayer = true;
        } else if (arg == L"--cam" && i + 1 < argc) {
            std::wstring m = toLowerW(argv[++i]);
            opts.startHoodCam = (m == L"hood");
        } else if (arg == L"--show-f3") {
            opts.startF3 = true;
        } else if (arg == L"--show-pause") {
            opts.capturePauseMenu = true;
        } else if (arg == L"--puddle-offscreen-scene") {
            opts.puddleOffscreenPose = true;
        } else if (arg == L"--find-photo-ticks") {
            opts.findPhotoTicks = true;
        } else if (arg == L"--baseline-cam" && i + 1 < argc) {
            opts.baselineViewId = static_cast<int>(std::wcstol(argv[++i], nullptr, 10));
        } else if (arg == L"--rt" && i + 1 < argc) {
            std::wstring val = toLowerW(argv[++i]);
            if (val == L"on")       opts.rtMode = RtMode::On;
            else if (val == L"off") opts.rtMode = RtMode::Off;
            else                    opts.rtMode = RtMode::Auto;
        } else if (arg == L"--rt=on") {
            opts.rtMode = RtMode::On;
        } else if (arg == L"--rt=off") {
            opts.rtMode = RtMode::Off;
        } else if (arg == L"--rt=auto") {
            opts.rtMode = RtMode::Auto;
        } else if (arg == L"--seed" && i + 1 < argc) {
            opts.seed = static_cast<uint64_t>(std::wcstoull(argv[++i], nullptr, 10));
        } else if (arg == L"--res" && i + 1 < argc) {
            std::wstring res = toLowerW(argv[++i]);
            size_t xPos = res.find(L'x');
            if (xPos != std::wstring::npos) {
                uint32_t rw = static_cast<uint32_t>(std::wcstoul(res.substr(0, xPos).c_str(), nullptr, 10));
                uint32_t rh = static_cast<uint32_t>(std::wcstoul(res.substr(xPos + 1).c_str(), nullptr, 10));
                if (rw >= 640 && rh >= 360) {
                    opts.initWidth  = rw;
                    opts.initHeight = rh;
                }
            }
        } else if (arg == L"--capture-tick" && i + 1 < argc) {
            opts.captureTick = static_cast<int64_t>(std::wcstoll(argv[++i], nullptr, 10));
        } else if (arg == L"--capture-out" && i + 1 < argc) {
            opts.captureOutPath = argv[++i];
        } else if (arg == L"--dump-state" && i + 1 < argc) {
            opts.dumpStatePath = argv[++i];
        }
    }

    LocalFree(argv);
    return opts;
}

void writeBenchmarkOutputs(
    const std::wstring& exeDir,
    const VulkanContext& vkCtx,
    const VulkanRenderer& renderer,
    const CliOptions& opts,
    double warmupSec,
    double measuredDurationSec,
    const std::vector<double>& frameTimesMs)
{
    if (frameTimesMs.empty()) return;

    std::vector<double> sortedMs = frameTimesMs;
    std::sort(sortedMs.begin(), sortedMs.end());

    double sumMs = 0.0;
    for (double m : frameTimesMs) sumMs += m;
    double avgMs  = sumMs / static_cast<double>(frameTimesMs.size());
    double avgFps = static_cast<double>(frameTimesMs.size()) / std::max(measuredDurationSec, 1e-6);

    const size_t n = sortedMs.size();
    double medianMs = (n % 2 == 1)
        ? sortedMs[n / 2]
        : 0.5 * (sortedMs[n / 2 - 1] + sortedMs[n / 2]);
    size_t p99Idx = std::min(n - 1, static_cast<size_t>(std::ceil(static_cast<double>(n) * 0.99)) - 1);
    double p99Ms  = sortedMs[p99Idx];
    double minMs  = sortedMs.front();
    double maxMs  = sortedMs.back();

    VkExtent2D ext   = vkCtx.swapchainExtent();
    VkExtent2D rtExt = renderer.internalRtExtent();
    const bool rtOn  = renderer.effectiveRtActive();
    std::string drvVer = vkCtx.driverVersionString();
    double vramMb = static_cast<double>(vkCtx.allocatedGpuBytes()) / (1024.0 * 1024.0);

    char rtResBuf[64];
    if (rtOn) std::snprintf(rtResBuf, sizeof(rtResBuf), "%ux%u (half-res + full-res temporal upsample)", rtExt.width, rtExt.height);
    else      std::snprintf(rtResBuf, sizeof(rtResBuf), "N/A (Raster path active)");

    const wchar_t* modeCsvName = rtOn ? L"benchmark_race_rt_on.csv" : L"benchmark_race_rt_off.csv";
    const wchar_t* modeSumName = rtOn ? L"benchmark_race_rt_on_summary.txt" : L"benchmark_race_rt_off_summary.txt";

    auto writeCsvToPath = [&](const std::wstring& csvPath) {
        std::ofstream out(csvPath, std::ios::trunc);
        if (!out.is_open()) return;
        char line[512];
        std::snprintf(line, sizeof(line), "# GPU: %s\n", vkCtx.gpuName().c_str()); out << line;
        std::snprintf(line, sizeof(line), "# DriverVersion: %s (0x%08X)\n", drvVer.c_str(), vkCtx.driverVersionRaw()); out << line;
        std::snprintf(line, sizeof(line), "# RequestedRTMode: %s\n", rtModeName(renderer.requestedRtMode())); out << line;
        std::snprintf(line, sizeof(line), "# ActiveReflectionPath: %s\n", renderer.activeReflectionPathLabel()); out << line;
        std::snprintf(line, sizeof(line), "# InternalRTResolution: %s\n", rtResBuf); out << line;
        std::snprintf(line, sizeof(line), "# OutputResolution: %ux%u\n", ext.width, ext.height); out << line;
        std::snprintf(line, sizeof(line), "# PresentMode: %s\n", vkCtx.presentModeName()); out << line;
        std::snprintf(line, sizeof(line), "# Settings: MSAA=%ux, Shadows=%u, ProbeFaces=%d, Cars=%d, Seed=%llu\n",
                      static_cast<uint32_t>(vkCtx.msaaSamples()), renderer.settings().shadowMapSize,
                      renderer.settings().cubemapFacesPerFrame,
                      (opts.sessionMode == SessionMode::Race4Car) ? 4 : 1,
                      static_cast<unsigned long long>(opts.seed)); out << line;
        std::snprintf(line, sizeof(line), "# AllocatedGpuMemoryMB: %.2f\n", vramMb); out << line;
        if (rtOn && renderer.hasValidRtGpuTimestamps()) {
            std::snprintf(line, sizeof(line), "# LastASUpdateGpuMs: %.4f\n", renderer.lastAsUpdateGpuMs()); out << line;
            std::snprintf(line, sizeof(line), "# LastRTReflectionsGpuMs: %.4f\n", renderer.lastRtReflectionsGpuMs()); out << line;
        }
        std::snprintf(line, sizeof(line), "# WarmupExcludedSeconds: %.2f\n", warmupSec); out << line;
        std::snprintf(line, sizeof(line), "# MeasuredDurationSeconds: %.3f\n", measuredDurationSec); out << line;
        std::snprintf(line, sizeof(line), "# TotalMeasuredFrames: %zu\n", frameTimesMs.size()); out << line;
        std::snprintf(line, sizeof(line), "# AverageFPS: %.2f\n", avgFps); out << line;
        std::snprintf(line, sizeof(line), "# AverageFrameTimeMs: %.4f\n", avgMs); out << line;
        std::snprintf(line, sizeof(line), "# MedianFrameTimeMs: %.4f\n", medianMs); out << line;
        std::snprintf(line, sizeof(line), "# P99FrameTimeMs: %.4f\n", p99Ms); out << line;
        std::snprintf(line, sizeof(line), "# MinFrameTimeMs: %.4f\n", minMs); out << line;
        std::snprintf(line, sizeof(line), "# MaxFrameTimeMs: %.4f\n", maxMs); out << line;
        out << "frame_index,elapsed_s,frame_time_ms,instant_fps\n";

        double accumS = 0.0;
        for (size_t i = 0; i < frameTimesMs.size(); ++i) {
            double ms = frameTimesMs[i];
            accumS += ms * 0.001;
            double ifps = (ms > 1e-6) ? (1000.0 / ms) : 0.0;
            std::snprintf(line, sizeof(line), "%zu,%.6f,%.4f,%.2f\n", i, accumS, ms, ifps);
            out << line;
        }
    };

    writeCsvToPath(modeCsvName);
    writeCsvToPath(exeDir + L"\\" + modeCsvName);
    writeCsvToPath(L"benchmark_frames.csv");
    writeCsvToPath(exeDir + L"\\benchmark_frames.csv");

    char rtGpuLine[160];
    if (rtOn && renderer.hasValidRtGpuTimestamps()) {
        std::snprintf(rtGpuLine, sizeof(rtGpuLine), "TLAS Build %.3f ms, RT Reflections %.3f ms (%u inst)",
                      renderer.lastAsUpdateGpuMs(), renderer.lastRtReflectionsGpuMs(), renderer.lastTlasInstanceCount());
    } else {
        std::snprintf(rtGpuLine, sizeof(rtGpuLine), "N/A");
    }

    char summary[1600];
    std::snprintf(
        summary, sizeof(summary),
        "============================================================\n"
        " Costa Veloce — 60s 4-Car Race Graphics Benchmark Results\n"
        "============================================================\n"
        " GPU                     : %s\n"
        " Driver Version          : %s\n"
        " Requested RT Mode       : %s\n"
        " Active Reflection Path  : %s\n"
        " Internal RT Resolution  : %s\n"
        " RT GPU Pass Timings     : %s\n"
        " Output Resolution       : %ux%u\n"
        " Present Mode            : %s\n"
        " Settings                : %ux MSAA, Shadows %u, Seed %llu, %d Cars\n"
        " Allocated GPU Memory    : %.1f MB (Device VRAM: %llu MB)\n"
        " Warmup Excluded         : %.2f s\n"
        " Measured Duration       : %.2f s\n"
        " Total Measured Frames   : %zu\n"
        " Average FPS             : %.2f FPS\n"
        " Average Frame Time      : %.3f ms\n"
        " Median Frame Time (P50) : %.3f ms (%.1f FPS)\n"
        " 99th Percentile (P99)   : %.3f ms (%.1f FPS)\n"
        " Min / Max Frame Time    : %.3f ms / %.3f ms\n"
        " CSV Saved               : %ls\n"
        "============================================================\n",
        vkCtx.gpuName().c_str(),
        drvVer.c_str(),
        rtModeName(renderer.requestedRtMode()),
        renderer.activeReflectionPathLabel(),
        rtResBuf,
        rtGpuLine,
        ext.width, ext.height,
        vkCtx.presentModeName(),
        static_cast<uint32_t>(vkCtx.msaaSamples()),
        renderer.settings().shadowMapSize,
        static_cast<unsigned long long>(opts.seed),
        (opts.sessionMode == SessionMode::Race4Car) ? 4 : 1,
        vramMb, static_cast<unsigned long long>(vkCtx.deviceLocalVramMB()),
        warmupSec,
        measuredDurationSec,
        frameTimesMs.size(),
        avgFps,
        avgMs,
        medianMs, (medianMs > 1e-4) ? (1000.0 / medianMs) : 0.0,
        p99Ms, (p99Ms > 1e-4) ? (1000.0 / p99Ms) : 0.0,
        minMs, maxMs,
        modeCsvName
    );

    {
        std::ofstream sumOut(modeSumName, std::ios::trunc);
        if (sumOut.is_open()) sumOut << summary;
        std::ofstream sumOut2(exeDir + L"\\" + modeSumName, std::ios::trunc);
        if (sumOut2.is_open()) sumOut2 << summary;
        std::ofstream sumCompat(L"benchmark_summary.txt", std::ios::trunc);
        if (sumCompat.is_open()) sumCompat << summary;
    }

    if (AttachConsole(ATTACH_PARENT_PROCESS)) {
        FILE* fpOut = nullptr;
        freopen_s(&fpOut, "CONOUT$", "w", stdout);
        std::printf("\n%s", summary);
        std::fflush(stdout);
    }
    OutputDebugStringA(summary);
}

void writeSessionStateDump(const std::wstring& path, const RaceSession& session) {
    std::ofstream out(path, std::ios::trunc);
    if (!out.is_open()) return;
    char line[256];
    std::snprintf(line, sizeof(line), "ticks=%llu clock=%.6f phase=%d cars=%d\n",
                  static_cast<unsigned long long>(session.totalExecutedTicks()),
                  session.raceClockS(),
                  static_cast<int>(session.phase()),
                  session.carCount());
    out << line;
    for (int c = 0; c < session.carCount(); ++c) {
        const auto& e  = session.carEntry(c);
        const auto& st = e.physics.state();
        std::snprintf(line, sizeof(line),
                      "car[%d] rank=%d lap=%d gate=%u pos=(%.6f,%.6f,%.6f) vel=(%.6f,%.6f,%.6f) pen=%.2f\n",
                      c, e.liveRank, e.currentLap, e.nextGateIdx,
                      st.position.x, st.position.y, st.position.z,
                      st.linearVel.x, st.linearVel.y, st.linearVel.z,
                      e.totalPenaltyS);
        out << line;
    }
}

// Configure exact camera & car pose matching our 4 unmodified Round 1 baseline captures
void setupMatchedBaselineAfterScene(
    int viewId, const Track& track, RaceSession& session, Camera& camera, EffectsSystem& effects)
{
    effects.clear();
    if (viewId >= 2) {
        // Advance session past 3s countdown + 1.5s GO banner (600 ticks) so HUD is clean Racing state!
        VehicleControls idle{};
        for (int t = 0; t < 600; ++t) session.stepFixedTick(idle);
    }
    if (viewId == 1) {
        // View 1: Start Grid & Coastal Arch Descent (exact solo time-trial start pose s = 0)
        TrackSample s0 = track.sampleAtS(0.0f);
        Quat rot = Quat::fromBasis(s0.right, s0.up, -s0.forward);
        session.mutableVehicle().reset(s0.center + s0.up * 0.48f, rot);
        session.mutableVehicle().settleOnTrack(&track, 72);
        camera.setMode(CameraMode::Chase, session.mutableVehicle().state(), &track);
        camera.snapToVehicle(session.mutableVehicle().state(), &track);
    } else if (viewId == 2) {
        // View 2: Coastal Braking-Zone Puddle & Wheel Spray (s = 320 m approaching 332 m pool at ~125 km/h)
        TrackSample sp = track.sampleAtS(314.0f);
        Quat rot = Quat::fromBasis(sp.right, sp.up, -sp.forward);
        auto& phys = session.mutableVehicle();
        phys.reset(sp.center - sp.right * 1.4f + sp.up * 0.48f, rot);
        phys.settleOnTrack(&track, 40);
        phys.mutableState().linearVel = sp.forward * 33.5f;
        phys.mutableState().gear      = 5;
        phys.mutableState().engineRpm = 5600.0f;
        for (int i = 0; i < 4; ++i) phys.mutableState().wheels[i].angularVelRadS = 33.5f / 0.335f;
        VehicleControls ctrl{}; ctrl.keyW = true;
        for (int step = 0; step < 68; ++step) {
            phys.step(VehicleConfig::kFixedDt, ctrl, &track, false);
            if (step % 2 == 0) effects.update(1.0f / 60.0f, phys.state(), &track);
        }
        camera.setMode(CameraMode::Chase, phys.state(), &track);
        camera.snapToVehicle(phys.state(), &track);
    } else if (viewId == 3) {
        // View 3: Hairpin Approach & Mediterranean Hillside Pines (s = 1365 m past 150/100/50m boards)
        TrackSample sp = track.sampleAtS(1366.0f);
        Quat rot = Quat::fromBasis(sp.right, sp.up, -sp.forward);
        auto& phys = session.mutableVehicle();
        phys.reset(sp.center - sp.right * 1.8f + sp.up * 0.48f, rot);
        phys.settleOnTrack(&track, 48);
        phys.mutableState().brakeAmount = 0.85f;
        camera.setMode(CameraMode::Chase, phys.state(), &track);
        camera.snapToVehicle(phys.state(), &track);
    } else if (viewId == 4) {
        // View 4: Rock-Cut Covered Gallery Interior with Transverse Concrete Beams & Headlights
        float galS = 1860.0f;
        for (const auto& s : track.samples()) {
            if (s.gallery > 0.85f) { galS = s.s + 38.0f; break; }
        }
        TrackSample sp = track.sampleAtS(galS);
        Quat rot = Quat::fromBasis(sp.right, sp.up, -sp.forward);
        auto& phys = session.mutableVehicle();
        phys.reset(sp.center + sp.up * 0.48f, rot);
        phys.settleOnTrack(&track, 48);
        camera.setMode(CameraMode::Chase, phys.state(), &track);
        camera.snapToVehicle(phys.state(), &track);
    }
}

// Configure deterministic scene where an off-screen bright Yellow rival sits strictly ABOVE the top
// edge of the direct camera frustum beside a standing-water puddle, while its reflection is clearly
// visible inside the puddle under Hardware RT (and compared from the exact same camera under --rt off)!
void setupOffscreenRivalPuddleScene(
    const Track& track, RaceSession& session, VehicleState outCars[4], CarArchetype outArchs[4], Camera& camera)
{
    // Advance session past countdown + GO banner (600 ticks) so no center banner overlays the comparison
    VehicleControls idle{};
    for (int t = 0; t < 600; ++t) session.stepFixedTick(idle);

    outArchs[0] = CarArchetype::PlayerRedCoupe;
    outArchs[1] = CarArchetype::YellowHotHatch;
    outArchs[2] = CarArchetype::BlueMidEngine;
    outArchs[3] = CarArchetype::GreenFastbackGT;

    // Pool #1 sits at s = 332 m (left-center basin, lat = -1.6 m, maxDepth = 9.5 mm).
    // Zone 6 Hairpin Braking Pool sits at s = 1368 m (left-center basin, lat = -1.7 m, maxDepth = 11.5 mm)
    // on an uphill climb away from direct sun glare so puddle reflections are rich, high-contrast & vivid!
    // Place Player (Red Aurelia V6RS) on the drier right lane at s = 1363.0 m, lat = +1.35 m.
    TrackSample sPlayer = track.sampleAtS(1363.0f);
    VehiclePhysics p0;
    VehicleConfig cfg0; cfg0.applyArchetypeGeometry(outArchs[0]); p0.setConfig(cfg0);
    p0.reset(sPlayer.center + sPlayer.right * 1.35f + sPlayer.up * 0.48f,
             Quat::fromBasis(sPlayer.right, sPlayer.up, -sPlayer.forward));
    p0.settleOnTrack(&track, 60);
    outCars[0] = p0.state();
    outCars[0].brakeAmount = 1.0f;

    // Place Yellow rival (Fulmine RS3) on the uphill rim of the 11.5 mm pool (s = 1366.4 m, lat = -1.75 m)
    TrackSample sYellow = track.sampleAtS(1366.4f);
    VehiclePhysics p1;
    VehicleConfig cfg1; cfg1.applyArchetypeGeometry(outArchs[1]); p1.setConfig(cfg1);
    p1.reset(sYellow.center - sYellow.right * 1.75f + sYellow.up * 0.48f,
             Quat::fromBasis(sYellow.right, sYellow.up, -sYellow.forward));
    p1.settleOnTrack(&track, 60);
    outCars[1] = p1.state();
    outCars[1].brakeAmount = 1.0f;

    // Place Blue & Green far behind the camera at s = 1310 m / 1295 m so ZERO rivals appear in the direct view!
    TrackSample sBlue = track.sampleAtS(1310.0f);
    VehiclePhysics p2;
    VehicleConfig cfg2; cfg2.applyArchetypeGeometry(outArchs[2]); p2.setConfig(cfg2);
    p2.reset(sBlue.center + sBlue.right * 1.2f + sBlue.up * 0.48f,
             Quat::fromBasis(sBlue.right, sBlue.up, -sBlue.forward));
    p2.settleOnTrack(&track, 40);
    outCars[2] = p2.state();

    TrackSample sGreen = track.sampleAtS(1295.0f);
    VehiclePhysics p3;
    VehicleConfig cfg3; cfg3.applyArchetypeGeometry(outArchs[3]); p3.setConfig(cfg3);
    p3.reset(sGreen.center - sGreen.right * 1.2f + sGreen.up * 0.48f,
             Quat::fromBasis(sGreen.right, sGreen.up, -sGreen.forward));
    p3.settleOnTrack(&track, 40);
    outCars[3] = p3.state();

    // Natural chase-height camera at s = 1357.6 m (48-deg FOV): frames the Player Aurelia V6RS rear 3/4
    // on the right and the deep 11.5 mm standing-water pool on the left, while pitching just below the
    // uphill Yellow rival's rear tires (maxNdcY < -1.03, 100% off-screen above top border)!
    TrackSample sCam = track.sampleAtS(1357.6f);
    Vec3 camPos  = sCam.center - sCam.right * 0.25f + sCam.up * 1.52f;
    Vec3 baseAim = track.sampleAtS(1363.6f).center + sCam.right * 0.05f;

    CarArchetypeSpec ySpec = getCarArchetypeSpec(outArchs[1]);
    for (float pitchDrop = 0.0f; pitchDrop <= 5.5f; pitchDrop += 0.05f) {
        camera.setFixedPose(camPos, baseAim - sCam.up * pitchDrop, Vec3(0.0f, 1.0f, 0.0f), 48.0f);
        Mat4 vp = camera.projMatrix(16.0f / 9.0f) * camera.viewMatrix();
        float maxNdcY = -10.0f;
        for (int sx = -1; sx <= 1; sx += 2) {
            for (int sy = -1; sy <= 1; sy += 2) {
                for (int sz = -1; sz <= 1; sz += 2) {
                    Vec3 localCorner(sx * (ySpec.hullHalfWidth + 0.15f),
                                     ySpec.hullCenterY + sy * (ySpec.hullHalfHeight + 0.25f),
                                     sz * (ySpec.hullHalfLength + 0.15f));
                    Vec3 wc = outCars[1].position + outCars[1].rotation.rotate(localCorner);
                    Vec4 clip = vp * Vec4(wc, 1.0f);
                    if (clip.w > 0.05f) {
                        maxNdcY = std::max(maxNdcY, clip.y / clip.w);
                    }
                }
            }
        }
        if (maxNdcY < -1.03f) {
            break;
        }
    }
}

} // namespace

int WINAPI wWinMain(HINSTANCE hInstance, HINSTANCE /*hPrevInstance*/, PWSTR /*pCmdLine*/, int nCmdShow) {
    SetProcessDpiAwarenessContext(DPI_AWARENESS_CONTEXT_PER_MONITOR_AWARE_V2);

    const CliOptions cli = parseCommandLineOptions();
    const std::wstring exeDir = getExecutableDirectory();
    const bool deterministicCapture = (!cli.captureOutPath.empty() &&
                                       (cli.captureTick >= 0 || cli.baselineViewId > 0 || cli.puddleOffscreenPose));
    const bool uncappedSwapchain = cli.benchmarkMode || cli.smokeLifecycleTest || deterministicCapture;

    // 1. Register Win32 Window Class & Create Native-Resolution Window (ZERO GDI drawing!)
    AppRuntime app{};
    app.benchmarkMode = cli.benchmarkMode;
    app.clientWidth   = cli.initWidth;
    app.clientHeight  = cli.initHeight;
    app.showF3Diag    = cli.startF3;

    WNDCLASSEXW wc{};
    wc.cbSize        = sizeof(WNDCLASSEXW);
    wc.style         = CS_HREDRAW | CS_VREDRAW;
    wc.lpfnWndProc   = mainWndProc;
    wc.hInstance     = hInstance;
    wc.hCursor       = LoadCursorW(nullptr, IDC_ARROW);
    wc.lpszClassName = L"CostaVeloceVulkanWindowClass";
    if (!RegisterClassExW(&wc)) {
        MessageBoxW(nullptr, L"Failed to register Win32 window class.", L"Costa Veloce — Error", MB_ICONERROR);
        return 1;
    }

    DWORD winStyle = WS_OVERLAPPEDWINDOW;
    RECT winRect{0, 0, static_cast<LONG>(app.clientWidth), static_cast<LONG>(app.clientHeight)};
    AdjustWindowRectEx(&winRect, winStyle, FALSE, 0);
    int outerW = winRect.right - winRect.left;
    int outerH = winRect.bottom - winRect.top;

    int screenW = GetSystemMetrics(SM_CXSCREEN);
    int screenH = GetSystemMetrics(SM_CYSCREEN);
    int posX = std::max(0, (screenW - outerW) / 2);
    int posY = std::max(0, (screenH - outerH) / 2);

    const wchar_t* title = cli.benchmarkMode
        ? L"Costa Veloce — 4-Car Coastal Race [Vulkan 1.3 Benchmark]"
        : ((cli.sessionMode == SessionMode::TimeTrialSolo)
            ? L"Costa Veloce — Aurelia V6RS [Time Trial]"
            : L"Costa Veloce — 4-Car Coastal Race");

    // When screen is exactly 1920x1080 and window decorations exceed desktop bounds, use borderless WS_POPUP
    // so GetClientRect is guaranteed exact 1920x1080 pixels without Windows clamping outer frame height!
    if (app.clientWidth >= static_cast<uint32_t>(screenW) &&
        app.clientHeight >= static_cast<uint32_t>(screenH))
    {
        winStyle = WS_POPUP;
        posX   = 0;
        posY   = 0;
        outerW = static_cast<int>(app.clientWidth);
        outerH = static_cast<int>(app.clientHeight);
    }

    HWND hwnd = CreateWindowExW(
        0, wc.lpszClassName, title, winStyle,
        posX, posY, outerW, outerH,
        nullptr, nullptr, hInstance, &app);
    if (!hwnd) {
        MessageBoxW(nullptr, L"Failed to create Win32 application window.", L"Costa Veloce — Error", MB_ICONERROR);
        return 2;
    }
    app.hwnd = hwnd;
    ShowWindow(hwnd, nCmdShow);
    UpdateWindow(hwnd);

    RECT clientRc{};
    GetClientRect(hwnd, &clientRc);
    app.clientWidth  = static_cast<uint32_t>(std::max<LONG>(1, clientRc.right - clientRc.left));
    app.clientHeight = static_cast<uint32_t>(std::max<LONG>(1, clientRc.bottom - clientRc.top));

    // 2. Build Deterministic Track, All 4 Distinct Car Archetype Meshes, Session & Vulkan 1.3 Renderer
    // Allocate large world/session/renderer objects on the heap so WinMain stack usage stays tiny (< 8 KB)!
    auto trackPtr = std::make_unique<Track>();
    Track& track = *trackPtr;
    track.generate(true, 20261221ULL);

    auto carMeshesPtr = std::make_unique<std::array<CarModelMeshes, static_cast<size_t>(CarArchetype::Count)>>();
    auto& carMeshes = *carMeshesPtr;
    for (size_t c = 0; c < static_cast<size_t>(CarArchetype::Count); ++c) {
        auto arch = static_cast<CarArchetype>(c);
        VehicleConfig cfg{};
        cfg.applyArchetypeGeometry(arch);
        carMeshes[c] = CarMeshBuilder::build(cfg, arch);
    }

    const std::wstring recordsFile = (cli.sessionMode == SessionMode::Race4Car)
        ? (exeDir + L"\\race_records.dat")
        : (exeDir + L"\\records.dat");

    auto sessionPtr = std::make_unique<RaceSession>();
    RaceSession& session = *sessionPtr;
    SessionMode effectiveSessionMode = (cli.baselineViewId > 0) ? SessionMode::TimeTrialSolo : cli.sessionMode;
    session.initializeSession(&track, effectiveSessionMode, recordsFile, cli.seed);

    if (cli.benchmarkMode || cli.autoDrivePlayer) {
        // Physics-driven Expert AI pilots Car 0 from P4 through all 4 cars, wet zones, spray & overtakes!
        session.setPlayerAiOverride(true, AiSkillTier::ExpertBlue);
    }

    Camera camera;
    if (cli.startHoodCam) {
        camera.setMode(CameraMode::Hood, session.renderVehicleState(), &track);
    }
    {
        VehicleState initCars[RaceSession::kMaxCars]{};
        for (int c = 0; c < session.carCount(); ++c) initCars[c] = session.renderCarState(c);
        camera.snapToVehicle(initCars[0], &track, initCars, session.carCount(), 0);
    }

    auto effectsPtr = std::make_unique<EffectsSystem>();
    EffectsSystem& effects = *effectsPtr;

    if (cli.findPhotoTicks) {
        session.setPlayerAiOverride(true, AiSkillTier::ExpertBlue);
        std::ofstream pf(L"Results\\photo_ticks.txt", std::ios::trunc);
        VehicleControls idle{};
        for (int frame = 1; frame <= 10500; ++frame) {
            session.updateFrame(1.0f / 60.0f, idle);
            uint64_t tick = session.totalExecutedTicks();
            const auto& e0 = session.carEntry(0);
            float p0Water = 0.0f;
            for (int w = 0; w < 4; ++w) p0Water = std::max(p0Water, e0.physics.state().wheels[w].waterDepthMm);
            for (int r = 1; r < session.carCount(); ++r) {
                const auto& er = session.carEntry(r);
                float ds = er.trackS - e0.trackS;
                if (ds > track.totalLength() * 0.5f)  ds -= track.totalLength();
                if (ds < -track.totalLength() * 0.5f) ds += track.totalLength();
                float rWater = 0.0f;
                for (int w = 0; w < 4; ++w) rWater = std::max(rWater, er.physics.state().wheels[w].waterDepthMm);

                if (std::fabs(ds) < 3.5f && tick > 500) {
                    pf << "[OVERTAKE] tick=" << tick << " s0=" << e0.trackS << " rival=" << r
                       << " ds=" << ds << " dLat=" << (er.lateralOffsetM - e0.lateralOffsetM)
                       << " spdKmh=" << e0.physics.state().speedKmh() << "\n";
                }
                if (ds > 5.0f && ds < 22.0f && rWater > 4.0f && er.physics.state().speedKmh() > 90.0f) {
                    pf << "[RIVAL_SPRAY] tick=" << tick << " s0=" << e0.trackS << " rival=" << r
                       << " ds=" << ds << " rWaterMm=" << rWater << " p0WaterMm=" << p0Water
                       << " spdKmh=" << er.physics.state().speedKmh() << "\n";
                }
            }
            if (p0Water > 5.0f && e0.physics.state().brakeAmount > 0.3f) {
                pf << "[PLAYER_BRAKE_PUDDLE] tick=" << tick << " s0=" << e0.trackS
                   << " p0WaterMm=" << p0Water << " brk=" << e0.physics.state().brakeAmount << "\n";
            }
        }
        return 0;
    }

    auto vkContextPtr = std::make_unique<VulkanContext>();
    VulkanContext& vkContext = *vkContextPtr;
    if (!vkContext.initialize(hInstance, hwnd, app.clientWidth, app.clientHeight,
                              uncappedSwapchain, cli.rtMode, cli.simulateNoRt))
    {
        MessageBoxW(hwnd,
                    L"Failed to initialize Vulkan 1.3 graphics device.\nPlease ensure an up-to-date GPU driver with Vulkan 1.3 support is installed.",
                    L"Costa Veloce — Vulkan Error", MB_ICONERROR);
        return 3;
    }

    auto rendererPtr = std::make_unique<VulkanRenderer>();
    VulkanRenderer& renderer = *rendererPtr;
    if (!renderer.initialize(&vkContext, exeDir, track, carMeshes, cli.rtMode)) {
        MessageBoxW(hwnd,
                    L"Failed to initialize Vulkan renderer or SPIR-V shaders (expected 'shaders' directory next to executable).",
                    L"Costa Veloce — Renderer Error", MB_ICONERROR);
        vkContext.shutdown();
        return 4;
    }

    app.track    = &track;
    app.session  = &session;
    app.camera   = &camera;
    app.effects  = &effects;
    app.renderer = &renderer;

    // ------------------------------------------------------------------------
    // Deterministic Screenshot Capture Fast-Path (exact tick & camera invariance!)
    // ------------------------------------------------------------------------
    if (deterministicCapture) {
        constexpr float kFixedFrameDt = 1.0f / 60.0f; // Exactly 2 physics ticks (120 Hz) per frame
        float simElapsed = 0.0f;

        if (cli.puddleOffscreenPose) {
            VehicleState customCars[4]{};
            CarArchetype customArchs[4]{};
            setupOffscreenRivalPuddleScene(track, session, customCars, customArchs, camera);
            renderer.notifyTeleport();
            FrameTelemetry tel{};
            tel.fps         = 120.0f;
            tel.frameTimeMs = 8.33f;
            tel.showF3Diag  = app.showF3Diag;
            for (int settle = 0; settle < 18; ++settle) {
                renderer.renderFrame(kFixedFrameDt, 2.5f + settle * kFixedFrameDt,
                                     track, session, customCars, 4, 0,
                                     camera, effects, tel, true, customArchs);
            }
            renderer.saveLastSwapchainImage(cli.captureOutPath);
        } else if (cli.baselineViewId > 0) {
            setupMatchedBaselineAfterScene(cli.baselineViewId, track, session, camera, effects);
            renderer.notifyTeleport();
            VehicleState soloCar = session.mutableVehicle().state();
            CarArchetype soloArch = CarArchetype::PlayerRedCoupe;
            FrameTelemetry tel{};
            tel.fps         = 120.0f;
            tel.frameTimeMs = 8.33f;
            tel.showF3Diag  = app.showF3Diag;
            for (int settle = 0; settle < 18; ++settle) {
                renderer.renderFrame(kFixedFrameDt, 1.5f + settle * kFixedFrameDt,
                                     track, session, &soloCar, 1, 0,
                                     camera, effects, tel, true, &soloArch);
            }
            renderer.saveLastSwapchainImage(cli.captureOutPath);
        } else {
            const uint64_t targetTick = static_cast<uint64_t>(std::max<int64_t>(0, cli.captureTick));
            const uint64_t renderLeadTicks = 36u; // Render last 18 frames on GPU for live exposure & RT history
            VehicleControls idleCtrl{};

            while (session.totalExecutedTicks() < targetTick) {
                MSG msg{};
                while (PeekMessageW(&msg, nullptr, 0, 0, PM_REMOVE)) {
                    TranslateMessage(&msg);
                    DispatchMessageW(&msg);
                }

                session.updateFrame(kFixedFrameDt, idleCtrl);
                simElapsed += kFixedFrameDt;

                VehicleState renderCars[RaceSession::kMaxCars]{};
                int carCnt = session.carCount();
                for (int c = 0; c < carCnt; ++c) {
                    renderCars[c] = session.renderCarState(c);
                    if (session.consumeCarTeleportFlag(c)) {
                        effects.breakCarRibbons(c);
                        if (c == 0) {
                            camera.snapToVehicle(renderCars[0], &track, renderCars, carCnt, 0);
                            renderer.notifyTeleport();
                        }
                    }
                }
                if (cli.startHoodCam && camera.mode() != CameraMode::Hood) {
                    camera.setMode(CameraMode::Hood, renderCars[0], &track);
                }
                camera.update(kFixedFrameDt, renderCars[0], &track, renderCars, carCnt, 0);
                effects.updateMultiCar(kFixedFrameDt, renderCars, carCnt, &track);

                if (session.totalExecutedTicks() + renderLeadTicks >= targetTick) {
                    FrameTelemetry tel{};
                    tel.fps         = 120.0f;
                    tel.frameTimeMs = 8.33f;
                    tel.showF3Diag  = app.showF3Diag;
                    renderer.renderFrame(kFixedFrameDt, simElapsed,
                                         track, session, renderCars, carCnt, 0,
                                         camera, effects, tel, true);
                }
            }

            if (!cli.dumpStatePath.empty()) {
                writeSessionStateDump(cli.dumpStatePath, session);
            }

            if (cli.capturePauseMenu) {
                session.setPaused(true);
                app.pauseSelection = 2; // Highlight Ray Tracing graphics option
            }

            VehicleState finalCars[RaceSession::kMaxCars]{};
            int carCnt = session.carCount();
            for (int c = 0; c < carCnt; ++c) finalCars[c] = session.renderCarState(c);
            if (cli.startHoodCam && camera.mode() != CameraMode::Hood) {
                camera.setMode(CameraMode::Hood, finalCars[0], &track);
            }
            FrameTelemetry tel{};
            tel.fps                = 120.0f;
            tel.frameTimeMs        = 8.33f;
            tel.showF3Diag         = app.showF3Diag;
            tel.pauseMenuSelection = app.pauseSelection;

            // Render final settled frame(s) at exact targetTick without advancing simulation further
            int freezeFrames = (targetTick == 0) ? 14 : 4;
            for (int k = 0; k < freezeFrames; ++k) {
                renderer.renderFrame(kFixedFrameDt, simElapsed,
                                     track, session, finalCars, carCnt, 0,
                                     camera, effects, tel, true);
            }
            renderer.saveLastSwapchainImage(cli.captureOutPath);
        }

        renderer.shutdown();
        vkContext.shutdown();
        return 0;
    }

    // ------------------------------------------------------------------------
    // 3. Interactive & 60-Second "--benchmark --race" High-Precision QPC Loop
    // ------------------------------------------------------------------------
    LARGE_INTEGER qpcFreq{};
    LARGE_INTEGER prevTick{};
    QueryPerformanceFrequency(&qpcFreq);
    QueryPerformanceCounter(&prevTick);
    const double invFreq = 1.0 / static_cast<double>(qpcFreq.QuadPart);

    double totalElapsedSec = 0.0;
    float  smoothedFps     = 60.0f;
    float  smoothedFrameMs = 16.67f;

    // "--benchmark" state: 3.50 s excluded warmup (> 3 s required!) + 60.00 s measured uncapped 4-car race!
    constexpr double kBenchmarkWarmupSec  = 3.50;
    constexpr double kBenchmarkMeasureSec = 60.00;
    double           benchTotalSec        = 0.0;
    double           benchMeasuredSec     = 0.0;
    std::vector<double> benchFrameTimesMs;
    if (cli.benchmarkMode) {
        benchFrameTimesMs.reserve(24000);
        // Pre-advance countdown to 0.4 s before GO so during the 3.5 s warmup all 4 cars launch off
        // the staggered grid under the start arch and enter full racing speed before measurement begins!
        VehicleControls noCtrl{};
        for (int pre = 0; pre < 310; ++pre) {
            session.stepFixedTick(noCtrl);
        }
        VehicleState initCars[RaceSession::kMaxCars]{};
        for (int c = 0; c < session.carCount(); ++c) initCars[c] = session.renderCarState(c);
        camera.snapToVehicle(initCars[0], &track, initCars, session.carCount(), 0);
        renderer.notifyTeleport();
    }

    int smokeStage = 0;

    MSG msg{};
    while (!app.shouldQuit) {
        while (PeekMessageW(&msg, nullptr, 0, 0, PM_REMOVE)) {
            if (msg.message == WM_QUIT) {
                app.shouldQuit = true;
            }
            TranslateMessage(&msg);
            DispatchMessageW(&msg);
        }
        if (app.shouldQuit) break;

        if (app.minimized || app.clientWidth == 0 || app.clientHeight == 0) {
            if (cli.smokeLifecycleTest && smokeStage == 3) {
                ShowWindow(hwnd, SW_RESTORE);
                smokeStage = 4;
            }
            Sleep(16);
            QueryPerformanceCounter(&prevTick);
            continue;
        }

        if (app.pendingResize) {
            app.pendingResize = false;
            renderer.onResize(app.clientWidth, app.clientHeight, uncappedSwapchain);
        }

        LARGE_INTEGER nowTick{};
        QueryPerformanceCounter(&nowTick);
        double rawDt = static_cast<double>(nowTick.QuadPart - prevTick.QuadPart) * invFreq;
        prevTick = nowTick;

        double clampedDt = std::clamp(rawDt, 0.00005, 0.25);
        float dt = static_cast<float>(clampedDt);
        totalElapsedSec += clampedDt;

        float instMs  = static_cast<float>(rawDt * 1000.0);
        float instFps = (rawDt > 1e-6) ? static_cast<float>(1.0 / rawDt) : 0.0f;
        smoothedFrameMs = lerpf(smoothedFrameMs, instMs, 0.10f);
        smoothedFps     = lerpf(smoothedFps, instFps, 0.10f);

        FrameTelemetry telemetry{};
        telemetry.fps                = smoothedFps;
        telemetry.frameTimeMs        = smoothedFrameMs;
        telemetry.showF3Diag         = app.showF3Diag;
        telemetry.pauseMenuSelection = app.pauseSelection;

        if (cli.benchmarkMode) {
            benchTotalSec += rawDt;
            if (benchTotalSec > kBenchmarkWarmupSec) {
                benchFrameTimesMs.push_back(rawDt * 1000.0);
                benchMeasuredSec += rawDt;
            }

            VehicleControls aiDummy{};
            session.updateFrame(dt, aiDummy);

            telemetry.benchmarkHud         = true;
            telemetry.benchmarkProgressSec = static_cast<float>(std::max(0.0, benchMeasuredSec));

            if (benchMeasuredSec >= kBenchmarkMeasureSec) {
                app.shouldQuit = true;
            }
        } else {
            // Automated lifecycle & Vulkan validation exercise (--verify-lifecycle):
            // countdown -> 4-car launch -> hood/chase camera cut -> R recovery -> resize 1280x720 ->
            // minimize & restore -> RT mode toggle -> pause -> restart -> clean exit
            if (cli.smokeLifecycleTest) {
                if (totalElapsedSec > 0.3 && smokeStage == 0) {
                    app.showF3Diag = true;
                    smokeStage = 1;
                } else if (totalElapsedSec > 3.2 && totalElapsedSec < 4.6) {
                    app.scanDown[kScanW] = true;
                    app.scanDown[kScanD] = (totalElapsedSec > 3.8);
                } else if (totalElapsedSec >= 4.6 && smokeStage == 1) {
                    app.clearAllKeys();
                    camera.toggleMode(session.renderVehicleState(), &track); // Chase -> Hood
                    renderer.notifyCameraCut();
                    app.triggerSafeRespawn();
                    RECT r720{0, 0, 1280, 720};
                    AdjustWindowRectEx(&r720, winStyle, FALSE, 0);
                    SetWindowPos(hwnd, nullptr, 40, 40, r720.right - r720.left, r720.bottom - r720.top, SWP_NOZORDER);
                    smokeStage = 2;
                } else if (totalElapsedSec >= 5.2 && smokeStage == 2) {
                    camera.toggleMode(session.renderVehicleState(), &track); // Hood -> Chase
                    renderer.notifyCameraCut();
                    renderer.cycleRtMode(1); // Exercise runtime RT/Raster switch!
                    smokeStage = 3;
                    ShowWindow(hwnd, SW_MINIMIZE);
                    continue;
                } else if (totalElapsedSec >= 5.8 && smokeStage == 4) {
                    SetWindowPos(hwnd, nullptr, posX, posY, outerW, outerH, SWP_NOZORDER);
                    renderer.cycleRtMode(1);
                    session.setPaused(false);
                    app.triggerFullRestart();
                    smokeStage = 5;
                } else if (totalElapsedSec >= 6.5 && smokeStage == 5) {
                    app.shouldQuit = true;
                }
            }

            VehicleControls controls{};
            controls.keyW         = app.scanDown[kScanW];
            controls.keyS         = app.scanDown[kScanS];
            controls.keyA         = app.scanDown[kScanA];
            controls.keyD         = app.scanDown[kScanD];
            controls.keyHandbrake = app.scanDown[kScanSpace];

            session.updateFrame(dt, controls);
        }

        VehicleState renderCars[RaceSession::kMaxCars]{};
        const int carCnt = session.carCount();
        bool playerTeleported = false;
        for (int c = 0; c < carCnt; ++c) {
            renderCars[c] = session.renderCarState(c);
            if (session.consumeCarTeleportFlag(c)) {
                effects.breakCarRibbons(c);
                if (c == 0) playerTeleported = true;
            }
        }

        if (playerTeleported) {
            camera.snapToVehicle(renderCars[0], &track, renderCars, carCnt, 0);
            renderer.notifyTeleport();
        } else if (!session.isPaused()) {
            camera.update(dt, renderCars[0], &track, renderCars, carCnt, 0);
            effects.updateMultiCar(dt, renderCars, carCnt, &track);
        }

        renderer.renderFrame(
            dt,
            static_cast<float>(totalElapsedSec),
            track,
            session,
            renderCars,
            carCnt,
            0,
            camera,
            effects,
            telemetry,
            uncappedSwapchain
        );
    }

    if (cli.benchmarkMode && !benchFrameTimesMs.empty()) {
        writeBenchmarkOutputs(exeDir, vkContext, renderer, cli, kBenchmarkWarmupSec, benchMeasuredSec, benchFrameTimesMs);
    }

    uint32_t valWarnCount = vkContext.validationWarningCount();
    uint32_t valErrCount  = vkContext.validationErrorCount();
    bool     valActive    = vkContext.validationLayerActive();

    renderer.shutdown();
    vkContext.shutdown();

    if (cli.smokeLifecycleTest) {
        std::ofstream rep(L"validation_report.txt", std::ios::trunc);
        if (rep.is_open()) {
            rep << "ValidationLayerActive: " << (valActive ? "YES" : "NO") << "\n"
                << "ValidationWarnings: " << valWarnCount << "\n"
                << "ValidationErrors: " << valErrCount << "\n";
        }
        if (valErrCount > 0 || valWarnCount > 0) {
            return 10;
        }
    }

    return 0;
}
