// Windows front end: Win32 window, keyboard (scan codes, layout independent), timers and the
// Vulkan surface. Everything visible is drawn by the renderer through Vulkan.
#ifndef VK_USE_PLATFORM_WIN32_KHR
#define VK_USE_PLATFORM_WIN32_KHR
#endif
#include <windows.h>

#include <psapi.h>

#include <vulkan/vulkan.h>

#ifdef _DEBUG
#include <crtdbg.h>
#endif

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cwchar>
#include <functional>
#include <iterator>
#include <memory>
#include <string>
#include <vector>

#include "../core/log.h"
#include "app.h"

namespace {

using namespace hr;

struct Options {
    bool benchmark = false, race = false, timeTrial = false, autopilot = false;
    bool windowed = false, fullscreen = false, noVsync = false, shots = false, soloShots = false;
    bool windowTest = false;             // --window-test: scripted exercise of the window (see WindowTest below)
    int validation = -1;                 // -1 = default (on in Debug builds)
    int width = 0, height = 0, shadow = 0;
    unsigned long long seed = 1;
    bool seedGiven = false;
    RtRequest rt = RtRequest::Auto;
    bool rtBad = false;                  // --rt with an unknown value
    std::string rtText;
    std::string rtSimulateMissing;       // test option: pretend that one ray-tracing capability is absent
    std::string shotsDir = "shots";
    std::string only;                    // --only <text>: captures whose name contains the text
    float benchSeconds = 0.0f;
};

std::string narrow(const wchar_t* w) {
    int n = WideCharToMultiByte(CP_UTF8, 0, w, -1, nullptr, 0, nullptr, nullptr);
    std::string s(static_cast<size_t>(n > 0 ? n : 1), '\0');
    WideCharToMultiByte(CP_UTF8, 0, w, -1, s.data(), n, nullptr, nullptr);
    return std::string(s.c_str());
}

App* g_app = nullptr;
HWND g_hwnd = nullptr;
bool g_running = true, g_fullscreen = false, g_inModalLoop = false, g_ready = false, g_hideCursor = true;
WINDOWPLACEMENT g_windowedPlacement{sizeof(WINDOWPLACEMENT)};
LARGE_INTEGER g_freq{}, g_last{};

double tick() {
    LARGE_INTEGER now;
    QueryPerformanceCounter(&now);
    double dt = static_cast<double>(now.QuadPart - g_last.QuadPart) / static_cast<double>(g_freq.QuadPart);
    g_last = now;
    return dt;
}

void runFrame() {
    if (!g_ready || !g_app) return;
    if (!g_app->frame(tick())) g_running = false;
}

// Physical key -> game action. Scan codes do not depend on the active keyboard layout.
bool mapKey(unsigned scan, bool extended, Key& out) {
    if (extended) {
        switch (scan) {
            case 0x48: out = Key::Gas; return true;        // arrow up
            case 0x50: out = Key::Brake; return true;      // arrow down
            case 0x4B: out = Key::Left; return true;       // arrow left
            case 0x4D: out = Key::Right; return true;      // arrow right
            case 0x1C: out = Key::Restart; return true;    // numeric-pad Enter
            default: return false;
        }
    }
    switch (scan) {
        case 0x11: out = Key::Gas; return true;            // W
        case 0x1F: out = Key::Brake; return true;          // S
        case 0x1E: out = Key::Left; return true;           // A
        case 0x20: out = Key::Right; return true;          // D
        case 0x39: out = Key::Handbrake; return true;      // Space
        case 0x13: out = Key::Respawn; return true;        // R
        case 0x1C: out = Key::Restart; return true;        // Enter
        case 0x01: out = Key::Pause; return true;          // Esc
        case 0x2E: out = Key::Camera; return true;         // C
        case 0x3D: out = Key::Diag; return true;           // F3
        case 0x3F: out = Key::ShadowQuality; return true;  // F5
        case 0x40: out = Key::ReflectionRate; return true; // F6
        default: return false;
    }
}

void toggleFullscreen() {
    DWORD style = static_cast<DWORD>(GetWindowLongPtrW(g_hwnd, GWL_STYLE));
    if (!g_fullscreen) {
        MONITORINFO mi{sizeof(MONITORINFO)};
        if (GetWindowPlacement(g_hwnd, &g_windowedPlacement) && GetMonitorInfoW(MonitorFromWindow(g_hwnd, MONITOR_DEFAULTTOPRIMARY), &mi)) {
            SetWindowLongPtrW(g_hwnd, GWL_STYLE, static_cast<LONG_PTR>((style & ~static_cast<DWORD>(WS_OVERLAPPEDWINDOW)) | WS_POPUP));
            SetWindowPos(g_hwnd, HWND_TOP, mi.rcMonitor.left, mi.rcMonitor.top, mi.rcMonitor.right - mi.rcMonitor.left, mi.rcMonitor.bottom - mi.rcMonitor.top,
                         SWP_NOOWNERZORDER | SWP_FRAMECHANGED);
            g_fullscreen = true;
        }
    } else {
        SetWindowLongPtrW(g_hwnd, GWL_STYLE, static_cast<LONG_PTR>((style & ~static_cast<DWORD>(WS_POPUP)) | WS_OVERLAPPEDWINDOW));
        SetWindowPlacement(g_hwnd, &g_windowedPlacement);
        SetWindowPos(g_hwnd, nullptr, 0, 0, 0, 0, SWP_NOMOVE | SWP_NOSIZE | SWP_NOZORDER | SWP_NOOWNERZORDER | SWP_FRAMECHANGED);
        g_fullscreen = false;
    }
}

LRESULT CALLBACK wndProc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp) {
    switch (msg) {
        case WM_CLOSE:
            g_running = false;
            return 0;
        case WM_DESTROY:
            PostQuitMessage(0);
            return 0;
        case WM_KEYDOWN:
        case WM_KEYUP:
        case WM_SYSKEYDOWN:
        case WM_SYSKEYUP: {
            const bool down = msg == WM_KEYDOWN || msg == WM_SYSKEYDOWN;
            const unsigned scan = static_cast<unsigned>((lp >> 16) & 0xFF);
            const bool extended = ((lp >> 24) & 1) != 0;
            const bool alt = (lp & (1 << 29)) != 0;
            if (down && ((scan == 0x57 && !extended) || (alt && scan == 0x1C))) {   // F11 or Alt+Enter
                if ((lp & (1 << 30)) == 0) toggleFullscreen();
                return 0;
            }
            if (alt && scan == 0x3E) break;                                         // Alt+F4 -> default handling
            Key k = Key::Gas;
            bool mapped = false;
            if (scan != 0) {
                mapped = mapKey(scan, extended, k);
            } else {
                // synthetic key messages (on-screen keyboards, automation) may carry no scan code:
                // fall back to the virtual key for the keys that have a fixed meaning
                switch (wp) {
                    case VK_UP: k = Key::Gas; mapped = true; break;
                    case VK_DOWN: k = Key::Brake; mapped = true; break;
                    case VK_LEFT: k = Key::Left; mapped = true; break;
                    case VK_RIGHT: k = Key::Right; mapped = true; break;
                    case VK_RETURN: k = Key::Restart; mapped = true; break;
                    case VK_ESCAPE: k = Key::Pause; mapped = true; break;
                    case VK_SPACE: k = Key::Handbrake; mapped = true; break;
                    default: mapped = mapKey(MapVirtualKeyW(static_cast<UINT>(wp), MAPVK_VK_TO_VSC), false, k); break;
                }
            }
            if (g_app && mapped) g_app->onKey(k, down);
            return 0;
        }
        case WM_SYSCOMMAND:
            if ((wp & 0xFFF0) == SC_KEYMENU) return 0;      // no menu beep / focus steal on Alt or F10
            break;
        case WM_SETFOCUS:
            if (g_app) g_app->onFocus(true);
            return 0;
        case WM_KILLFOCUS:
            if (g_app) g_app->onFocus(false);               // pauses and releases every held key
            return 0;
        case WM_SIZE:
            if (g_app) {
                if (wp == SIZE_MINIMIZED) g_app->onResize(0, 0);
                else g_app->onResize(static_cast<uint32_t>(LOWORD(lp)), static_cast<uint32_t>(HIWORD(lp)));
            }
            return 0;
        case WM_ENTERSIZEMOVE:
            g_inModalLoop = true;
            SetTimer(hwnd, 1, 8, nullptr);                  // keep drawing while the window is dragged or resized
            return 0;
        case WM_EXITSIZEMOVE:
            g_inModalLoop = false;
            KillTimer(hwnd, 1);
            return 0;
        case WM_TIMER:
            if (g_inModalLoop) runFrame();
            return 0;
        case WM_GETMINMAXINFO: {
            MINMAXINFO* mm = reinterpret_cast<MINMAXINFO*>(lp);
            mm->ptMinTrackSize.x = 640;
            mm->ptMinTrackSize.y = 400;
            return 0;
        }
        case WM_SETCURSOR:
            if (LOWORD(lp) == HTCLIENT && g_hideCursor) {
                SetCursor(nullptr);
                return TRUE;
            }
            break;
        case WM_ERASEBKGND:
            return 1;                                       // nothing is ever drawn with GDI
        case WM_PAINT:
            ValidateRect(hwnd, nullptr);
            return 0;
        default: break;
    }
    return DefWindowProcW(hwnd, msg, wp, lp);
}

void fatal(const Options& opt, const std::string& text) {
    logf("FATAL: %s", text.c_str());
    if (!opt.benchmark && !opt.shots) {
        int n = MultiByteToWideChar(CP_UTF8, 0, text.c_str(), -1, nullptr, 0);
        std::wstring w(static_cast<size_t>(n > 0 ? n : 1), L'\0');
        MultiByteToWideChar(CP_UTF8, 0, text.c_str(), -1, w.data(), n);
        MessageBoxW(g_hwnd, w.c_str(), L"Halcyon Ridge", MB_OK | MB_ICONERROR);
    }
}

// ------------------------------------------------------------------------------------------
// --window-test: a scripted exercise of the real window, for verification runs without a person at the
// keyboard. The test driver steers the player's car; the script resizes, maximises, minimises and
// restores the window, takes the keyboard focus away, switches the camera, opens the diagnostics,
// puts the car back on the track, restarts the race and changes the reflection mode in the pause menu.
// After each step it compares what the game reports with what should have happened and writes one
// line to the log. Exit code 0 = every step passed, 5 = at least one failed.
// The window is shown without activating it, so a test that runs in the background does not take the
// keyboard away from whatever is in front; where the window does not hold the focus, the loss of
// focus is delivered as the WM_KILLFOCUS / WM_SETFOCUS messages the system would send.
// ------------------------------------------------------------------------------------------
struct WindowTest {
    struct Step {
        const char* name;
        std::function<void()> act;
        double wait;                                    // seconds between the action and the check
        std::function<bool(std::string&)> check;        // fills in what was observed
    };
    std::vector<Step> steps;
    size_t index = 0;
    bool acted = false;
    double clock = 0.0, due = 0.0;
    int failed = 0;
    bool done = false;

    void update(double dt) {
        if (done) return;
        clock += dt;
        if (index >= steps.size()) { done = true; return; }
        Step& st = steps[index];
        if (!acted) {
            if (st.act) st.act();
            acted = true;
            due = clock + st.wait;
            return;
        }
        if (clock < due) return;
        std::string seen;
        const bool ok = st.check ? st.check(seen) : true;
        if (!ok) ++failed;
        logf("Window test %2zu/%zu  %-52s %s  %s", index + 1, steps.size(), st.name, ok ? "PASS" : "FAIL", seen.c_str());
        ++index;
        acted = false;
        if (index >= steps.size()) done = true;
    }
};

void postKey(WPARAM vk) {      // a key press without a scan code: handled by the virtual-key path of wndProc
    PostMessageW(g_hwnd, WM_KEYDOWN, vk, 0);
    PostMessageW(g_hwnd, WM_KEYUP, vk, static_cast<LPARAM>(0xC0000000u));
}

void setClientSize(int w, int h) {
    RECT rc{0, 0, w, h};
    AdjustWindowRectEx(&rc, static_cast<DWORD>(GetWindowLongPtrW(g_hwnd, GWL_STYLE)), FALSE, static_cast<DWORD>(GetWindowLongPtrW(g_hwnd, GWL_EXSTYLE)));
    SetWindowPos(g_hwnd, nullptr, 0, 0, rc.right - rc.left, rc.bottom - rc.top, SWP_NOMOVE | SWP_NOZORDER | SWP_NOACTIVATE | SWP_NOOWNERZORDER);
}

void buildWindowTest(WindowTest& wt, App& app, Gpu& gpu) {
    using Status = App::Status;
    auto describe = [&app]() {
        const Status s = app.status();
        RECT rc{};
        GetClientRect(g_hwnd, &rc);
        char buf[256];
        std::snprintf(buf, sizeof(buf), "(client %ldx%ld, swap chain %ux%u, frames %llu, tick %u, %s%s%s%s, reflections %s)", rc.right - rc.left, rc.bottom - rc.top, s.width, s.height,
                      static_cast<unsigned long long>(s.framesDrawn), s.raceTick, s.paused ? "paused" : "running", s.minimized ? ", minimised" : "", s.hoodCamera ? ", hood camera" : ", chase camera",
                      s.diagnostics ? ", diagnostics on" : "", s.rayTracing ? "ray traced" : "raster");
        return std::string(buf);
    };
    // state remembered between the action and the check of a step
    auto mark = std::make_shared<Status>();
    auto remember = [&app, mark]() { *mark = app.status(); };
    auto matchesClient = [&app]() {
        RECT rc{};
        GetClientRect(g_hwnd, &rc);
        const Status s = app.status();
        return s.width == static_cast<uint32_t>(rc.right - rc.left) && s.height == static_cast<uint32_t>(rc.bottom - rc.top);
    };
    auto drawing = [&app, mark]() { return app.status().framesDrawn > mark->framesDrawn + 10; };
    auto racing = [&app, mark]() { return app.status().raceTick > mark->raceTick + 30; };
    auto step = [&wt](const char* name, std::function<void()> act, double wait, std::function<bool(std::string&)> check) { wt.steps.push_back({name, std::move(act), wait, std::move(check)}); };
    auto resize = [&](const char* name, int w, int h) {
        step(name, [=]() { remember(); setClientSize(w, h); }, 1.5, [=, &app](std::string& seen) {
            seen = describe();
            RECT rc{};
            GetClientRect(g_hwnd, &rc);
            return rc.right - rc.left == w && rc.bottom - rc.top == h && matchesClient() && drawing() && racing();
        });
    };
    auto resume = [&](const char* name) {
        step(name, [=, &app]() { if (app.status().paused) postKey(VK_ESCAPE); }, 0.5, [=, &app](std::string&) { remember(); return !app.status().paused; });
        step("  ... and the race goes on", nullptr, 1.0, [=](std::string& seen) { seen = describe(); return racing() && drawing(); });
    };

    step("start: countdown, then the race is running", remember, 4.5, [=, &app](std::string& seen) { seen = describe(); return drawing() && racing() && !app.status().paused && matchesClient(); });
    resize("resize the client area to 1280x720", 1280, 720);
    resize("resize the client area to 800x500", 800, 500);
    {
        MONITORINFO mi{sizeof(MONITORINFO)};
        GetMonitorInfoW(MonitorFromWindow(g_hwnd, MONITOR_DEFAULTTOPRIMARY), &mi);
        RECT rc{0, 0, 1920, 1080};
        AdjustWindowRectEx(&rc, WS_OVERLAPPEDWINDOW, FALSE, 0);
        if (rc.right - rc.left <= mi.rcWork.right - mi.rcWork.left && rc.bottom - rc.top <= mi.rcWork.bottom - mi.rcWork.top) resize("resize the client area to 1920x1080", 1920, 1080);
        else logf("Window test: the work area of this monitor is smaller than a 1920x1080 window; that size is skipped.");
    }
    step("maximise", [=]() { remember(); ShowWindow(g_hwnd, SW_SHOWMAXIMIZED); }, 1.5, [=](std::string& seen) { seen = describe(); return IsZoomed(g_hwnd) && matchesClient() && drawing() && racing(); });
    step("restore from maximised", [=]() { remember(); ShowWindow(g_hwnd, SW_SHOWNOACTIVATE); }, 1.5, [=](std::string& seen) { seen = describe(); return !IsZoomed(g_hwnd) && matchesClient() && drawing() && racing(); });
    step("minimise: nothing is drawn, the race stands still", [=]() { ShowWindow(g_hwnd, SW_SHOWMINNOACTIVE); }, 0.6, [=, &app](std::string&) { remember(); return app.status().minimized; });
    step("  ... still minimised a second later", nullptr, 1.2, [=, &app](std::string& seen) {
        seen = describe();
        const Status s = app.status();
        return s.minimized && s.framesDrawn == mark->framesDrawn && s.raceTick == mark->raceTick;
    });
    step("restore from minimised", [=]() { remember(); ShowWindow(g_hwnd, SW_SHOWNOACTIVATE); }, 1.2, [=, &app](std::string& seen) { seen = describe(); return !app.status().minimized && matchesClient() && drawing(); });
    resume("resume if the minimised window lost the focus");
    step("the window loses the keyboard focus: the game pauses", [=]() {
        remember();
        if (GetFocus() == g_hwnd) SetFocus(nullptr);                      // a real change of focus inside this thread
        else SendMessageW(g_hwnd, WM_KILLFOCUS, 0, 0);                    // not in the foreground: the message the system would send
    }, 0.8, [=, &app](std::string& seen) { seen = describe(); return app.status().paused && drawing(); });
    step("the focus comes back", [=]() { SendMessageW(g_hwnd, WM_SETFOCUS, 0, 0); }, 0.3, [=](std::string&) { return true; });
    resume("resume with Esc after the focus came back");
    step("C: hood camera", [=]() { remember(); postKey('C'); }, 0.8, [=, &app](std::string& seen) { seen = describe(); return app.status().hoodCamera && drawing() && racing(); });
    step("C: chase camera", [=]() { remember(); postKey('C'); }, 0.8, [=, &app](std::string& seen) { seen = describe(); return !app.status().hoodCamera && drawing() && racing(); });
    step("F3: diagnostics on", [=]() { remember(); postKey(VK_F3); }, 0.8, [=, &app](std::string& seen) { seen = describe(); return app.status().diagnostics && drawing(); });
    step("F3: diagnostics off", [=]() { remember(); postKey(VK_F3); }, 0.6, [=, &app](std::string& seen) { seen = describe(); return !app.status().diagnostics && drawing(); });
    step("R: back to the track with the 3 s penalty", [=]() { remember(); postKey('R'); }, 1.0, [=, &app](std::string& seen) {
        const Status s = app.status();
        char buf[96];
        std::snprintf(buf, sizeof(buf), "(penalties %d -> %d, the race goes on)", mark->penalties, s.penalties);
        seen = buf;
        return s.penalties == mark->penalties + 1 && drawing() && racing();
    });
    step("Enter: the race restarts", [=]() { remember(); postKey(VK_RETURN); }, 1.0, [=, &app](std::string& seen) {
        seen = describe();
        const Status s = app.status();
        return s.raceNumber == mark->raceNumber + 1 && s.raceTick < 240 && s.penalties == 0 && drawing();
    });
    step("Esc: pause menu", [=]() { remember(); postKey(VK_ESCAPE); }, 0.6, [=, &app](std::string& seen) { seen = describe(); return app.status().paused && drawing(); });
    step("menu: move to the reflections entry", [=]() { postKey(VK_DOWN); postKey(VK_DOWN); }, 0.5, [=, &app](std::string&) { return app.status().menuIndex == 2; });
    for (int i = 0; i < 3; ++i) {
        step(i == 0 ? "menu: next reflection mode (device recreated)" : (i == 1 ? "menu: next reflection mode (device recreated)  " : "menu: back to the first reflection mode       "), [=]() { remember(); postKey(VK_RIGHT); }, 6.0,
             [=, &app](std::string& seen) {
                 const Status s = app.status();
                 char buf[160];
                 std::snprintf(buf, sizeof(buf), "(requested %s -> %s, active %s, still paused: %s)", rtRequestName(static_cast<RtRequest>(mark->rtRequested)), rtRequestName(static_cast<RtRequest>(s.rtRequested)),
                               s.rayTracing ? "ray tracing" : "raster", s.paused ? "yes" : "no");
                 seen = buf;
                 const bool changed = s.rtRequested != mark->rtRequested;
                 const bool consistent = static_cast<RtRequest>(s.rtRequested) != RtRequest::Off || !s.rayTracing;      // "off" is never ray traced
                 return changed && consistent && s.paused && drawing() && matchesClient() && s.raceTick == mark->raceTick;
             });
    }
    resume("resume from the menu");
    step("end: the Vulkan validation layers stayed silent", remember, 1.5, [=, &gpu](std::string& seen) {
        char buf[128];
        std::snprintf(buf, sizeof(buf), "(%u validation message(s)%s)", gpu.validationMessages, gpu.validationActive ? "" : "; the layers are not enabled in this run");
        seen = buf;
        return gpu.validationMessages == 0 && drawing() && racing();
    });
}

Options parseOptions() {
    Options o;
    for (int i = 1; i < __argc; ++i) {
        const wchar_t* a = __wargv[i];
        auto next = [&]() -> int { return i + 1 < __argc ? _wtoi(__wargv[++i]) : 0; };
        if (!std::wcscmp(a, L"--benchmark")) o.benchmark = true;
        else if (!std::wcscmp(a, L"--race")) o.race = true;
        else if (!std::wcscmp(a, L"--time-trial")) o.timeTrial = true;
        else if (!std::wcscmp(a, L"--autopilot")) o.autopilot = true;
        else if (!std::wcscmp(a, L"--seed")) {
            if (i + 1 < __argc) { o.seed = _wcstoui64(__wargv[++i], nullptr, 10); o.seedGiven = true; }
        } else if (!std::wcscmp(a, L"--rt")) {
            if (i + 1 < __argc) {
                o.rtText = narrow(__wargv[++i]);
                if (!parseRtRequest(o.rtText.c_str(), o.rt)) o.rtBad = true;
            } else {
                o.rtBad = true;
            }
        } else if (!std::wcscmp(a, L"--rt-simulate-missing")) {
            if (i + 1 < __argc) o.rtSimulateMissing = narrow(__wargv[++i]);
        } else if (!std::wcscmp(a, L"--only")) {
            if (i + 1 < __argc) o.only = narrow(__wargv[++i]);
        } else if (!std::wcscmp(a, L"--bench-seconds")) {
            if (i + 1 < __argc) o.benchSeconds = static_cast<float>(_wtof(__wargv[++i]));
        } else if (!std::wcscmp(a, L"--solo-shots")) o.soloShots = true;
        else if (!std::wcscmp(a, L"--window-test")) o.windowTest = true;
        else if (!std::wcscmp(a, L"--windowed")) o.windowed = true;
        else if (!std::wcscmp(a, L"--fullscreen")) o.fullscreen = true;
        else if (!std::wcscmp(a, L"--novsync")) o.noVsync = true;
        else if (!std::wcscmp(a, L"--validation")) o.validation = 1;
        else if (!std::wcscmp(a, L"--novalidation")) o.validation = 0;
        else if (!std::wcscmp(a, L"--width")) o.width = next();
        else if (!std::wcscmp(a, L"--height")) o.height = next();
        else if (!std::wcscmp(a, L"--shadow")) o.shadow = next();
        else if (!std::wcscmp(a, L"--shots")) {
            o.shots = true;
            if (i + 1 < __argc && __wargv[i + 1][0] != L'-') o.shotsDir = narrow(__wargv[++i]);
        }
    }
    return o;
}

}  // namespace

int WINAPI wWinMain(HINSTANCE instance, HINSTANCE, PWSTR, int) {
    // Resources live next to the executable: make its folder the working directory, so every
    // relative path works no matter where the game was started from (and with any characters in the path).
    {
        wchar_t path[MAX_PATH * 4];
        DWORD n = GetModuleFileNameW(nullptr, path, static_cast<DWORD>(std::size(path)));
        if (n > 0 && n < std::size(path)) {
            wchar_t* slash = std::wcsrchr(path, L'\\');
            if (slash) {
                *slash = L'\0';
                SetCurrentDirectoryW(path);
            }
        }
    }
    Options opt = parseOptions();
    if (opt.shots || opt.benchmark) {
        // unattended modes must never block on a dialog: report to stderr and exit instead
        SetErrorMode(SEM_FAILCRITICALERRORS | SEM_NOGPFAULTERRORBOX);
#ifdef _DEBUG
        _CrtSetReportMode(_CRT_ASSERT, _CRTDBG_MODE_FILE | _CRTDBG_MODE_DEBUG);
        _CrtSetReportFile(_CRT_ASSERT, _CRTDBG_FILE_STDERR);
        _CrtSetReportMode(_CRT_ERROR, _CRTDBG_MODE_FILE | _CRTDBG_MODE_DEBUG);
        _CrtSetReportFile(_CRT_ERROR, _CRTDBG_FILE_STDERR);
#endif
    }
    logOpen("halcyon_ridge.log");
#ifdef _DEBUG
    const bool debugBuild = true;
#else
    const bool debugBuild = false;
#endif
    logf("Halcyon Ridge (%s build)%s", debugBuild ? "Debug" : "Release", opt.benchmark ? (opt.race ? " - race benchmark" : " - benchmark mode") : "");
    if (opt.rtBad) logf("WARNING: unknown value '%s' for --rt (expected auto, on or off); using auto.", opt.rtText.c_str());
    QueryPerformanceFrequency(&g_freq);
    QueryPerformanceCounter(&g_last);
    SetProcessDpiAwarenessContext(DPI_AWARENESS_CONTEXT_PER_MONITOR_AWARE_V2);   // client sizes in real pixels

    Gpu gpu;
    Gpu::InitInfo gi;
    gi.validation = opt.validation < 0 ? debugBuild : opt.validation != 0;
    gi.rtRequest = opt.rt;
    gi.rtSimulateMissing = opt.rtSimulateMissing;
    std::string error;
    AppConfig cfg;
    cfg.exeDir = ".";
    cfg.benchmark = opt.benchmark;
    cfg.benchRace = opt.benchmark && opt.race;
    cfg.timeTrial = opt.timeTrial && !cfg.benchRace;
    cfg.autopilot = opt.autopilot || opt.windowTest;       // the scripted window test needs a race that runs by itself
    cfg.seed = opt.seed;
    cfg.seedGiven = opt.seedGiven;
    cfg.rt = opt.rt;
    if (opt.benchSeconds >= 1.0f) cfg.benchSeconds = opt.benchSeconds;
    cfg.vsync = !(opt.noVsync || opt.benchmark);          // the benchmarks run without a frame limiter
    if (opt.shadow == 1024 || opt.shadow == 2048 || opt.shadow == 4096) cfg.shadowRes = opt.shadow;
    App app;
    app.processMemory = []() -> uint64_t {
        PROCESS_MEMORY_COUNTERS pmc{};
        pmc.cb = sizeof(pmc);
        return GetProcessMemoryInfo(GetCurrentProcess(), &pmc, sizeof(pmc)) ? static_cast<uint64_t>(pmc.WorkingSetSize) : 0;
    };

    // ---- off-screen test frames: no window at all
    if (opt.shots) {
        if (!gpu.init(gi, error)) { fatal(opt, error); logClose(); return 2; }
        CreateDirectoryA(opt.shotsDir.c_str(), nullptr);
        uint32_t w = opt.width > 0 ? static_cast<uint32_t>(opt.width) : 1920, h = opt.height > 0 ? static_cast<uint32_t>(opt.height) : 1080;
        int rc = 0;
        app.gpuInfo = gi;
        const char* only = opt.only.empty() ? nullptr : opt.only.c_str();
        // the race captures by default; the solo views of the round-one baseline with --time-trial or --solo-shots
        const bool solo = cfg.timeTrial || opt.soloShots;
        cfg.autopilot = true;                  // captures are driven by the test driver: they never touch the record files
        if (!app.init(gpu, cfg, w, h, error) || !(solo ? app.renderShots(opt.shotsDir, error, only) : app.renderRaceShots(opt.shotsDir, error, only))) { fatal(opt, error); rc = 3; }
        logf("Validation messages: %u", gpu.validationMessages);
        app.shutdown();
        gpu.shutdown();
        logClose();
        return rc;
    }

    // ---- window
    WNDCLASSEXW wc{sizeof(WNDCLASSEXW)};
    wc.style = CS_HREDRAW | CS_VREDRAW;
    wc.lpfnWndProc = wndProc;
    wc.hInstance = instance;
    wc.hCursor = LoadCursorW(nullptr, IDC_ARROW);
    wc.lpszClassName = L"HalcyonRidgeWindow";
    RegisterClassExW(&wc);

    MONITORINFO mi{sizeof(MONITORINFO)};
    GetMonitorInfoW(MonitorFromPoint(POINT{0, 0}, MONITOR_DEFAULTTOPRIMARY), &mi);
    const int monW = mi.rcMonitor.right - mi.rcMonitor.left, monH = mi.rcMonitor.bottom - mi.rcMonitor.top;
    int wantW = opt.width > 0 ? opt.width : 1920, wantH = opt.height > 0 ? opt.height : 1080;
    // A 1920x1080 client area needs a monitor that is larger than that; otherwise use a border-less window
    // covering the monitor (which on a Full HD screen is exactly 1920x1080).
    RECT frame{0, 0, wantW, wantH};
    AdjustWindowRectEx(&frame, WS_OVERLAPPEDWINDOW, FALSE, 0);
    const bool fits = (frame.right - frame.left) <= (mi.rcWork.right - mi.rcWork.left) && (frame.bottom - frame.top) <= (mi.rcWork.bottom - mi.rcWork.top);
    if (opt.windowTest) { opt.windowed = true; opt.fullscreen = false; }
    bool borderless = opt.fullscreen || (!opt.windowed && !fits);
    if (opt.windowed && !fits) {   // shrink to the work area, keeping 16:9
        float k = std::min(static_cast<float>(mi.rcWork.right - mi.rcWork.left) * 0.9f / static_cast<float>(wantW), static_cast<float>(mi.rcWork.bottom - mi.rcWork.top) * 0.9f / static_cast<float>(wantH));
        wantW = static_cast<int>(static_cast<float>(wantW) * k);
        wantH = static_cast<int>(static_cast<float>(wantH) * k);
        frame = RECT{0, 0, wantW, wantH};
        AdjustWindowRectEx(&frame, WS_OVERLAPPEDWINDOW, FALSE, 0);
    }
    const wchar_t* title = cfg.timeTrial ? L"Halcyon Ridge - time trial" : L"Halcyon Ridge - four-car race";
    if (borderless) {
        bool exact = monW >= wantW && monH >= wantH && (opt.benchmark || opt.width > 0);
        int w = exact ? wantW : monW, h = exact ? wantH : monH;
        if (opt.fullscreen && opt.width == 0) { w = monW; h = monH; }
        g_hwnd = CreateWindowExW(0, wc.lpszClassName, title, WS_POPUP, mi.rcMonitor.left, mi.rcMonitor.top, w, h, nullptr, nullptr, instance, nullptr);
        g_fullscreen = (w == monW && h == monH);
        // remember a sensible windowed placement for F11
        g_windowedPlacement.showCmd = SW_SHOWNORMAL;
        g_windowedPlacement.rcNormalPosition = RECT{mi.rcWork.left + 60, mi.rcWork.top + 60, mi.rcWork.left + 60 + monW * 3 / 4, mi.rcWork.top + 60 + monH * 3 / 4};
    } else {
        int w = frame.right - frame.left, h = frame.bottom - frame.top;
        int x = mi.rcWork.left + ((mi.rcWork.right - mi.rcWork.left) - w) / 2, y = mi.rcWork.top + ((mi.rcWork.bottom - mi.rcWork.top) - h) / 2;
        g_hwnd = CreateWindowExW(0, wc.lpszClassName, title, WS_OVERLAPPEDWINDOW, x, y, w, h, nullptr, nullptr, instance, nullptr);
    }
    if (!g_hwnd) {
        fatal(opt, "Could not create the game window.");
        logClose();
        return 1;
    }

    // ---- Vulkan
    gi.instanceExtensions = {VK_KHR_SURFACE_EXTENSION_NAME, VK_KHR_WIN32_SURFACE_EXTENSION_NAME};
    gi.createSurface = [&](VkInstance inst) -> VkSurfaceKHR {
        VkWin32SurfaceCreateInfoKHR si{VK_STRUCTURE_TYPE_WIN32_SURFACE_CREATE_INFO_KHR};
        si.hinstance = instance;
        si.hwnd = g_hwnd;
        VkSurfaceKHR surface = VK_NULL_HANDLE;
        if (vkCreateWin32SurfaceKHR(inst, &si, nullptr, &surface) != VK_SUCCESS) return VK_NULL_HANDLE;
        return surface;
    };
    if (!gpu.init(gi, error)) {
        fatal(opt, error);
        DestroyWindow(g_hwnd);
        logClose();
        return 2;
    }
    RECT rc;
    GetClientRect(g_hwnd, &rc);
    app.gpuInfo = gi;
    if (!app.init(gpu, cfg, static_cast<uint32_t>(rc.right - rc.left), static_cast<uint32_t>(rc.bottom - rc.top), error)) {
        fatal(opt, error.empty() ? "Renderer initialisation failed." : error);
        app.shutdown();
        gpu.shutdown();
        DestroyWindow(g_hwnd);
        logClose();
        return 3;
    }
    g_app = &app;
    g_ready = true;
    WindowTest windowTest;
    if (opt.windowTest) {
        // an unattended test: do not take the keyboard away from the window in front
        ShowWindow(g_hwnd, SW_SHOWNOACTIVATE);
        buildWindowTest(windowTest, app, gpu);
        SetTimer(g_hwnd, 2, 100, nullptr);          // wakes the message loop while the window is minimised
        logf("Window test: %zu steps, window shown without activation (%s).", windowTest.steps.size(), GetForegroundWindow() == g_hwnd ? "it is in the foreground anyway" : "it is not the foreground window");
    } else {
        ShowWindow(g_hwnd, SW_SHOW);
        SetForegroundWindow(g_hwnd);
        SetFocus(g_hwnd);
    }
    GetClientRect(g_hwnd, &rc);
    app.onResize(static_cast<uint32_t>(rc.right - rc.left), static_cast<uint32_t>(rc.bottom - rc.top));
    QueryPerformanceCounter(&g_last);

    // ---- main loop
    while (g_running) {
        MSG msg;
        while (PeekMessageW(&msg, nullptr, 0, 0, PM_REMOVE)) {
            if (msg.message == WM_QUIT) g_running = false;
            TranslateMessage(&msg);
            DispatchMessageW(&msg);
        }
        if (!g_running) break;
        if (opt.windowTest) {
            LARGE_INTEGER now;
            QueryPerformanceCounter(&now);
            static LARGE_INTEGER testLast = now;
            windowTest.update(static_cast<double>(now.QuadPart - testLast.QuadPart) / static_cast<double>(g_freq.QuadPart));
            testLast = now;
            if (windowTest.done) g_running = false;
        }
        if (app.minimized()) {
            WaitMessage();                  // nothing to draw: sleep until something happens
            QueryPerformanceCounter(&g_last);
            continue;
        }
        runFrame();
    }
    int code = app.exitCode();
    if (opt.windowTest) {
        KillTimer(g_hwnd, 2);
        const size_t ran = windowTest.index;
        logf("Window test finished: %zu of %zu steps run, %d failed.", ran, windowTest.steps.size(), windowTest.failed);
        if (code == 0 && (windowTest.failed > 0 || ran < windowTest.steps.size())) code = 5;
    }
    logf("Shutting down (exit code %d, validation messages %u).", code, gpu.validationMessages);
    g_ready = false;
    g_app = nullptr;
    app.shutdown();
    gpu.shutdown();
    DestroyWindow(g_hwnd);
    logClose();
    return code;
}
