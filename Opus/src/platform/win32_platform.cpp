#include <windows.h>
#include <dwmapi.h>
#include <shellapi.h>
#include <shlobj.h>

#include <vulkan/vulkan.h>
#include <vulkan/vulkan_win32.h>

#include <algorithm>
#include <array>
#include <optional>
#include <stdexcept>
#include <utility>

#include "platform/platform.hpp"

namespace kromka::platform {
namespace {

std::wstring widen(std::string_view text) {
    if (text.empty()) return {};
    const int size = MultiByteToWideChar(CP_UTF8, 0, text.data(), int(text.size()), nullptr, 0);
    std::wstring out(std::size_t(size), L'\0');
    MultiByteToWideChar(CP_UTF8, 0, text.data(), int(text.size()), out.data(), size);
    return out;
}

std::string narrow(std::wstring_view text) {
    if (text.empty()) return {};
    const int size = WideCharToMultiByte(CP_UTF8, 0, text.data(), int(text.size()), nullptr, 0, nullptr, nullptr);
    std::string out(std::size_t(size), '\0');
    WideCharToMultiByte(CP_UTF8, 0, text.data(), int(text.size()), out.data(), size, nullptr, nullptr);
    return out;
}

// Set 1 scan code; 0x100 marks the extended key prefix.
constexpr std::array<int, std::size_t(Key::Count)> kScanCodes{
    0x11, 0x1E, 0x1F, 0x20, 0x148, 0x14B, 0x150, 0x14D, 0x39, 0x13, 0x2E, 0x1C, 0x01, 0x3D, 0x57,
};

std::optional<Key> keyFromMessage(LPARAM lparam) {
    const int code = int((lparam >> 16) & 0xFF) | ((lparam & (1 << 24)) != 0 ? 0x100 : 0);
    if (code == 0x11C) return Key::Enter;  // numeric keypad Enter
    for (std::size_t i = 0; i < kScanCodes.size(); ++i)
        if (kScanCodes[i] == code) return Key(i);
    return std::nullopt;
}

constexpr wchar_t kClassName[] = L"KromkaWindow";

}  // namespace

struct Window::Impl {
    HWND handle{};
    int width{}, height{};
    bool closed{}, minimized{}, focused{true}, focusLost{}, timeGap{}, fullscreen{};
    bool scripted{}, sending{};
    WINDOWPLACEMENT placement{sizeof(WINDOWPLACEMENT)};
    std::array<bool, std::size_t(Key::Count)> down{}, pressed{};

    void clearKeys() {
        down.fill(false);
        pressed.fill(false);
    }
    bool fromOutside() const { return scripted && !sending; }
    void send(UINT message, WPARAM wparam, LPARAM lparam) {
        sending = true;
        SendMessageW(handle, message, wparam, lparam);
        sending = false;
    }

    LRESULT handleMessage(UINT message, WPARAM wparam, LPARAM lparam) {
        switch (message) {
            case WM_CLOSE:
                closed = true;
                return 0;
            case WM_SIZE:
                minimized = wparam == SIZE_MINIMIZED;
                if (!minimized) {
                    width = LOWORD(lparam);
                    height = HIWORD(lparam);
                }
                return 0;
            case WM_GETMINMAXINFO:
                reinterpret_cast<MINMAXINFO*>(lparam)->ptMinTrackSize = {640, 400};
                return 0;
            case WM_ENTERSIZEMOVE:
            case WM_EXITSIZEMOVE:
                timeGap = true;
                return 0;
            case WM_SETFOCUS:
                focused = true;
                return 0;
            case WM_KILLFOCUS:
                focused = false;
                if (fromOutside()) return 0;
                focusLost = true;
                clearKeys();
                return 0;
            case WM_SYSKEYDOWN:
                if (wparam == VK_RETURN && (lparam & (1 << 30)) == 0) {
                    pressed[std::size_t(Key::F11)] = true;
                    return 0;
                }
                break;
            case WM_KEYDOWN:
            case WM_KEYUP:
                if (fromOutside()) return 0;
                if (const auto key = keyFromMessage(lparam)) {
                    const bool isDown = message == WM_KEYDOWN;
                    if (isDown && (lparam & (1 << 30)) == 0) pressed[std::size_t(*key)] = true;
                    down[std::size_t(*key)] = isDown;
                    return 0;
                }
                break;
            case WM_SYSCOMMAND:
                if ((wparam & 0xFFF0) == SC_KEYMENU) return 0;  // Alt does not stop the game with the system menu
                break;
            case WM_ERASEBKGND:
                return 1;
            case WM_SETCURSOR:
                if (LOWORD(lparam) == HTCLIENT && fullscreen) {
                    SetCursor(nullptr);
                    return TRUE;
                }
                break;
            default:
                break;
        }
        return DefWindowProcW(handle, message, wparam, lparam);
    }

    static LRESULT CALLBACK procedure(HWND window, UINT message, WPARAM wparam, LPARAM lparam) {
        if (message == WM_NCCREATE) {
            auto* self = static_cast<Impl*>(reinterpret_cast<CREATESTRUCTW*>(lparam)->lpCreateParams);
            self->handle = window;
            SetWindowLongPtrW(window, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(self));
        }
        auto* self = reinterpret_cast<Impl*>(GetWindowLongPtrW(window, GWLP_USERDATA));
        return self ? self->handleMessage(message, wparam, lparam) : DefWindowProcW(window, message, wparam, lparam);
    }
};

Window::Window(std::string_view title, int width, int height) : impl_(std::make_unique<Impl>()) {
    const HINSTANCE instance = GetModuleHandleW(nullptr);
    WNDCLASSEXW wc{};
    wc.cbSize = sizeof(wc);
    wc.lpfnWndProc = &Impl::procedure;
    wc.hInstance = instance;
    wc.hCursor = LoadCursorW(nullptr, IDC_ARROW);
    wc.hIcon = LoadIconW(nullptr, IDI_APPLICATION);
    wc.lpszClassName = kClassName;
    RegisterClassExW(&wc);

    const POINT origin{0, 0};
    MONITORINFO monitor{};
    monitor.cbSize = sizeof(monitor);
    GetMonitorInfoW(MonitorFromPoint(origin, MONITOR_DEFAULTTOPRIMARY), &monitor);
    const UINT dpi = GetDpiForSystem();
    if (width <= 0 || height <= 0) {
        // The largest common resolution that fits on the desktop together with the frame.
        const LONG freeWidth = monitor.rcWork.right - monitor.rcWork.left, freeHeight = monitor.rcWork.bottom - monitor.rcWork.top - 48;
        for (const auto& [w, h] : {std::pair{2560, 1440}, std::pair{1920, 1080}, std::pair{1600, 900}, std::pair{1280, 720}}) {
            width = w;
            height = h;
            if (w <= freeWidth && h <= freeHeight) break;
        }
    }
    RECT rect{0, 0, width, height};
    AdjustWindowRectExForDpi(&rect, WS_OVERLAPPEDWINDOW, FALSE, 0, dpi);
    const RECT& work = monitor.rcWork;
    const int outerW = rect.right - rect.left, outerH = rect.bottom - rect.top;
    const int x = work.left + std::max(0L, (work.right - work.left - outerW) / 2), y = work.top + std::max(0L, (work.bottom - work.top - outerH) / 2);
    CreateWindowExW(0, kClassName, widen(title).c_str(), WS_OVERLAPPEDWINDOW, x, y, outerW, outerH, nullptr, nullptr, instance, impl_.get());
    if (!impl_->handle) throw std::runtime_error("Could not create the window");
    const BOOL dark = TRUE;
    DwmSetWindowAttribute(impl_->handle, DWMWA_USE_IMMERSIVE_DARK_MODE, &dark, sizeof(dark));
    ShowWindow(impl_->handle, SW_SHOW);
    SetForegroundWindow(impl_->handle);
    RECT client{};
    GetClientRect(impl_->handle, &client);
    impl_->width = client.right;
    impl_->height = client.bottom;
}

Window::~Window() {
    if (!impl_->handle) return;
    SetWindowLongPtrW(impl_->handle, GWLP_USERDATA, 0);
    DestroyWindow(impl_->handle);
}

bool Window::poll() {
    MSG message;
    while (PeekMessageW(&message, nullptr, 0, 0, PM_REMOVE)) {
        TranslateMessage(&message);
        DispatchMessageW(&message);
    }
    return !impl_->closed;
}

void Window::waitForMessage() const { MsgWaitForMultipleObjects(0, nullptr, FALSE, 50, QS_ALLINPUT); }
void Window::requestClose() { impl_->closed = true; }
bool Window::down(Key key) const { return impl_->down[std::size_t(key)]; }
bool Window::takePressed(Key key) { return std::exchange(impl_->pressed[std::size_t(key)], false); }

void Window::clearKeys() { impl_->clearKeys(); }
bool Window::takeFocusLost() { return std::exchange(impl_->focusLost, false); }
bool Window::takeTimeGap() { return std::exchange(impl_->timeGap, false); }
int Window::width() const { return impl_->width; }
int Window::height() const { return impl_->height; }
bool Window::minimized() const { return impl_->minimized || impl_->width == 0 || impl_->height == 0; }
bool Window::focused() const { return impl_->focused; }
bool Window::fullscreen() const { return impl_->fullscreen; }
void Window::setTitle(std::string_view title) { SetWindowTextW(impl_->handle, widen(title).c_str()); }

void Window::toggleFullscreen() {
    const HWND window = impl_->handle;
    impl_->fullscreen = !impl_->fullscreen;
    if (impl_->fullscreen) {
        GetWindowPlacement(window, &impl_->placement);
        MONITORINFO monitor{};
        monitor.cbSize = sizeof(monitor);
        GetMonitorInfoW(MonitorFromWindow(window, MONITOR_DEFAULTTONEAREST), &monitor);
        const RECT& r = monitor.rcMonitor;
        SetWindowLongPtrW(window, GWL_STYLE, WS_POPUP | WS_VISIBLE);
        SetWindowPos(window, HWND_TOP, r.left, r.top, r.right - r.left, r.bottom - r.top, SWP_FRAMECHANGED);
    } else {
        SetWindowLongPtrW(window, GWL_STYLE, WS_OVERLAPPEDWINDOW | WS_VISIBLE);
        SetWindowPlacement(window, &impl_->placement);
        SetWindowPos(window, nullptr, 0, 0, 0, 0, SWP_NOMOVE | SWP_NOSIZE | SWP_NOZORDER | SWP_FRAMECHANGED);
    }
    impl_->timeGap = true;
}

VkResult Window::createSurface(VkInstance instance, VkSurfaceKHR* surface) const {
    VkWin32SurfaceCreateInfoKHR info{VK_STRUCTURE_TYPE_WIN32_SURFACE_CREATE_INFO_KHR};
    info.hinstance = GetModuleHandleW(nullptr);
    info.hwnd = impl_->handle;
    return vkCreateWin32SurfaceKHR(instance, &info, nullptr, surface);
}

std::span<const char* const> Window::surfaceExtensions() {
    static constexpr std::array names{VK_KHR_SURFACE_EXTENSION_NAME, VK_KHR_WIN32_SURFACE_EXTENSION_NAME};
    return names;
}

void Window::useScript(bool enabled) { impl_->scripted = enabled; }

void Window::sendKey(Key key, bool pressed) {
    const int code = kScanCodes[std::size_t(key)];
    LPARAM lparam = 1 | (LPARAM(code & 0xFF) << 16) | ((code & 0x100) != 0 ? LPARAM(1) << 24 : 0);
    if (!pressed) lparam |= (LPARAM(1) << 30) | (LPARAM(1) << 31);
    impl_->send(pressed ? WM_KEYDOWN : WM_KEYUP, MapVirtualKeyW(UINT(code & 0xFF), MAPVK_VSC_TO_VK), lparam);
}

void Window::sendFocusLost() { impl_->send(WM_KILLFOCUS, 0, 0); }

void Window::resizeClient(int width, int height) {
    RECT rect{0, 0, width, height};
    AdjustWindowRectExForDpi(&rect, WS_OVERLAPPEDWINDOW, FALSE, 0, GetDpiForWindow(impl_->handle));
    SetWindowPos(impl_->handle, nullptr, 0, 0, rect.right - rect.left, rect.bottom - rect.top, SWP_NOMOVE | SWP_NOZORDER | SWP_NOACTIVATE);
}

void Window::minimize() { ShowWindow(impl_->handle, SW_MINIMIZE); }

void Window::restore() {
    ShowWindow(impl_->handle, SW_RESTORE);
    SetForegroundWindow(impl_->handle);
}

double now() {
    static const std::int64_t frequency = [] {
        LARGE_INTEGER f;
        QueryPerformanceFrequency(&f);
        return f.QuadPart;
    }();
    LARGE_INTEGER t;
    QueryPerformanceCounter(&t);
    return double(t.QuadPart / frequency) + double(t.QuadPart % frequency) / double(frequency);
}

std::filesystem::path executableDirectory() {
    std::wstring path(32768, L'\0');
    path.resize(GetModuleFileNameW(nullptr, path.data(), DWORD(path.size())));
    return std::filesystem::path(path).parent_path();
}

std::filesystem::path userDataDirectory() {
    PWSTR raw = nullptr;
    std::filesystem::path base = executableDirectory();
    if (SUCCEEDED(SHGetKnownFolderPath(FOLDERID_LocalAppData, 0, nullptr, &raw))) base = raw;
    CoTaskMemFree(raw);
    base /= L"Kromka";
    std::error_code ignored;
    std::filesystem::create_directories(base, ignored);
    return base;
}

void showError(std::string_view text) { MessageBoxW(nullptr, widen(text).c_str(), L"Kromka", MB_OK | MB_ICONERROR); }
void debugOutput(std::string_view text) { OutputDebugStringW(widen(text).c_str()); }

void writeConsole(std::string_view text) {
    static const HANDLE out = [] {
        if (GetStdHandle(STD_OUTPUT_HANDLE) == nullptr && AttachConsole(ATTACH_PARENT_PROCESS))
            return CreateFileW(L"CONOUT$", GENERIC_WRITE, FILE_SHARE_WRITE, nullptr, OPEN_EXISTING, 0, nullptr);
        return GetStdHandle(STD_OUTPUT_HANDLE);
    }();
    if (out == nullptr || out == INVALID_HANDLE_VALUE) return;
    DWORD mode = 0, written = 0;
    if (GetConsoleMode(out, &mode)) {
        const std::wstring wide = widen(text);
        WriteConsoleW(out, wide.c_str(), DWORD(wide.size()), &written, nullptr);
    } else {
        WriteFile(out, text.data(), DWORD(text.size()), &written, nullptr);
    }
}

bool loaderAvailable() { return LoadLibraryW(L"vulkan-1.dll") != nullptr; }

std::vector<std::string> commandLineArguments() {
    int count = 0;
    std::vector<std::string> arguments;
    if (PWSTR* raw = CommandLineToArgvW(GetCommandLineW(), &count)) {
        for (int i = 1; i < count; ++i) arguments.push_back(narrow(raw[i]));
        LocalFree(raw);
    }
    return arguments;
}

}  // namespace kromka::platform
