#include "platform/Win32App.h"
#include <algorithm>

namespace sc {

bool Win32App::create(HINSTANCE hInstance, const std::wstring& title, int clientWidth, int clientHeight) {
    hInstance_ = hInstance;
    SetProcessDpiAwarenessContext(DPI_AWARENESS_CONTEXT_PER_MONITOR_AWARE_V2);

    WNDCLASSEXW wc{};
    wc.cbSize = sizeof(WNDCLASSEXW);
    wc.style = CS_HREDRAW | CS_VREDRAW | CS_OWNDC;
    wc.lpfnWndProc = wndProc;
    wc.hInstance = hInstance;
    wc.hCursor = LoadCursorW(nullptr, IDC_ARROW);
    wc.lpszClassName = L"SolarisCorsaWindowClass";
    RegisterClassExW(&wc);

    // Clamp window cleanly if desktop is smaller than requested size while honoring exact size for 1920x1080 benchmark
    DWORD style = WS_OVERLAPPEDWINDOW;
    RECT rc{0, 0, clientWidth, clientHeight};
    AdjustWindowRectEx(&rc, style, FALSE, 0);
    int winW = rc.right - rc.left;
    int winH = rc.bottom - rc.top;

    int scrW = GetSystemMetrics(SM_CXSCREEN);
    int scrH = GetSystemMetrics(SM_CYSCREEN);
    int posX = std::max(0, (scrW - winW) / 2);
    int posY = std::max(0, (scrH - winH) / 2);

    hwnd_ = CreateWindowExW(
        0, wc.lpszClassName, title.c_str(), style,
        posX, posY, winW, winH,
        nullptr, nullptr, hInstance, this);
    if (!hwnd_) return false;

    RECT actual{};
    GetClientRect(hwnd_, &actual);
    width_ = static_cast<uint32_t>(std::max<LONG>(1, actual.right - actual.left));
    height_ = static_cast<uint32_t>(std::max<LONG>(1, actual.bottom - actual.top));

    ShowWindow(hwnd_, SW_SHOW);
    UpdateWindow(hwnd_);
    SetForegroundWindow(hwnd_);
    SetFocus(hwnd_);
    return true;
}

void Win32App::destroy() {
    if (hwnd_) {
        DestroyWindow(hwnd_);
        hwnd_ = nullptr;
    }
}

bool Win32App::pumpMessages() {
    MSG msg{};
    while (PeekMessageW(&msg, nullptr, 0, 0, PM_REMOVE)) {
        if (msg.message == WM_QUIT) return false;
        TranslateMessage(&msg);
        DispatchMessageW(&msg);
    }
    return true;
}

bool Win32App::isKeyDown(uint16_t scanCode) const {
    return (scanCode < keyDown_.size()) ? keyDown_[scanCode] : false;
}

bool Win32App::consumeKeyPressed(uint16_t scanCode) {
    if (scanCode >= keyPressed_.size()) return false;
    bool v = keyPressed_[scanCode];
    keyPressed_[scanCode] = false;
    return v;
}

void Win32App::clearAllKeys() {
    keyDown_.fill(false);
    keyPressed_.fill(false);
}

bool Win32App::consumeFocusLost() {
    bool v = focusLostEvent_;
    focusLostEvent_ = false;
    return v;
}

bool Win32App::consumeResize(uint32_t& outW, uint32_t& outH) {
    if (!resizeEvent_) return false;
    resizeEvent_ = false;
    outW = width_;
    outH = height_;
    return true;
}

LRESULT CALLBACK Win32App::wndProc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp) {
    Win32App* app = nullptr;
    if (msg == WM_NCCREATE) {
        auto* cs = reinterpret_cast<CREATESTRUCTW*>(lp);
        app = static_cast<Win32App*>(cs->lpCreateParams);
        SetWindowLongPtrW(hwnd, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(app));
    } else {
        app = reinterpret_cast<Win32App*>(GetWindowLongPtrW(hwnd, GWLP_USERDATA));
    }
    if (app) return app->handleMessage(hwnd, msg, wp, lp);
    return DefWindowProcW(hwnd, msg, wp, lp);
}

LRESULT Win32App::handleMessage(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp) {
    switch (msg) {
        case WM_CLOSE:
            PostQuitMessage(0);
            return 0;

        case WM_SIZE: {
            uint32_t w = LOWORD(lp);
            uint32_t h = HIWORD(lp);
            if (wp == SIZE_MINIMIZED || w == 0 || h == 0) {
                minimized_ = true;
                clearAllKeys();
                focusLostEvent_ = true;
            } else {
                minimized_ = false;
                if (w != width_ || h != height_) {
                    width_ = w;
                    height_ = h;
                    resizeEvent_ = true;
                }
            }
            return 0;
        }

        case WM_KILLFOCUS:
            focused_ = false;
            clearAllKeys();
            focusLostEvent_ = true;
            return 0;

        case WM_SETFOCUS:
            focused_ = true;
            return 0;

        case WM_ACTIVATE:
            if (LOWORD(wp) == WA_INACTIVE) {
                focused_ = false;
                clearAllKeys();
                focusLostEvent_ = true;
            } else {
                focused_ = true;
            }
            return 0;

        case WM_KEYDOWN:
        case WM_SYSKEYDOWN: {
            uint16_t sc = static_cast<uint16_t>((lp >> 16) & 0xFFu);
            if ((lp >> 24) & 1u) sc |= 0x100u;
            bool wasDown = (lp & (1LL << 30)) != 0;
            if (sc < keyDown_.size()) {
                keyDown_[sc] = true;
                if (!wasDown) keyPressed_[sc] = true;
            }
            if (msg == WM_SYSKEYDOWN && wp == VK_F4) {
                return DefWindowProcW(hwnd, msg, wp, lp);
            }
            return 0;
        }

        case WM_KEYUP:
        case WM_SYSKEYUP: {
            uint16_t sc = static_cast<uint16_t>((lp >> 16) & 0xFFu);
            if ((lp >> 24) & 1u) sc |= 0x100u;
            if (sc < keyDown_.size()) {
                keyDown_[sc] = false;
            }
            return 0;
        }

        default:
            return DefWindowProcW(hwnd, msg, wp, lp);
    }
}

} // namespace sc
