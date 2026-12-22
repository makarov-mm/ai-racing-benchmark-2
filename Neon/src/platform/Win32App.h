#pragma once
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <Windows.h>
#include <cstdint>
#include <array>
#include <string>

namespace sc {

// Hardware PS/2 Set-1 Scan Codes (100% keyboard-layout independent!)
namespace ScanCode {
    inline constexpr uint16_t ESC   = 0x01;
    inline constexpr uint16_t W     = 0x11;
    inline constexpr uint16_t R     = 0x13;
    inline constexpr uint16_t ENTER = 0x1C;
    inline constexpr uint16_t A     = 0x1E;
    inline constexpr uint16_t S     = 0x1F;
    inline constexpr uint16_t D     = 0x20;
    inline constexpr uint16_t C     = 0x2E;
    inline constexpr uint16_t SPACE = 0x39;
    inline constexpr uint16_t F3    = 0x3D;
    inline constexpr uint16_t F5    = 0x3F;
    inline constexpr uint16_t F6    = 0x40;
    inline constexpr uint16_t UP    = 0x148;
    inline constexpr uint16_t DOWN  = 0x150;
}

class Win32App {
public:
    bool create(HINSTANCE hInstance, const std::wstring& title, int clientWidth, int clientHeight);
    void destroy();

    // Pumps all pending Win32 messages; returns false if WM_QUIT received
    bool pumpMessages();

    bool isKeyDown(uint16_t scanCode) const;
    bool consumeKeyPressed(uint16_t scanCode);
    void clearAllKeys();

    bool consumeFocusLost();
    bool consumeResize(uint32_t& outW, uint32_t& outH);
    bool isMinimized() const { return minimized_; }
    bool isFocused() const { return focused_; }

    HWND hwnd() const { return hwnd_; }
    HINSTANCE hInstance() const { return hInstance_; }
    uint32_t clientWidth() const { return width_; }
    uint32_t clientHeight() const { return height_; }
    void requestQuit() { PostQuitMessage(0); }

private:
    static LRESULT CALLBACK wndProc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp);
    LRESULT handleMessage(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp);

    HWND hwnd_ = nullptr;
    HINSTANCE hInstance_ = nullptr;
    uint32_t width_ = 1920;
    uint32_t height_ = 1080;
    bool minimized_ = false;
    bool focused_ = true;
    bool focusLostEvent_ = false;
    bool resizeEvent_ = false;

    std::array<bool, 512> keyDown_{};
    std::array<bool, 512> keyPressed_{};
};

} // namespace sc
