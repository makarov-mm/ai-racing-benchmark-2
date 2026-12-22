// Boundary to the operating system: window, input, paths, time, error dialogs.
#pragma once

#include <vulkan/vulkan_core.h>

#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace kromka::platform {

// Physical keys: bound to scan codes and independent of the keyboard layout.
enum class Key : std::uint8_t { W, A, S, D, Up, Left, Down, Right, Space, R, C, Enter, Escape, F3, F11, Count };

class Window {
public:
    Window(std::string_view title, int width, int height);  // zero size means fit to the desktop
    ~Window();
    Window(const Window&) = delete;
    Window& operator=(const Window&) = delete;

    bool poll();  // pumps the message queue; false means the window was closed
    void waitForMessage() const;
    void requestClose();

    bool down(Key key) const;
    bool takePressed(Key key);  // reports a press once
    void clearKeys();
    bool takeFocusLost();
    bool takeTimeGap();  // the window was dragged or resized: elapsed time does not count as game time

    int width() const;
    int height() const;
    bool minimized() const;
    bool focused() const;
    void toggleFullscreen();
    bool fullscreen() const;
    void setTitle(std::string_view title);

    VkResult createSurface(VkInstance instance, VkSurfaceKHR* surface) const;
    static std::span<const char* const> surfaceExtensions();

    // Window control for the self-test: the same Windows messages a user would cause. In scripted mode
    // real keys and switching to another window do not interfere.
    void useScript(bool enabled);
    void sendKey(Key key, bool pressed);
    void sendFocusLost();
    void resizeClient(int width, int height);
    void minimize();
    void restore();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

// How much other programs use a graphics card, measured by Windows in the background. Frame times can be compared only while this share is small.
class OtherGpuLoad {
public:
    explicit OtherGpuLoad(std::uint64_t adapter);  // LUID of the graphics card
    ~OtherGpuLoad();
    void restart();  // forgets the samples so far
    struct Share {
        double mean{}, highest{};  // per cent
    };
    std::optional<Share> share() const;  // empty when Windows does not deliver the counter

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

double now();  // monotonic seconds
std::filesystem::path executableDirectory();
std::filesystem::path userDataDirectory();  // created on first use
void showError(std::string_view text);
void writeConsole(std::string_view text);
void debugOutput(std::string_view text);
bool loaderAvailable();  // whether the system has a Vulkan loader
std::vector<std::string> commandLineArguments();  // without the program name

}  // namespace kromka::platform
