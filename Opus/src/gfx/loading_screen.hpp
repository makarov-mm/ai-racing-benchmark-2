// Splash screen while the world is built. Pipelines, shaders and the glyph atlas do not exist yet,
// so the title and the running road markings are drawn by clearing rectangles inside a pass.
#pragma once

#include <array>
#include <string_view>
#include <vector>

#include "core/math.hpp"
#include "gfx/swapchain.hpp"

namespace kromka::gfx {

class LoadingScreen {
public:
    LoadingScreen(Device& device, Swapchain& swapchain);
    ~LoadingScreen();
    LoadingScreen(const LoadingScreen&) = delete;
    LoadingScreen& operator=(const LoadingScreen&) = delete;

    void draw(std::uint32_t width, std::uint32_t height, double time, std::string_view caption);

private:
    // Rectangles of one coverage level are filled by one call.
    static constexpr std::size_t kShades = 4;
    using Letters = std::array<std::vector<VkClearRect>, kShades>;

    Letters rasterize(std::string_view text, Vec2 center, float scale, float tracking) const;  // tracking in font units
    void layout(std::string_view caption);
    void record(VkCommandBuffer cmd, std::uint32_t index, double time) const;

    Device& device_;
    Swapchain& swapchain_;
    VkCommandPool pool_{};
    VkCommandBuffer cmd_{};
    VkFence fence_{};
    VkSemaphore acquired_{};
    bool stale_{true};
    std::string caption_;
    Letters titleLetters_, captionLetters_;
    float unit_{1};  // scale relative to a height of 1080
};

}  // namespace kromka::gfx
