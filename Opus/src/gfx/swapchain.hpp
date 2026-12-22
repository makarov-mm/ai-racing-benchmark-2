// Swapchain: creation, recreation on window changes, present mode selection.
#pragma once

#include <string_view>
#include <vector>

#include "gfx/device.hpp"

namespace kromka::gfx {

class Swapchain {
public:
    explicit Swapchain(Device& device) : device_(device) {}
    ~Swapchain() { destroy(); }
    Swapchain(const Swapchain&) = delete;
    Swapchain& operator=(const Swapchain&) = delete;

    // Returns false when the window currently has zero size.
    bool create(std::uint32_t width, std::uint32_t height, bool vsync);
    VkResult acquire(VkSemaphore signal, std::uint32_t& index) const;
    // Submits commands that wait for the acquired image and queues it for presentation.
    VkResult submit(VkCommandBuffer cmd, VkSemaphore acquired, VkFence done, std::uint32_t index) const;

    VkFormat format() const { return format_; }
    VkExtent2D extent() const { return extent_; }
    VkImage image(std::uint32_t i) const { return images_[i]; }
    VkImageView view(std::uint32_t i) const { return views_[i]; }
    bool vsync() const { return vsync_; }
    std::string_view presentModeName() const;
    bool canCopyFrom() const { return canCopyFrom_; }

private:
    void destroyViews();
    void destroy();

    Device& device_;
    VkSwapchainKHR handle_{};
    VkFormat format_{};
    VkExtent2D extent_{};
    VkPresentModeKHR mode_{};
    bool vsync_{}, canCopyFrom_{};
    std::vector<VkImage> images_;
    std::vector<VkImageView> views_;
    std::vector<VkSemaphore> finished_;  // readiness belongs to the image: the semaphore is busy until its presentation ends
};

}  // namespace kromka::gfx
