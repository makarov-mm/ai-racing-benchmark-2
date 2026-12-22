#include "gfx/swapchain.hpp"

#include <algorithm>
#include <array>

#include "core/log.hpp"

namespace kromka::gfx {

void Swapchain::destroyViews() {
    for (const VkImageView v : views_) vkDestroyImageView(device_.handle(), v, nullptr);
    for (const VkSemaphore s : finished_) vkDestroySemaphore(device_.handle(), s, nullptr);
    views_.clear();
    finished_.clear();
    images_.clear();
}

void Swapchain::destroy() {
    destroyViews();
    if (handle_) vkDestroySwapchainKHR(device_.handle(), handle_, nullptr);
    handle_ = VK_NULL_HANDLE;
}

bool Swapchain::create(std::uint32_t width, std::uint32_t height, bool vsync) {
    VkSurfaceCapabilitiesKHR caps{};
    check(vkGetPhysicalDeviceSurfaceCapabilitiesKHR(device_.gpu(), device_.surface(), &caps), "Surface properties");
    VkExtent2D extent = caps.currentExtent;
    if (extent.width == UINT32_MAX) {
        extent.width = std::clamp(width, caps.minImageExtent.width, caps.maxImageExtent.width);
        extent.height = std::clamp(height, caps.minImageExtent.height, caps.maxImageExtent.height);
    }
    std::uint32_t count = 0;
    vkGetPhysicalDeviceSurfaceFormatsKHR(device_.gpu(), device_.surface(), &count, nullptr);
    std::vector<VkSurfaceFormatKHR> formats(count);
    vkGetPhysicalDeviceSurfaceFormatsKHR(device_.gpu(), device_.surface(), &count, formats.data());
    // The last pass performs the sRGB encoding, so a format without hardware conversion is needed.
    VkSurfaceFormatKHR chosen = formats.front();
    for (const VkFormat wanted : {VK_FORMAT_R8G8B8A8_UNORM, VK_FORMAT_B8G8R8A8_UNORM}) {
        const auto it = std::ranges::find_if(formats, [&](const VkSurfaceFormatKHR& f) { return f.format == wanted && f.colorSpace == VK_COLOR_SPACE_SRGB_NONLINEAR_KHR; });
        if (it != formats.end()) chosen = *it;
    }

    format_ = chosen.format;
    if (extent.width == 0 || extent.height == 0) return false;  // the window is minimised

    vkGetPhysicalDeviceSurfacePresentModesKHR(device_.gpu(), device_.surface(), &count, nullptr);
    std::vector<VkPresentModeKHR> modes(count);
    vkGetPhysicalDeviceSurfacePresentModesKHR(device_.gpu(), device_.surface(), &count, modes.data());
    vsync_ = vsync;
    mode_ = VK_PRESENT_MODE_FIFO_KHR;
    if (!vsync)
        for (const VkPresentModeKHR wanted : {VK_PRESENT_MODE_FIFO_RELAXED_KHR, VK_PRESENT_MODE_MAILBOX_KHR, VK_PRESENT_MODE_IMMEDIATE_KHR})
            if (std::ranges::contains(modes, wanted)) mode_ = wanted;

    VkSwapchainCreateInfoKHR info{VK_STRUCTURE_TYPE_SWAPCHAIN_CREATE_INFO_KHR};
    info.surface = device_.surface();
    info.minImageCount = std::max(caps.minImageCount + 1, 3u);
    if (caps.maxImageCount > 0) info.minImageCount = std::min(info.minImageCount, caps.maxImageCount);
    info.imageFormat = chosen.format;
    info.imageColorSpace = chosen.colorSpace;
    info.imageExtent = extent;
    info.imageArrayLayers = 1;
    canCopyFrom_ = (caps.supportedUsageFlags & VK_IMAGE_USAGE_TRANSFER_SRC_BIT) != 0;
    info.imageUsage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | (canCopyFrom_ ? VkImageUsageFlags(VK_IMAGE_USAGE_TRANSFER_SRC_BIT) : 0u);
    info.imageSharingMode = VK_SHARING_MODE_EXCLUSIVE;
    info.preTransform = caps.currentTransform;
    info.compositeAlpha = (caps.supportedCompositeAlpha & VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR) != 0 ? VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR : VK_COMPOSITE_ALPHA_INHERIT_BIT_KHR;
    info.presentMode = mode_;
    info.clipped = VK_TRUE;
    info.oldSwapchain = handle_;
    VkSwapchainKHR created{};
    check(vkCreateSwapchainKHR(device_.handle(), &info, nullptr, &created), "Creating the swapchain");
    destroy();
    handle_ = created;
    extent_ = extent;

    check(vkGetSwapchainImagesKHR(device_.handle(), handle_, &count, nullptr), "Swapchain images");
    images_.resize(count);
    check(vkGetSwapchainImagesKHR(device_.handle(), handle_, &count, images_.data()), "Swapchain images");
    for (const VkImage image : images_) {
        VkImageViewCreateInfo view{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
        view.image = image;
        view.viewType = VK_IMAGE_VIEW_TYPE_2D;
        view.format = format_;
        view.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
        check(vkCreateImageView(device_.handle(), &view, nullptr, &views_.emplace_back()), "Swapchain view");
        const VkSemaphoreCreateInfo semaphore{VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO};
        check(vkCreateSemaphore(device_.handle(), &semaphore, nullptr, &finished_.emplace_back()), "Present semaphore");
    }
    log::info("Swapchain {}x{}, {} images, mode {}", extent.width, extent.height, count, presentModeName());
    return true;
}

VkResult Swapchain::acquire(VkSemaphore signal, std::uint32_t& index) const {
    return vkAcquireNextImageKHR(device_.handle(), handle_, UINT64_MAX, signal, VK_NULL_HANDLE, &index);
}

VkResult Swapchain::submit(VkCommandBuffer cmd, VkSemaphore acquired, VkFence done, std::uint32_t index) const {
    VkSemaphoreSubmitInfo wait{VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO};
    wait.semaphore = acquired;
    wait.stageMask = use::kAcquired.stage;
    VkSemaphoreSubmitInfo signal{VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO};
    signal.semaphore = finished_[index];
    signal.stageMask = use::kPresent.stage;
    VkCommandBufferSubmitInfo commands{VK_STRUCTURE_TYPE_COMMAND_BUFFER_SUBMIT_INFO};
    commands.commandBuffer = cmd;
    VkSubmitInfo2 submit{VK_STRUCTURE_TYPE_SUBMIT_INFO_2};
    submit.waitSemaphoreInfoCount = submit.commandBufferInfoCount = submit.signalSemaphoreInfoCount = 1;
    submit.pWaitSemaphoreInfos = &wait;
    submit.pCommandBufferInfos = &commands;
    submit.pSignalSemaphoreInfos = &signal;
    check(vkQueueSubmit2(device_.queue(), 1, &submit, done), "Submitting the frame");

    VkPresentInfoKHR info{VK_STRUCTURE_TYPE_PRESENT_INFO_KHR};
    info.waitSemaphoreCount = 1;
    info.pWaitSemaphores = &finished_[index];
    info.swapchainCount = 1;
    info.pSwapchains = &handle_;
    info.pImageIndices = &index;
    return vkQueuePresentKHR(device_.queue(), &info);
}

std::string_view Swapchain::presentModeName() const {
    switch (mode_) {
        case VK_PRESENT_MODE_IMMEDIATE_KHR: return "IMMEDIATE";
        case VK_PRESENT_MODE_MAILBOX_KHR: return "MAILBOX";
        case VK_PRESENT_MODE_FIFO_RELAXED_KHR: return "FIFO_RELAXED";
        case VK_PRESENT_MODE_FIFO_KHR: return "FIFO";
        default: return "other";
    }
}

}  // namespace kromka::gfx
