#include "gfx/loading_screen.hpp"

#include "world/font.hpp"

namespace kromka::gfx {
namespace {

constexpr Vec3 kBackground{0.050f, 0.062f, 0.082f}, kTitle{0.96f, 0.95f, 0.92f}, kCaption{0.56f, 0.59f, 0.63f}, kMarking{1.0f, 0.62f, 0.22f};

VkClearRect rectangle(int x, int y, int width, int height) { return {{{x, y}, {std::uint32_t(width), std::uint32_t(height)}}, 0, 1}; }

}  // namespace

LoadingScreen::LoadingScreen(Device& device, Swapchain& swapchain) : device_(device), swapchain_(swapchain) {
    const VkDevice d = device_.handle();
    VkCommandPoolCreateInfo pool{VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO};
    pool.queueFamilyIndex = device_.queueFamily();
    check(vkCreateCommandPool(d, &pool, nullptr, &pool_), "Splash command pool");
    VkCommandBufferAllocateInfo allocate{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
    allocate.commandPool = pool_;
    allocate.commandBufferCount = 1;
    check(vkAllocateCommandBuffers(d, &allocate, &cmd_), "Splash command buffer");
    VkFenceCreateInfo fence{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
    fence.flags = VK_FENCE_CREATE_SIGNALED_BIT;
    check(vkCreateFence(d, &fence, nullptr, &fence_), "Splash fence");
    const VkSemaphoreCreateInfo semaphore{VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO};
    check(vkCreateSemaphore(d, &semaphore, nullptr, &acquired_), "Splash semaphore");
}

LoadingScreen::~LoadingScreen() {
    device_.waitIdle();
    vkDestroySemaphore(device_.handle(), acquired_, nullptr);
    vkDestroyFence(device_.handle(), fence_, nullptr);
    vkDestroyCommandPool(device_.handle(), pool_, nullptr);
}

LoadingScreen::Letters LoadingScreen::rasterize(std::string_view text, Vec2 center, float scale, float tracking) const {
    const Font& font = Font::instance();
    const VkExtent2D extent = swapchain_.extent();
    float width = font.measure(text) - tracking, index = 0;
    font.layout(text, [&](const Glyph&, float) { width += tracking; });
    const Vec2 origin{center.x - width * scale / 2, center.y + Font::kCapHeight * scale / 2};
    Letters out;
    font.layout(text, [&](const Glyph& g, float x) {
        const float left = origin.x + (x + tracking * index++) * scale, reach = Font::kHalfStroke * scale + 1;
        const int x0 = std::max(int(left - reach), 0), x1 = std::min(int(left + g.width * scale + reach) + 1, int(extent.width));
        const int y0 = std::max(int(origin.y - 13.5f * scale), 0), y1 = std::min(int(origin.y + 3 * scale), int(extent.height));
        const auto shadeAt = [&](int px, int py) {
            const Vec2 p{(float(px) + 0.5f - left) / scale, (origin.y - float(py) - 0.5f) / scale};
            return int(saturate(0.5f + (Font::kHalfStroke - Font::distance(g, p)) * scale) * float(kShades) + 0.5f);
        };
        // Neighbouring points of equal coverage merge into one row segment.
        for (int y = y0; y < y1; ++y)
            for (int px = x0, start = x0, shade = 0; px <= x1; ++px) {
                const int next = px < x1 ? shadeAt(px, y) : 0;
                if (next == shade) continue;
                if (shade > 0) out[std::size_t(shade - 1)].push_back(rectangle(start, y, px - start, 1));
                start = px;
                shade = next;
            }
    });
    return out;
}

void LoadingScreen::layout(std::string_view caption) {
    const VkExtent2D e = swapchain_.extent();
    const Vec2 middle{float(e.width) / 2, float(e.height) / 2};
    unit_ = std::min(float(e.height) / 1080.0f, float(e.width) / 1500.0f);
    caption_ = caption;
    titleLetters_ = rasterize("KROMKA", middle - Vec2{0, 70 * unit_}, 9.6f * unit_, 1.5f);
    captionLetters_ = rasterize(caption, middle + Vec2{0, 74 * unit_}, 2.1f * unit_, 0.7f);
}

void LoadingScreen::record(VkCommandBuffer cmd, std::uint32_t index, double time) const {
    const VkExtent2D extent = swapchain_.extent();
    barrier(cmd, swapchain_.image(index), VK_IMAGE_ASPECT_COLOR_BIT, use::kAcquired, use::kColorWrite);
    VkRenderingAttachmentInfo target{VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
    target.imageView = swapchain_.view(index);
    target.imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
    target.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
    target.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    target.clearValue.color = {{kBackground.x, kBackground.y, kBackground.z, 1}};
    VkRenderingInfo rendering{VK_STRUCTURE_TYPE_RENDERING_INFO};
    rendering.renderArea.extent = extent;
    rendering.layerCount = 1;
    rendering.colorAttachmentCount = 1;
    rendering.pColorAttachments = &target;
    vkCmdBeginRendering(cmd, &rendering);

    const auto fill = [&](const std::vector<VkClearRect>& rects, const Vec3& color) {
        if (rects.empty()) return;
        const VkClearAttachment clear{VK_IMAGE_ASPECT_COLOR_BIT, 0, {{{color.x, color.y, color.z, 1}}}};
        vkCmdClearAttachments(cmd, 1, &clear, std::uint32_t(rects.size()), rects.data());
    };
    for (std::size_t i = 0; i < kShades; ++i) {
        const float cover = float(i + 1) / float(kShades);
        fill(titleLetters_[i], lerp(kBackground, kTitle, cover));
        fill(captionLetters_[i], lerp(kBackground, kCaption, cover));
    }
    // A dashed line runs towards the viewer like centre markings.
    const double period = 150 * double(unit_), dash = period / 3;
    std::vector<VkClearRect> dashes;
    for (double x = -std::fmod(time * 420 * double(unit_), period); x < extent.width; x += period) {
        const int from = std::max(int(x), 0), to = std::min(int(x + dash), int(extent.width));
        if (to > from) dashes.push_back(rectangle(from, int(float(extent.height) / 2 + 10 * unit_), to - from, std::max(int(5 * unit_), 1)));
    }
    fill(dashes, kMarking);

    vkCmdEndRendering(cmd);
    barrier(cmd, swapchain_.image(index), VK_IMAGE_ASPECT_COLOR_BIT, use::kColorWrite, use::kPresent);
}

void LoadingScreen::draw(std::uint32_t width, std::uint32_t height, double time, std::string_view caption) {
    const VkDevice d = device_.handle();
    if (stale_) {
        device_.waitIdle();
        if (!swapchain_.create(width, height, true)) return;  // the window is minimised
        stale_ = false;
        layout(caption);
    }
    if (caption != caption_) layout(caption);
    check(vkWaitForFences(d, 1, &fence_, VK_TRUE, UINT64_MAX), "Waiting for the splash");
    std::uint32_t index = 0;
    const VkResult acquired = swapchain_.acquire(acquired_, index);
    if (acquired == VK_ERROR_OUT_OF_DATE_KHR) {
        stale_ = true;
        return;
    }
    if (acquired != VK_SUBOPTIMAL_KHR) check(acquired, "Acquiring the splash image");
    check(vkResetFences(d, 1, &fence_), "Resetting the splash fence");
    check(vkResetCommandPool(d, pool_, 0), "Resetting the splash commands");
    VkCommandBufferBeginInfo begin{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
    begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    check(vkBeginCommandBuffer(cmd_, &begin), "Beginning the splash");
    record(cmd_, index, time);
    check(vkEndCommandBuffer(cmd_), "Ending the splash");
    const VkResult presented = swapchain_.submit(cmd_, acquired_, fence_, index);
    if (presented == VK_ERROR_OUT_OF_DATE_KHR || presented == VK_SUBOPTIMAL_KHR || acquired == VK_SUBOPTIMAL_KHR) stale_ = true;
    else check(presented, "Presenting the splash");
}

}  // namespace kromka::gfx
