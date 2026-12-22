#pragma once
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <Windows.h>
#define VK_USE_PLATFORM_WIN32_KHR
#include <vulkan/vulkan.h>

#include "assets/ProceduralTextures.h"
#include "render/RtPolicy.h"
#include <vector>
#include <string>
#include <cstdint>
#include <functional>

namespace sc {

struct GpuBuffer {
    VkBuffer buffer = VK_NULL_HANDLE;
    VkDeviceMemory memory = VK_NULL_HANDLE;
    VkDeviceSize size = 0;
    void* mapped = nullptr;
    VkDeviceAddress deviceAddress = 0;
};

struct GpuImage {
    VkImage image = VK_NULL_HANDLE;
    VkDeviceMemory memory = VK_NULL_HANDLE;
    VkImageView view = VK_NULL_HANDLE;
    VkFormat format = VK_FORMAT_UNDEFINED;
    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t mipLevels = 1;
    uint32_t arrayLayers = 1;
};

// Device-level RT function pointers (loaded ONLY when hardware RT is active; all null when --rt off!)
struct VulkanRtProcs {
    PFN_vkGetBufferDeviceAddressKHR vkGetBufferDeviceAddress = nullptr;
    PFN_vkCreateAccelerationStructureKHR vkCreateAccelerationStructureKHR = nullptr;
    PFN_vkDestroyAccelerationStructureKHR vkDestroyAccelerationStructureKHR = nullptr;
    PFN_vkGetAccelerationStructureBuildSizesKHR vkGetAccelerationStructureBuildSizesKHR = nullptr;
    PFN_vkCmdBuildAccelerationStructuresKHR vkCmdBuildAccelerationStructuresKHR = nullptr;
    PFN_vkGetAccelerationStructureDeviceAddressKHR vkGetAccelerationStructureDeviceAddressKHR = nullptr;

    bool valid() const {
        return vkGetBufferDeviceAddress && vkCreateAccelerationStructureKHR &&
               vkDestroyAccelerationStructureKHR && vkGetAccelerationStructureBuildSizesKHR &&
               vkCmdBuildAccelerationStructuresKHR && vkGetAccelerationStructureDeviceAddressKHR;
    }
};

class VulkanContext {
public:
    static constexpr uint32_t MAX_FRAMES_IN_FLIGHT = 2;

    VulkanContext() = default;
    ~VulkanContext();

    bool init(HWND hwnd, HINSTANCE hInstance, bool preferUncappedPresent,
              RtModeRequest rtRequested = RtModeRequest::Auto,
              bool simulateNoRt = false);
    void shutdown();

    bool recreateSwapchain(uint32_t width, uint32_t height);

    // Core handles
    VkInstance instance() const { return instance_; }
    VkPhysicalDevice physicalDevice() const { return physicalDevice_; }
    VkDevice device() const { return device_; }
    VkQueue graphicsQueue() const { return graphicsQueue_; }
    VkQueue presentQueue() const { return presentQueue_; }
    uint32_t graphicsQueueFamily() const { return graphicsFamily_; }
    VkCommandPool commandPool() const { return commandPool_; }

    VkSwapchainKHR swapchain() const { return swapchain_; }
    VkFormat swapchainFormat() const { return swapchainFormat_; }
    VkExtent2D swapchainExtent() const { return swapchainExtent_; }
    const std::vector<VkImage>& swapchainImages() const { return swapchainImages_; }
    const std::vector<VkImageView>& swapchainImageViews() const { return swapchainImageViews_; }

    const std::string& gpuName() const { return gpuName_; }
    const std::string& driverVersionString() const { return driverVersion_; }
    const std::string& presentModeName() const { return presentModeName_; }
    float maxAnisotropy() const { return maxAnisotropy_; }
    float timestampPeriodNs() const { return timestampPeriodNs_; }
    bool timestampsSupported() const { return timestampsSupported_; }
    bool validationEnabled() const { return validationEnabled_; }
    uint32_t validationErrorCount() const { return validationErrorCount_; }

    // Hardware RT status (strictly false when --rt off or unsupported GPU)
    const RtCapabilityInfo& rtCapabilities() const { return rtCaps_; }
    const RtResolution& rtResolution() const { return rtRes_; }
    bool rtEnabled() const { return rtRes_.effective == RtEffectiveMode::HardwareRT && rtProcs_.valid(); }
    const VulkanRtProcs& rtProcs() const { return rtProcs_; }

    // Approximate tracked device-local allocations (bytes, for benchmark memory reporting)
    uint64_t trackedDeviceBytes() const { return trackedDeviceBytes_; }

    // Memory & resource helpers
    uint32_t findMemoryType(uint32_t typeFilter, VkMemoryPropertyFlags props) const;
    GpuBuffer createBuffer(VkDeviceSize size, VkBufferUsageFlags usage, VkMemoryPropertyFlags props, bool mapPersistent = false) const;
    void destroyBuffer(GpuBuffer& b) const;

    GpuBuffer createDeviceLocalBuffer(const void* data, VkDeviceSize size, VkBufferUsageFlags usage) const;
    VkDeviceAddress getBufferAddress(VkBuffer buf) const;

    GpuImage createImage(uint32_t w, uint32_t h, VkFormat format, VkImageUsageFlags usage,
                         VkImageAspectFlags aspect, uint32_t mipLevels = 1, uint32_t layers = 1,
                         VkImageCreateFlags flags = 0, VkImageViewType viewType = VK_IMAGE_VIEW_TYPE_2D) const;
    void destroyImage(GpuImage& img) const;

    GpuImage uploadTexture2D(const ImageData& img, bool generateMipmaps = true) const;

    void immediateSubmit(const std::function<void(VkCommandBuffer)>& fn) const;

    static void transitionImageLayout(VkCommandBuffer cmd, VkImage image,
                                      VkImageLayout oldLayout, VkImageLayout newLayout,
                                      VkImageAspectFlags aspect = VK_IMAGE_ASPECT_COLOR_BIT,
                                      uint32_t baseMip = 0, uint32_t mipCount = 1,
                                      uint32_t baseLayer = 0, uint32_t layerCount = 1);

    VkShaderModule loadShaderModule(const std::string& relativeSpvPath) const;

private:
    bool createInstance();
    bool createSurface(HWND hwnd, HINSTANCE hInstance);
    bool pickPhysicalDevice();
    void queryRtCapabilities(VkPhysicalDevice pd);
    bool createLogicalDevice();
    bool createSwapchain(uint32_t width, uint32_t height);
    void destroySwapchain();

    VkInstance instance_ = VK_NULL_HANDLE;
    VkDebugUtilsMessengerEXT debugMessenger_ = VK_NULL_HANDLE;
    VkSurfaceKHR surface_ = VK_NULL_HANDLE;
    VkPhysicalDevice physicalDevice_ = VK_NULL_HANDLE;
    VkDevice device_ = VK_NULL_HANDLE;

    uint32_t graphicsFamily_ = 0;
    uint32_t presentFamily_ = 0;
    VkQueue graphicsQueue_ = VK_NULL_HANDLE;
    VkQueue presentQueue_ = VK_NULL_HANDLE;
    VkCommandPool commandPool_ = VK_NULL_HANDLE;

    VkSwapchainKHR swapchain_ = VK_NULL_HANDLE;
    VkFormat swapchainFormat_ = VK_FORMAT_B8G8R8A8_UNORM;
    VkExtent2D swapchainExtent_{0, 0};
    std::vector<VkImage> swapchainImages_;
    std::vector<VkImageView> swapchainImageViews_;

    bool preferUncappedPresent_ = false;
    RtModeRequest rtRequested_ = RtModeRequest::Auto;
    bool simulateNoRt_ = false;
    RtCapabilityInfo rtCaps_{};
    RtResolution rtRes_{};
    VulkanRtProcs rtProcs_{};

    bool validationEnabled_ = false;
    uint32_t validationErrorCount_ = 0;
    float maxAnisotropy_ = 8.0f;
    float timestampPeriodNs_ = 1.0f;
    bool timestampsSupported_ = false;
    std::string gpuName_;
    std::string driverVersion_;
    std::string presentModeName_;
    VkPhysicalDeviceMemoryProperties memProps_{};
    mutable uint64_t trackedDeviceBytes_ = 0;
};

} // namespace sc
