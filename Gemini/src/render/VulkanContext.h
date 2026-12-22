#pragma once
// ============================================================================
// Vulkan 1.3 Context, Discrete GPU Selector, Optional KHR Hardware Ray Tracing
// Capability Probing, Swapchain & Resource Allocator — Costa Veloce
// - Supports --rt auto, --rt on, and --rt off (plus --simulate-no-rt testing)
// - In forced-off mode (--rt off), skips all RT device extensions, feature
//   chains, buffer device address setup, and acceleration structure functions
// - On unsupported hardware (even with --rt on), cleanly creates a Vulkan 1.3
//   raster device and records an explicit English fallback reason
// ============================================================================

#include <windows.h>
#include <vulkan/vulkan.h>
#include <vector>
#include <string>
#include <cstdint>

namespace cv {

enum class RtMode : uint8_t {
    Auto = 0,
    On   = 1,
    Off  = 2
};

inline const char* rtModeName(RtMode m) {
    switch (m) {
        case RtMode::Auto: return "AUTO";
        case RtMode::On:   return "ON";
        case RtMode::Off:
        default:           return "OFF";
    }
}

struct GpuBuffer {
    VkBuffer        buffer        = VK_NULL_HANDLE;
    VkDeviceMemory  memory        = VK_NULL_HANDLE;
    VkDeviceSize    size          = 0;
    VkDeviceAddress deviceAddress = 0;
    VkDeviceSize    alignedOffset = 0;
    void*           mappedPtr     = nullptr;
};

struct GpuImage {
    VkImage        image       = VK_NULL_HANDLE;
    VkDeviceMemory memory      = VK_NULL_HANDLE;
    VkImageView    view        = VK_NULL_HANDLE;
    VkFormat       format      = VK_FORMAT_UNDEFINED;
    uint32_t       width       = 0;
    uint32_t       height      = 0;
    uint32_t       mipLevels   = 1;
    uint32_t       arrayLayers = 1;
};

struct RtDispatchTable {
    PFN_vkCreateAccelerationStructureKHR            createAccelerationStructure       = nullptr;
    PFN_vkDestroyAccelerationStructureKHR           destroyAccelerationStructure      = nullptr;
    PFN_vkGetAccelerationStructureBuildSizesKHR     getAccelerationStructureBuildSizes= nullptr;
    PFN_vkCmdBuildAccelerationStructuresKHR         cmdBuildAccelerationStructures    = nullptr;
    PFN_vkGetAccelerationStructureDeviceAddressKHR  getAccelerationStructureAddress   = nullptr;

    bool isComplete() const {
        return createAccelerationStructure != nullptr &&
               destroyAccelerationStructure != nullptr &&
               getAccelerationStructureBuildSizes != nullptr &&
               cmdBuildAccelerationStructures != nullptr &&
               getAccelerationStructureAddress != nullptr;
    }
};

class VulkanContext {
public:
    VulkanContext() = default;
    ~VulkanContext();

    VulkanContext(const VulkanContext&) = delete;
    VulkanContext& operator=(const VulkanContext&) = delete;

    bool initialize(HINSTANCE hInstance, HWND hwnd, uint32_t width, uint32_t height,
                    bool uncappedBenchmark, RtMode initialRtRequest = RtMode::Auto,
                    bool simulateMissingRt = false);
    void shutdown();

    bool recreateSwapchain(uint32_t width, uint32_t height, bool uncappedBenchmark);

    VkInstance       instance() const { return instance_; }
    VkPhysicalDevice physicalDevice() const { return physicalDevice_; }
    VkDevice         device() const { return device_; }
    VkQueue          graphicsQueue() const { return graphicsQueue_; }
    uint32_t         graphicsQueueFamily() const { return graphicsQueueFamily_; }
    VkCommandPool    commandPool() const { return commandPool_; }

    VkSwapchainKHR   swapchain() const { return swapchain_; }
    VkFormat         swapchainFormat() const { return swapchainFormat_; }
    bool             swapchainIsSrgb() const { return swapchainIsSrgb_; }
    VkExtent2D       swapchainExtent() const { return swapchainExtent_; }
    VkPresentModeKHR presentMode() const { return presentMode_; }
    const char*      presentModeName() const;

    uint32_t         swapchainImageCount() const { return static_cast<uint32_t>(swapchainImages_.size()); }
    VkImage          swapchainImage(uint32_t idx) const { return swapchainImages_[idx]; }
    VkImageView      swapchainImageView(uint32_t idx) const { return swapchainViews_[idx]; }
    VkSemaphore      renderFinishedSemaphoreForImage(uint32_t imgIdx) const { return imageRenderFinishedSemaphores_[imgIdx]; }

    const std::string& gpuName() const { return gpuName_; }
    uint32_t           driverVersionRaw() const { return driverVersionRaw_; }
    std::string        driverVersionString() const;
    uint64_t           deviceLocalVramMB() const { return deviceLocalVramMB_; }
    uint64_t           allocatedGpuBytes() const { return totalAllocatedBytes_; }
    float              maxSamplerAnisotropy() const { return maxAnisotropy_; }
    VkSampleCountFlagBits msaaSamples() const { return msaaSamples_; }
    VkResolveModeFlagBits depthResolveMode() const { return depthResolveMode_; }
    uint32_t           minUniformBufferAlignment() const { return minUboAlignment_; }

    // Hardware Ray Tracing & GPU Timestamp Capabilities
    RtMode             startupRtRequest() const { return startupRtRequest_; }
    bool               rtDeviceReady() const { return rtDeviceReady_; }
    const std::string& rtDeviceFallbackReason() const { return rtFallbackReason_; }
    const RtDispatchTable& rtProcs() const { return rtProcs_; }
    uint32_t           asScratchAlignment() const { return minAsScratchAlign_; }
    bool               supportsTimestamps() const { return supportsTimestamps_; }
    float              timestampPeriodNs() const { return timestampPeriodNs_; }

    // Validation telemetry (Debug builds)
    bool               validationLayerActive() const { return validationEnabled_; }
    uint32_t           validationWarningCount() const;
    uint32_t           validationErrorCount() const;

    // Memory & Resource Helpers
    uint32_t findMemoryType(uint32_t typeFilter, VkMemoryPropertyFlags properties) const;

    bool createBuffer(VkDeviceSize size, VkBufferUsageFlags usage,
                      VkMemoryPropertyFlags properties, GpuBuffer& outBuffer,
                      bool mapPersistent = false, uint32_t minAddressAlignment = 0) const;
    void destroyBuffer(GpuBuffer& buf) const;

    bool uploadToDeviceBuffer(const void* srcData, VkDeviceSize size,
                              VkBufferUsageFlags usage, GpuBuffer& outBuffer) const;

    bool createImage(uint32_t width, uint32_t height, uint32_t mipLevels, uint32_t arrayLayers,
                     VkSampleCountFlagBits samples, VkFormat format, VkImageTiling tiling,
                     VkImageUsageFlags usage, VkImageCreateFlags flags,
                     VkImageAspectFlags viewAspect, VkImageViewType viewType,
                     GpuImage& outImage) const;
    void destroyImage(GpuImage& img) const;

    VkCommandBuffer beginSingleTimeCommands() const;
    void            endSingleTimeCommands(VkCommandBuffer cmd) const;

private:
    bool createInstance();
    bool selectPhysicalDeviceAndQueue();
    bool createLogicalDevice(RtMode rtRequest, bool simulateMissingRt);
    void cleanupSwapchain();

    VkInstance               instance_            = VK_NULL_HANDLE;
    VkDebugUtilsMessengerEXT debugMessenger_      = VK_NULL_HANDLE;
    VkSurfaceKHR             surface_             = VK_NULL_HANDLE;
    VkPhysicalDevice         physicalDevice_      = VK_NULL_HANDLE;
    VkDevice                 device_              = VK_NULL_HANDLE;
    VkQueue                  graphicsQueue_       = VK_NULL_HANDLE;
    uint32_t                 graphicsQueueFamily_ = 0;
    VkCommandPool            commandPool_         = VK_NULL_HANDLE;

    VkSwapchainKHR           swapchain_           = VK_NULL_HANDLE;
    VkFormat                 swapchainFormat_     = VK_FORMAT_B8G8R8A8_SRGB;
    bool                     swapchainIsSrgb_     = true;
    VkExtent2D               swapchainExtent_{0, 0};
    VkPresentModeKHR         presentMode_         = VK_PRESENT_MODE_FIFO_KHR;
    std::vector<VkImage>     swapchainImages_;
    std::vector<VkImageView> swapchainViews_;
    std::vector<VkSemaphore> imageRenderFinishedSemaphores_;

    std::string              gpuName_             = "Unknown GPU";
    uint32_t                 vendorId_            = 0;
    uint32_t                 driverVersionRaw_    = 0;
    uint64_t                 deviceLocalVramMB_   = 0;
    mutable uint64_t         totalAllocatedBytes_ = 0;
    float                    maxAnisotropy_       = 1.0f;
    uint32_t                 minUboAlignment_     = 256;
    VkSampleCountFlagBits    msaaSamples_         = VK_SAMPLE_COUNT_1_BIT;
    VkResolveModeFlagBits    depthResolveMode_    = VK_RESOLVE_MODE_NONE;
    bool                     validationEnabled_   = false;

    RtMode                   startupRtRequest_    = RtMode::Auto;
    bool                     rtDeviceReady_       = false;
    bool                     bdaEnabled_          = false;
    std::string              rtFallbackReason_;
    RtDispatchTable          rtProcs_{};
    uint32_t                 minAsScratchAlign_   = 256;
    bool                     supportsTimestamps_  = false;
    float                    timestampPeriodNs_   = 1.0f;
};

} // namespace cv
