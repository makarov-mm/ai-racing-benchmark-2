// Thin layer over the Vulkan 1.3 C API: instance / device / swap chain, memory, uploads,
// barriers, pipelines. No third-party helpers (no VMA, no volk).
#pragma once
#include <vulkan/vulkan.h>

#include <functional>
#include <string>
#include <vector>

#include "rt_caps.h"

namespace hr {

struct GpuBuffer {
    VkBuffer buffer = VK_NULL_HANDLE;
    VkDeviceMemory memory = VK_NULL_HANDLE;
    VkDeviceSize offset = 0, size = 0;
    void* mapped = nullptr;
    bool dedicated = false;
};

struct GpuImage {
    VkImage image = VK_NULL_HANDLE;
    VkDeviceMemory memory = VK_NULL_HANDLE;
    VkImageView view = VK_NULL_HANDLE;       // whole image (all mips / layers)
    VkFormat format = VK_FORMAT_UNDEFINED;
    uint32_t width = 0, height = 0, mips = 1, layers = 1;
    VkImageAspectFlags aspect = VK_IMAGE_ASPECT_COLOR_BIT;
    VkImageLayout layout = VK_IMAGE_LAYOUT_UNDEFINED;   // tracked layout of the whole image
    bool dedicated = false;
    bool external = false;                   // swap-chain image: not owned
};

struct ImageDesc {
    uint32_t width = 1, height = 1;
    VkFormat format = VK_FORMAT_R8G8B8A8_UNORM;
    VkImageUsageFlags usage = 0;
    uint32_t mips = 1, layers = 1;
    bool cube = false;
    bool arrayView = false;    // force a 2D-array view even for one layer
    bool dedicated = false;    // own allocation (resize-dependent targets)
};

enum class BlendMode { None, Alpha, Premultiplied, Additive };

struct PipelineDesc {
    VkShaderModule vs = VK_NULL_HANDLE, fs = VK_NULL_HANDLE;
    VkPipelineLayout layout = VK_NULL_HANDLE;
    std::vector<VkVertexInputBindingDescription> bindings;
    std::vector<VkVertexInputAttributeDescription> attributes;
    VkFormat colorFormat = VK_FORMAT_UNDEFINED;   // UNDEFINED = depth only
    VkFormat depthFormat = VK_FORMAT_UNDEFINED;
    bool depthTest = false, depthWrite = false;
    VkCompareOp depthCompare = VK_COMPARE_OP_GREATER_OR_EQUAL;
    BlendMode blend = BlendMode::None;
    bool depthBias = false;        // dynamic depth bias
    bool depthClamp = false;
    VkPrimitiveTopology topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
};

struct Swapchain {
    VkSwapchainKHR handle = VK_NULL_HANDLE;
    VkFormat format = VK_FORMAT_UNDEFINED;
    VkColorSpaceKHR colorSpace = VK_COLOR_SPACE_SRGB_NONLINEAR_KHR;
    VkPresentModeKHR presentMode = VK_PRESENT_MODE_FIFO_KHR;
    VkExtent2D extent{0, 0};
    std::vector<GpuImage> images;
    bool srgbFormat = false;
};

class Gpu {
public:
    struct InitInfo {
        bool validation = false;
        RtRequest rtRequest = RtRequest::Off;                       // Off: nothing about ray tracing is probed or enabled
        std::string rtSimulateMissing;                              // test option: pretend one capability is absent
        std::vector<const char*> instanceExtensions;               // platform surface extensions
        std::function<VkSurfaceKHR(VkInstance)> createSurface;      // empty -> no surface (off-screen only)
    };

    bool init(const InitInfo& info, std::string& error);
    void shutdown();

    // --- objects
    VkInstance instance = VK_NULL_HANDLE;
    VkPhysicalDevice phys = VK_NULL_HANDLE;
    VkDevice dev = VK_NULL_HANDLE;
    VkSurfaceKHR surface = VK_NULL_HANDLE;
    VkQueue queue = VK_NULL_HANDLE;
    uint32_t queueFamily = 0;
    VkCommandPool pool = VK_NULL_HANDLE;
    VkPhysicalDeviceProperties props{};
    VkPhysicalDeviceMemoryProperties memProps{};
    std::string gpuName, driverInfo;
    bool validationActive = false;
    uint32_t validationMessages = 0;
    float maxAnisotropy = 1.0f;
    Swapchain swap;
    // --- ray tracing (optional; everything below stays empty when the request is "off")
    RtCaps rtCaps;
    RtDecision rtDecision;                  // result of the capability check before device creation
    bool rtDevice = false;                  // the device was created with the ray-tracing extensions and features
    std::string rtSimulateMissing;          // capability removed on purpose (test option), empty = none
    struct RtProcs {
        PFN_vkCreateAccelerationStructureKHR create = nullptr;
        PFN_vkDestroyAccelerationStructureKHR destroy = nullptr;
        PFN_vkGetAccelerationStructureBuildSizesKHR buildSizes = nullptr;
        PFN_vkCmdBuildAccelerationStructuresKHR cmdBuild = nullptr;
        PFN_vkGetAccelerationStructureDeviceAddressKHR address = nullptr;
    } rt;
    VkDeviceAddress bufferAddress(const GpuBuffer& b) const;
    uint64_t deviceLocalBudget() const;     // free device-local memory in bytes (heap size when the driver has no budget extension)
    uint64_t deviceLocalUsage() const;      // device-local memory used by this process in bytes (0 when the driver cannot tell)
    float timestampPeriod = 0.0f;           // nanoseconds per timestamp tick, 0 = timestamps unsupported on this queue

    // --- swap chain
    bool createSwapchain(uint32_t width, uint32_t height, bool vsync, std::string& error);
    void destroySwapchain();
    static const char* presentModeName(VkPresentModeKHR m);

    // --- memory / buffers / images
    GpuBuffer createBuffer(VkDeviceSize size, VkBufferUsageFlags usage, bool hostVisible, bool dedicated = false);
    void destroyBuffer(GpuBuffer& b);
    GpuBuffer uploadBuffer(const void* data, VkDeviceSize size, VkBufferUsageFlags usage);
    GpuImage createImage(const ImageDesc& d);
    void destroyImage(GpuImage& img);
    VkImageView createView(const GpuImage& img, VkImageViewType type, uint32_t baseMip, uint32_t mipCount, uint32_t baseLayer, uint32_t layerCount);
    // mips[i] holds all layers of level i back to back
    void uploadImage(GpuImage& img, const std::vector<std::vector<uint8_t>>& mips, uint32_t bytesPerPixel);
    VkSampler createSampler(VkFilter filter, VkSamplerMipmapMode mip, VkSamplerAddressMode address, float anisotropy, bool compare = false, float maxLod = 16.0f);
    bool formatSupports(VkFormat f, VkFormatFeatureFlags features) const;

    // --- commands
    VkCommandBuffer beginOneTime();
    void endOneTime(VkCommandBuffer cmd);
    void transition(VkCommandBuffer cmd, GpuImage& img, VkImageLayout newLayout);
    void transitionRange(VkCommandBuffer cmd, const GpuImage& img, VkImageLayout oldLayout, VkImageLayout newLayout, uint32_t baseMip, uint32_t mipCount,
                         uint32_t baseLayer, uint32_t layerCount);

    // --- shaders / pipelines
    VkShaderModule loadShader(const std::string& path, std::string& error);
    VkPipeline createPipeline(const PipelineDesc& d);
    VkDescriptorSetLayout createSetLayout(const std::vector<VkDescriptorSetLayoutBinding>& bindings);

private:
    struct MemBlock {
        VkDeviceMemory mem = VK_NULL_HANDLE;
        VkDeviceSize size = 0, used = 0;
        uint32_t type = 0;
        bool image = false;
        void* mapped = nullptr;
    };
    bool allocate(const VkMemoryRequirements& req, VkMemoryPropertyFlags flags, bool image, bool dedicated, VkDeviceMemory& mem, VkDeviceSize& offset, void** mapped,
                  bool deviceAddress = false);
    bool hasMemoryBudget_ = false;
    uint32_t findMemoryType(uint32_t bits, VkMemoryPropertyFlags flags) const;

    std::vector<MemBlock> blocks_;
    VkDebugUtilsMessengerEXT messenger_ = VK_NULL_HANDLE;
    bool hasSurfaceExt_ = false;
};

}  // namespace hr
