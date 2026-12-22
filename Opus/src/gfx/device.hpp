// Vulkan device: instance, GPU selection, queue, memory, buffers and images.
#pragma once

#include <vulkan/vulkan_core.h>

#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

#include "gfx/rt_device.hpp"
#include "platform/platform.hpp"

namespace kromka::gfx {

struct GfxError : std::runtime_error {
    using std::runtime_error::runtime_error;
};
// The driver has reset the device: everything on it is gone, a new one may work.
struct DeviceLost : GfxError {
    using GfxError::GfxError;
};

const char* resultName(VkResult result);
void check(VkResult result, const char* what);

// ---------------------------------------------------------------- memory

struct Allocation {
    VkDeviceMemory memory{};
    VkDeviceSize offset{}, size{};
    std::byte* mapped{};
    std::uint32_t pool{};   // pool number; UINT32_MAX means a dedicated allocation
    std::uint32_t block{};
};

// Block allocator: large blocks per memory type with a list of free ranges inside. Buffers whose address is used by shaders or
// by the structure builder come from blocks of their own.
class MemoryAllocator {
public:
    void init(VkPhysicalDevice gpu, VkDevice device);
    void destroy();
    enum class Content : std::uint8_t { Image, Buffer, AddressedBuffer };
    Allocation allocate(const VkMemoryRequirements& requirements, VkMemoryPropertyFlags required, Content content, bool dedicated);
    void free(const Allocation& allocation);
    VkDeviceSize totalAllocated() const { return total_; }

private:
    struct Range {
        VkDeviceSize offset{}, size{};
    };
    struct Block {
        VkDeviceMemory memory{};
        VkDeviceSize size{};
        std::byte* mapped{};
        std::vector<Range> freeRanges;
    };
    struct Pool {
        std::uint32_t type{};
        Content content{};
        std::vector<Block> blocks;
    };

    std::uint32_t findType(std::uint32_t bits, VkMemoryPropertyFlags required) const;
    std::pair<VkDeviceMemory, std::byte*> allocateMemory(VkDeviceSize size, std::uint32_t type, Content content);

    VkDevice device_{};
    VkPhysicalDeviceMemoryProperties properties_{};
    std::vector<Pool> pools_;
    VkDeviceSize total_{};
};

struct Buffer {
    VkBuffer handle{};
    VkDeviceSize size{};
    Allocation memory;

    template <class T>
    T* as(VkDeviceSize offset = 0) const { return reinterpret_cast<T*>(memory.mapped + offset); }
};

struct ImageDesc {
    VkFormat format{VK_FORMAT_R8G8B8A8_UNORM};
    std::uint32_t width{1}, height{1};
    std::uint32_t mips{1}, layers{1};
    VkSampleCountFlagBits samples{VK_SAMPLE_COUNT_1_BIT};
    VkImageUsageFlags usage{};
    bool cube{}, array{};
    VkFormat mutableFormat{VK_FORMAT_UNDEFINED};  // second view format, for example UNORM for writing into sRGB
    const char* name{""};
};

struct Image {
    VkImage handle{};
    VkImageView view{};  // full view
    ImageDesc desc;
    VkImageAspectFlags aspect{VK_IMAGE_ASPECT_COLOR_BIT};
    Allocation memory;
    std::vector<VkImageView> extraViews;  // separate levels and layers, released together with the image

    VkExtent2D extent() const { return {desc.width, desc.height}; }
};

// ---------------------------------------------------------------- barriers

// How an image is used: stage, access and layout in one value.
struct Use {
    VkPipelineStageFlags2 stage{};
    VkAccessFlags2 access{};
    VkImageLayout layout{};
};

namespace use {
inline constexpr Use kNone{VK_PIPELINE_STAGE_2_NONE, VK_ACCESS_2_NONE, VK_IMAGE_LAYOUT_UNDEFINED};
// The old contents are not needed, but the previous frame may still read the image: wait for all of its commands.
inline constexpr Use kDiscard{VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_MEMORY_WRITE_BIT, VK_IMAGE_LAYOUT_UNDEFINED};
inline constexpr Use kColorWrite{VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT, VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT | VK_ACCESS_2_COLOR_ATTACHMENT_READ_BIT,
                                 VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
inline constexpr Use kDepthWrite{VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
                                 VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT | VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT, VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL};
// Depth is tested and read by a shader at the same time.
inline constexpr Use kDepthRead{VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                                    VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                                VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT | VK_ACCESS_2_SHADER_SAMPLED_READ_BIT, VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL};
inline constexpr Use kSampled{VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_2_VERTEX_SHADER_BIT,
                              VK_ACCESS_2_SHADER_SAMPLED_READ_BIT, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
inline constexpr Use kStorage{VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_READ_BIT | VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT, VK_IMAGE_LAYOUT_GENERAL};
inline constexpr Use kCopySource{VK_PIPELINE_STAGE_2_ALL_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_READ_BIT, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL};
inline constexpr Use kCopyTarget{VK_PIPELINE_STAGE_2_ALL_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL};
// A freshly acquired image: the semaphore wait is tied to the same stage, so the transition happens strictly after the acquisition.
inline constexpr Use kAcquired{VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT, VK_ACCESS_2_NONE, VK_IMAGE_LAYOUT_UNDEFINED};
// The stage matches the mask of the present semaphore: the layout change is guaranteed to finish before it.
inline constexpr Use kPresent{VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_NONE, VK_IMAGE_LAYOUT_PRESENT_SRC_KHR};
}  // namespace use

struct ImageRange {
    std::uint32_t mip{0}, mips{VK_REMAINING_MIP_LEVELS}, layer{0}, layers{VK_REMAINING_ARRAY_LAYERS};
};

void barrier(VkCommandBuffer cmd, VkImage image, VkImageAspectFlags aspect, const Use& from, const Use& to, ImageRange range = {});
inline void barrier(VkCommandBuffer cmd, const Image& image, const Use& from, const Use& to, ImageRange range = {}) {
    barrier(cmd, image.handle, image.aspect, from, to, range);
}
void memoryBarrier(VkCommandBuffer cmd, VkPipelineStageFlags2 srcStage, VkAccessFlags2 srcAccess, VkPipelineStageFlags2 dstStage, VkAccessFlags2 dstAccess);

// ---------------------------------------------------------------- device

// Validation layer: off, standard checks, or the same with synchronization validation.
enum class Validation : std::uint8_t { Off, Core, Synchronization };

struct DeviceOptions {
    Validation validation{Validation::Off};
    int gpu{-1};                                         // number in the list of the loader, -1 chooses by itself
    RayTracingRequest rayTracing{RayTracingRequest::Off};
    std::string simulateMissing;                         // capability that is treated as absent
};

class Device {
public:
    Device(const platform::Window& window, const DeviceOptions& options);
    ~Device();
    Device(const Device&) = delete;
    Device& operator=(const Device&) = delete;

    VkInstance instance() const { return instance_; }
    VkPhysicalDevice gpu() const { return gpu_; }
    VkDevice handle() const { return device_; }
    VkSurfaceKHR surface() const { return surface_; }
    VkQueue queue() const { return queue_; }
    std::uint32_t queueFamily() const { return queueFamily_; }
    const VkPhysicalDeviceProperties& properties() const { return properties_; }
    bool timestampsSupported() const { return timestampBits_ > 0; }
    std::uint32_t timestampBits() const { return timestampBits_; }
    bool validationActive() const { return messenger_ != VK_NULL_HANDLE; }
    std::string driverText() const { return driverText_; }
    std::uint64_t luid() const { return luid_; }  // the number by which Windows knows the graphics card, 0 if unknown
    // Present only when ray tracing was requested, the driver passed every check and the device was created with the extensions.
    const RayTracingApi* rayTracing() const { return rayTracing_ ? &*rayTracing_ : nullptr; }
    // Why it is absent although it was requested.
    const std::string& rayTracingNote() const { return rayTracingNote_; }
    // The same checks without creating anything: whether a new device could use ray tracing.
    RtVerdict judgeRayTracing() const;
    const std::string& simulatedDefect() const { return simulatedDefect_; }
    VkSampleCountFlagBits supportedSamples(VkSampleCountFlagBits wanted) const;
    VkDeviceSize memoryInUse() const { return allocator_.totalAllocated(); }

    Buffer createBuffer(VkDeviceSize size, VkBufferUsageFlags usage, bool hostVisible, const char* name = "");
    Image createImage(const ImageDesc& desc);
    VkImageView createView(Image& image, VkImageViewType type, ImageRange range, VkFormat format = VK_FORMAT_UNDEFINED);
    VkSampler createSampler(const VkSamplerCreateInfo& info);
    VkDeviceAddress address(const Buffer& buffer) const;
    void destroy(Buffer& buffer);
    void destroy(Image& image);
    void waitIdle() const;

    // Upload commands: executed at once, the caller waits for completion.
    void immediate(const std::function<void(VkCommandBuffer)>& record);
    void upload(const Buffer& target, VkDeviceSize offset, std::span<const std::byte> data);
    // Uploads levels and layers; after the copy the image is ready for reading by a shader.
    struct ImageUpload {
        std::uint32_t mip{}, layer{};
        std::span<const std::byte> pixels;
    };
    void upload(const Image& target, std::span<const ImageUpload> parts, bool generateMips);
    void generateMips(VkCommandBuffer cmd, const Image& image, const Use& before) const;

private:
    void createInstance(Validation validation);
    void selectGpu(int preferred);
    void createLogicalDevice(const DeviceOptions& options);
    Buffer& staging(VkDeviceSize size);

    VkInstance instance_{};
    VkDebugUtilsMessengerEXT messenger_{};
    VkSurfaceKHR surface_{};
    VkPhysicalDevice gpu_{};
    VkPhysicalDeviceProperties properties_{};
    VkDevice device_{};
    VkQueue queue_{};
    std::uint32_t queueFamily_{};
    std::uint32_t timestampBits_{};
    std::string driverText_;
    std::uint64_t luid_{};
    std::optional<RayTracingApi> rayTracing_;
    std::string rayTracingNote_, simulatedDefect_;
    MemoryAllocator allocator_;
    VkCommandPool uploadPool_{};
    VkFence uploadFence_{};
    Buffer staging_;
    std::vector<VkSampler> samplers_;
};

std::uint32_t mipCount(std::uint32_t width, std::uint32_t height);

template <class T>
std::span<const std::byte> bytesOf(const std::vector<T>& v) { return std::as_bytes(std::span(v)); }

}  // namespace kromka::gfx
