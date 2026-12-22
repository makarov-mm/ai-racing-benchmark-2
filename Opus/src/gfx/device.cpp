#include "gfx/device.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cstring>
#include <format>
#include <limits>
#include <utility>

#include "core/log.hpp"

namespace kromka::gfx {

const char* resultName(VkResult result) {
    switch (result) {
        case VK_SUCCESS: return "VK_SUCCESS";
        case VK_NOT_READY: return "VK_NOT_READY";
        case VK_TIMEOUT: return "VK_TIMEOUT";
        case VK_SUBOPTIMAL_KHR: return "VK_SUBOPTIMAL_KHR";
        case VK_ERROR_OUT_OF_HOST_MEMORY: return "VK_ERROR_OUT_OF_HOST_MEMORY";
        case VK_ERROR_OUT_OF_DEVICE_MEMORY: return "VK_ERROR_OUT_OF_DEVICE_MEMORY";
        case VK_ERROR_INITIALIZATION_FAILED: return "VK_ERROR_INITIALIZATION_FAILED";
        case VK_ERROR_DEVICE_LOST: return "VK_ERROR_DEVICE_LOST";
        case VK_ERROR_LAYER_NOT_PRESENT: return "VK_ERROR_LAYER_NOT_PRESENT";
        case VK_ERROR_EXTENSION_NOT_PRESENT: return "VK_ERROR_EXTENSION_NOT_PRESENT";
        case VK_ERROR_FEATURE_NOT_PRESENT: return "VK_ERROR_FEATURE_NOT_PRESENT";
        case VK_ERROR_INCOMPATIBLE_DRIVER: return "VK_ERROR_INCOMPATIBLE_DRIVER";
        case VK_ERROR_SURFACE_LOST_KHR: return "VK_ERROR_SURFACE_LOST_KHR";
        case VK_ERROR_OUT_OF_DATE_KHR: return "VK_ERROR_OUT_OF_DATE_KHR";
        default: return "unknown Vulkan error";
    }
}

void check(VkResult result, const char* what) {
    if (result == VK_ERROR_DEVICE_LOST) throw DeviceLost(std::format("{}: the graphics device was lost", what));
    if (result < 0) throw GfxError(std::format("{}: {} ({})", what, resultName(result), int(result)));
}

std::uint32_t mipCount(std::uint32_t width, std::uint32_t height) { return std::uint32_t(std::bit_width(std::max(width, height))); }

// ---------------------------------------------------------------- memory

namespace {
constexpr VkDeviceSize kBlockSize = 64ull << 20;
constexpr std::uint32_t kDedicatedPool = std::numeric_limits<std::uint32_t>::max();
constexpr VkDeviceSize alignUp(VkDeviceSize v, VkDeviceSize a) { return (v + a - 1) / a * a; }
}  // namespace

void MemoryAllocator::init(VkPhysicalDevice gpu, VkDevice device) {
    device_ = device;
    vkGetPhysicalDeviceMemoryProperties(gpu, &properties_);
}

void MemoryAllocator::destroy() {
    for (Pool& pool : pools_)
        for (Block& block : pool.blocks) vkFreeMemory(device_, block.memory, nullptr);
    pools_.clear();
}

std::uint32_t MemoryAllocator::findType(std::uint32_t bits, VkMemoryPropertyFlags required) const {
    for (std::uint32_t i = 0; i < properties_.memoryTypeCount; ++i)
        if ((bits & (1u << i)) != 0 && (properties_.memoryTypes[i].propertyFlags & required) == required) return i;
    throw GfxError("No suitable GPU memory type");
}

std::pair<VkDeviceMemory, std::byte*> MemoryAllocator::allocateMemory(VkDeviceSize size, std::uint32_t type, Content content) {
    constexpr VkMemoryAllocateFlagsInfo addressed{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_FLAGS_INFO, nullptr, VK_MEMORY_ALLOCATE_DEVICE_ADDRESS_BIT, 0};
    VkMemoryAllocateInfo info{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO, content == Content::AddressedBuffer ? &addressed : nullptr};
    info.allocationSize = size;
    info.memoryTypeIndex = type;
    VkDeviceMemory memory{};
    check(vkAllocateMemory(device_, &info, nullptr, &memory), "Allocating video memory");
    void* mapped = nullptr;
    if ((properties_.memoryTypes[type].propertyFlags & VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT) != 0)
        check(vkMapMemory(device_, memory, 0, VK_WHOLE_SIZE, 0, &mapped), "Mapping video memory");
    total_ += size;
    return {memory, static_cast<std::byte*>(mapped)};
}

Allocation MemoryAllocator::allocate(const VkMemoryRequirements& requirements, VkMemoryPropertyFlags required, Content content, bool dedicated) {
    const std::uint32_t type = findType(requirements.memoryTypeBits, required);
    if (dedicated || requirements.size > kBlockSize / 2) {
        const auto [memory, mapped] = allocateMemory(requirements.size, type, content);
        return {memory, 0, requirements.size, mapped, kDedicatedPool, 0};
    }
    auto pool = std::ranges::find_if(pools_, [&](const Pool& p) { return p.type == type && p.content == content; });
    if (pool == pools_.end()) pool = pools_.insert(pools_.end(), Pool{type, content, {}});

    const auto take = [&](Block& block, std::size_t blockIndex) -> std::optional<Allocation> {
        for (std::size_t i = 0; i < block.freeRanges.size(); ++i) {
            Range& r = block.freeRanges[i];
            const VkDeviceSize offset = alignUp(r.offset, requirements.alignment), end = offset + requirements.size;
            if (end > r.offset + r.size) continue;
            const Range before{r.offset, offset - r.offset}, after{end, r.offset + r.size - end};
            block.freeRanges.erase(block.freeRanges.begin() + std::ptrdiff_t(i));
            if (after.size > 0) block.freeRanges.insert(block.freeRanges.begin() + std::ptrdiff_t(i), after);
            if (before.size > 0) block.freeRanges.insert(block.freeRanges.begin() + std::ptrdiff_t(i), before);
            return Allocation{block.memory, offset, requirements.size, block.mapped ? block.mapped + offset : nullptr, std::uint32_t(pool - pools_.begin()),
                              std::uint32_t(blockIndex)};
        }
        return std::nullopt;
    };
    for (std::size_t i = 0; i < pool->blocks.size(); ++i)
        if (const auto found = take(pool->blocks[i], i)) return *found;
    const auto [memory, mapped] = allocateMemory(kBlockSize, type, content);
    // The numbers of blocks are stored in the allocations: the place of a released block is used again.
    auto slot = std::ranges::find(pool->blocks, VkDeviceMemory{}, &Block::memory);
    if (slot == pool->blocks.end()) slot = pool->blocks.insert(slot, Block{});
    *slot = {memory, kBlockSize, mapped, {{0, kBlockSize}}};
    return *take(*slot, std::size_t(slot - pool->blocks.begin()));
}

void MemoryAllocator::free(const Allocation& a) {
    if (!a.memory) return;
    if (a.pool == kDedicatedPool) {
        vkFreeMemory(device_, a.memory, nullptr);
        total_ -= a.size;
        return;
    }
    Block& block = pools_[a.pool].blocks[a.block];
    std::vector<Range>& ranges = block.freeRanges;
    const auto next = std::ranges::lower_bound(ranges, a.offset, {}, &Range::offset);
    const auto it = ranges.insert(next, {a.offset, a.size});
    // Merging with neighbours keeps memory from fragmenting on every window resize.
    if (const auto after = it + 1; after != ranges.end() && it->offset + it->size == after->offset) {
        it->size += after->size;
        ranges.erase(after);
    }
    if (it != ranges.begin()) {
        const auto before = it - 1;
        if (before->offset + before->size == it->offset) {
            before->size += it->size;
            ranges.erase(it);
        }
    }
    // An empty block goes back to the driver: a reflection mode that was switched off leaves nothing behind.
    if (ranges.size() == 1 && ranges.front().size == block.size) {
        vkFreeMemory(device_, block.memory, nullptr);
        total_ -= block.size;
        block = {};
    }
}

// ---------------------------------------------------------------- barriers

void barrier(VkCommandBuffer cmd, VkImage image, VkImageAspectFlags aspect, const Use& from, const Use& to, ImageRange range) {
    VkImageMemoryBarrier2 b{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2};
    b.srcStageMask = from.stage;
    b.srcAccessMask = from.access;
    b.dstStageMask = to.stage;
    b.dstAccessMask = to.access;
    b.oldLayout = from.layout;
    b.newLayout = to.layout;
    b.srcQueueFamilyIndex = b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    b.image = image;
    b.subresourceRange = {aspect, range.mip, range.mips, range.layer, range.layers};
    VkDependencyInfo info{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
    info.imageMemoryBarrierCount = 1;
    info.pImageMemoryBarriers = &b;
    vkCmdPipelineBarrier2(cmd, &info);
}

void memoryBarrier(VkCommandBuffer cmd, VkPipelineStageFlags2 srcStage, VkAccessFlags2 srcAccess, VkPipelineStageFlags2 dstStage, VkAccessFlags2 dstAccess) {
    VkMemoryBarrier2 b{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2, nullptr, srcStage, srcAccess, dstStage, dstAccess};
    VkDependencyInfo info{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
    info.memoryBarrierCount = 1;
    info.pMemoryBarriers = &b;
    vkCmdPipelineBarrier2(cmd, &info);
}

// ---------------------------------------------------------------- instance and GPU selection

namespace {

constexpr const char* kValidationLayer = "VK_LAYER_KHRONOS_validation";

VKAPI_ATTR VkBool32 VKAPI_CALL onValidationMessage(VkDebugUtilsMessageSeverityFlagBitsEXT severity, VkDebugUtilsMessageTypeFlagsEXT,
                                                   const VkDebugUtilsMessengerCallbackDataEXT* data, void*) {
    if (severity >= VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT) log::error("Vulkan: {}", data->pMessage);
    else log::warning("Vulkan: {}", data->pMessage);
    platform::debugOutput(std::format("{}\n", data->pMessage));
    return VK_FALSE;
}

VkDebugUtilsMessengerCreateInfoEXT messengerInfo() {
    VkDebugUtilsMessengerCreateInfoEXT info{VK_STRUCTURE_TYPE_DEBUG_UTILS_MESSENGER_CREATE_INFO_EXT};
    info.messageSeverity = VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT | VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT;
    info.messageType = VK_DEBUG_UTILS_MESSAGE_TYPE_GENERAL_BIT_EXT | VK_DEBUG_UTILS_MESSAGE_TYPE_VALIDATION_BIT_EXT | VK_DEBUG_UTILS_MESSAGE_TYPE_PERFORMANCE_BIT_EXT;
    info.pfnUserCallback = &onValidationMessage;
    return info;
}

// Required features: listed once for both the check and the enabling.
struct Features {
    VkPhysicalDeviceFeatures2 core{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2};
    VkPhysicalDeviceVulkan12Features v12{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES};
    VkPhysicalDeviceVulkan13Features v13{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_3_FEATURES};

    void link() {
        core.pNext = &v12;
        v12.pNext = &v13;
    }
    std::array<VkBool32*, 11> required() {
        return {&core.features.samplerAnisotropy, &core.features.shaderClipDistance,   &core.features.depthClamp, &core.features.independentBlend,
                &core.features.multiDrawIndirect, &v12.descriptorBindingPartiallyBound, &v12.hostQueryReset,      &v13.dynamicRendering,
                &v13.synchronization2,            &v13.shaderDemoteToHelperInvocation, &core.features.shaderSampledImageArrayDynamicIndexing};
    }
};

struct Candidate {
    VkPhysicalDevice gpu{};
    VkPhysicalDeviceProperties properties{};
    std::uint32_t family{}, timestampBits{};
    int score{};
};

std::optional<Candidate> inspect(VkPhysicalDevice gpu, VkSurfaceKHR surface, std::string& reason) {
    Candidate c{gpu, {}, 0, 0, 0};
    vkGetPhysicalDeviceProperties(gpu, &c.properties);
    if (c.properties.apiVersion < VK_API_VERSION_1_3) {
        reason = "the driver does not support Vulkan 1.3";
        return std::nullopt;
    }
    Features features;
    features.link();
    vkGetPhysicalDeviceFeatures2(gpu, &features.core);
    if (!std::ranges::all_of(features.required(), [](const VkBool32* f) { return *f == VK_TRUE; })) {
        reason = "required features are missing";
        return std::nullopt;
    }
    std::uint32_t count = 0;
    vkEnumerateDeviceExtensionProperties(gpu, nullptr, &count, nullptr);
    std::vector<VkExtensionProperties> extensions(count);
    vkEnumerateDeviceExtensionProperties(gpu, nullptr, &count, extensions.data());
    if (std::ranges::none_of(extensions, [](const VkExtensionProperties& e) { return std::strcmp(e.extensionName, VK_KHR_SWAPCHAIN_EXTENSION_NAME) == 0; })) {
        reason = "no swapchain support";
        return std::nullopt;
    }
    vkGetPhysicalDeviceQueueFamilyProperties(gpu, &count, nullptr);
    std::vector<VkQueueFamilyProperties> families(count);
    vkGetPhysicalDeviceQueueFamilyProperties(gpu, &count, families.data());
    bool found = false;
    for (std::uint32_t i = 0; i < count && !found; ++i) {
        VkBool32 present = VK_FALSE;
        vkGetPhysicalDeviceSurfaceSupportKHR(gpu, i, surface, &present);
        constexpr VkQueueFlags wanted = VK_QUEUE_GRAPHICS_BIT | VK_QUEUE_COMPUTE_BIT;
        if ((families[i].queueFlags & wanted) == wanted && present == VK_TRUE) {
            c.family = i;
            c.timestampBits = families[i].timestampValidBits;
            found = true;
        }
    }
    if (!found) {
        reason = "no queue with graphics and window presentation";
        return std::nullopt;
    }
    c.score = c.properties.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU ? 1000 : c.properties.deviceType == VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU ? 100 : 1;
    return c;
}

}  // namespace

Device::Device(const platform::Window& window, const DeviceOptions& options) : simulatedDefect_(options.simulateMissing) {
    createInstance(options.validation);
    check(window.createSurface(instance_, &surface_), "Creating the window surface");
    selectGpu(options.gpu);
    createLogicalDevice(options);
}

void Device::createInstance(Validation level) {
    std::uint32_t version = VK_API_VERSION_1_0;
    vkEnumerateInstanceVersion(&version);
    if (version < VK_API_VERSION_1_3) throw GfxError("The Vulkan loader is older than version 1.3. Update the graphics driver.");

    std::uint32_t count = 0;
    vkEnumerateInstanceLayerProperties(&count, nullptr);
    std::vector<VkLayerProperties> layers(count);
    vkEnumerateInstanceLayerProperties(&count, layers.data());
    const bool layerFound = std::ranges::any_of(layers, [](const VkLayerProperties& l) { return std::strcmp(l.layerName, kValidationLayer) == 0; });
    if (level != Validation::Off && !layerFound) log::warning("Layer {} is not installed, Vulkan validation is off", kValidationLayer);
    const bool validation = level != Validation::Off && layerFound;
    bool synchronization = false;
    if (validation && level == Validation::Synchronization) {
        vkEnumerateInstanceExtensionProperties(kValidationLayer, &count, nullptr);
        std::vector<VkExtensionProperties> provided(count);
        vkEnumerateInstanceExtensionProperties(kValidationLayer, &count, provided.data());
        synchronization = std::ranges::any_of(provided, [](const VkExtensionProperties& e) { return std::strcmp(e.extensionName, VK_EXT_VALIDATION_FEATURES_EXTENSION_NAME) == 0; });
    }

    const auto surfaceExtensions = platform::Window::surfaceExtensions();
    std::vector<const char*> extensions(surfaceExtensions.begin(), surfaceExtensions.end());
    if (validation) extensions.push_back(VK_EXT_DEBUG_UTILS_EXTENSION_NAME);
    if (synchronization) extensions.push_back(VK_EXT_VALIDATION_FEATURES_EXTENSION_NAME);

    VkApplicationInfo app{VK_STRUCTURE_TYPE_APPLICATION_INFO};
    app.pApplicationName = "Kromka";
    app.applicationVersion = VK_MAKE_VERSION(1, 0, 0);
    app.apiVersion = VK_API_VERSION_1_3;
    VkInstanceCreateInfo info{VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO};
    info.pApplicationInfo = &app;
    info.enabledExtensionCount = std::uint32_t(extensions.size());
    info.ppEnabledExtensionNames = extensions.data();
    const VkDebugUtilsMessengerCreateInfoEXT debug = messengerInfo();
    constexpr VkValidationFeatureEnableEXT feature = VK_VALIDATION_FEATURE_ENABLE_SYNCHRONIZATION_VALIDATION_EXT;
    const VkValidationFeaturesEXT features{VK_STRUCTURE_TYPE_VALIDATION_FEATURES_EXT, &debug, 1, &feature, 0, nullptr};
    if (validation) {
        info.enabledLayerCount = 1;
        info.ppEnabledLayerNames = &kValidationLayer;
        info.pNext = synchronization ? static_cast<const void*>(&features) : &debug;
    }
    check(vkCreateInstance(&info, nullptr, &instance_), "Creating the Vulkan instance");
    if (validation) {
        const auto create = reinterpret_cast<PFN_vkCreateDebugUtilsMessengerEXT>(vkGetInstanceProcAddr(instance_, "vkCreateDebugUtilsMessengerEXT"));
        if (create) check(create(instance_, &debug, nullptr, &messenger_), "Connecting the validation messenger");
        log::info("Vulkan validation layer enabled{}", synchronization ? " with synchronization validation" : "");
    }
}

void Device::selectGpu(int preferred) {
    std::uint32_t count = 0;
    vkEnumeratePhysicalDevices(instance_, &count, nullptr);
    std::vector<VkPhysicalDevice> devices(count);
    vkEnumeratePhysicalDevices(instance_, &count, devices.data());
    std::optional<Candidate> best;
    std::string problems;
    for (std::uint32_t i = 0; i < count; ++i) {
        std::string reason;
        auto candidate = inspect(devices[i], surface_, reason);
        VkPhysicalDeviceProperties p{};
        vkGetPhysicalDeviceProperties(devices[i], &p);
        log::info("GPU {}: {}{}{}", i, p.deviceName, candidate ? "" : " - not suitable: ", reason);
        if (!candidate) {
            problems += std::format("\n{}: {}", p.deviceName, reason);
            continue;
        }
        if (int(i) == preferred) candidate->score += 100000;
        if (!best || candidate->score > best->score) best = candidate;
    }
    if (!best) throw GfxError("No graphics card with Vulkan 1.3 and window presentation was found." + problems);
    gpu_ = best->gpu;
    properties_ = best->properties;
    queueFamily_ = best->family;
    timestampBits_ = best->timestampBits;
    VkPhysicalDeviceIDProperties id{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ID_PROPERTIES};
    VkPhysicalDeviceDriverProperties driver{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_DRIVER_PROPERTIES, &id};
    VkPhysicalDeviceProperties2 p2{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2, &driver, {}};
    vkGetPhysicalDeviceProperties2(gpu_, &p2);
    if (id.deviceLUIDValid) std::memcpy(&luid_, id.deviceLUID, sizeof(luid_));
    driverText_ = std::format("{} {}", driver.driverName, driver.driverInfo);
    log::info("Selected graphics card {}, driver {}", properties_.deviceName, driverText_);
}

RtVerdict Device::judgeRayTracing() const {
    RtProbe probe = probeRayTracing(gpu_);
    if (!simulatedDefect_.empty()) applyDefect(probe, simulatedDefect_);
    return judge(probe);
}

void Device::createLogicalDevice(const DeviceOptions& options) {
    const float priority = 1.0f;
    VkDeviceQueueCreateInfo queueInfo{VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO};
    queueInfo.queueFamilyIndex = queueFamily_;
    queueInfo.queueCount = 1;
    queueInfo.pQueuePriorities = &priority;

    Features features;
    for (VkBool32* f : features.required()) *f = VK_TRUE;
    features.link();
    std::vector<const char*> extensions{VK_KHR_SWAPCHAIN_EXTENSION_NAME};
    VkDeviceCreateInfo info{VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO};
    info.pNext = &features.core;
    info.queueCreateInfoCount = 1;
    info.pQueueCreateInfos = &queueInfo;
    const auto create = [&] {
        info.enabledExtensionCount = std::uint32_t(extensions.size());
        info.ppEnabledExtensionNames = extensions.data();
        return vkCreateDevice(gpu_, &info, nullptr, &device_);
    };

    // The optional part is added to the same chain only after every check; the raster device does not depend on it.
    VkResult created = VK_ERROR_FEATURE_NOT_PRESENT;
    if (options.rayTracing != RayTracingRequest::Off) {
        RtProbe probe = probeRayTracing(gpu_);
        if (!simulatedDefect_.empty()) applyDefect(probe, simulatedDefect_);
        const bool procedures = std::exchange(probe.procedures, true);  // they can be looked up only after the device exists
        RtVerdict verdict = judge(probe);
        if (verdict.available) {
            RayTracingFeatures optional;
            optional.structures.accelerationStructure = optional.queries.rayQuery = VK_TRUE;
            features.v12.bufferDeviceAddress = VK_TRUE;
            info.pNext = optional.link(&features.core);
            extensions.insert(extensions.end(), kRayTracingExtensions.begin(), kRayTracingExtensions.end());
            created = create();
            if (created == VK_SUCCESS) {
                const RayTracingApi api = RayTracingApi::load(device_, probe.scratchAlignment);
                probe.procedures = procedures && api.complete();
                verdict = judge(probe);
                if (verdict.available) rayTracing_ = api;
            } else {
                verdict = {false, std::format("the driver refused the extensions ({})", resultName(created))};
                features.v12.bufferDeviceAddress = VK_FALSE;
                info.pNext = &features.core;
                extensions.resize(1);
            }
        }
        if (!rayTracing_) rayTracingNote_ = verdict.reason;
    }
    if (created != VK_SUCCESS) check(create(), "Creating the logical device");
    vkGetDeviceQueue(device_, queueFamily_, 0, &queue_);
    allocator_.init(gpu_, device_);

    VkCommandPoolCreateInfo pool{VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO};
    pool.flags = VK_COMMAND_POOL_CREATE_TRANSIENT_BIT;
    pool.queueFamilyIndex = queueFamily_;
    check(vkCreateCommandPool(device_, &pool, nullptr, &uploadPool_), "Creating the command pool");
    const VkFenceCreateInfo fence{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
    check(vkCreateFence(device_, &fence, nullptr, &uploadFence_), "Creating a fence");
}

Device::~Device() {
    if (device_) {
        vkDeviceWaitIdle(device_);
        destroy(staging_);
        for (const VkSampler s : samplers_) vkDestroySampler(device_, s, nullptr);
        vkDestroyFence(device_, uploadFence_, nullptr);
        vkDestroyCommandPool(device_, uploadPool_, nullptr);
        allocator_.destroy();
        vkDestroyDevice(device_, nullptr);
    }
    if (surface_) vkDestroySurfaceKHR(instance_, surface_, nullptr);
    if (messenger_) {
        const auto destroyMessenger = reinterpret_cast<PFN_vkDestroyDebugUtilsMessengerEXT>(vkGetInstanceProcAddr(instance_, "vkDestroyDebugUtilsMessengerEXT"));
        if (destroyMessenger) destroyMessenger(instance_, messenger_, nullptr);
    }
    if (instance_) vkDestroyInstance(instance_, nullptr);
}

void Device::waitIdle() const { vkDeviceWaitIdle(device_); }

VkSampleCountFlagBits Device::supportedSamples(VkSampleCountFlagBits wanted) const {
    const VkSampleCountFlags supported = properties_.limits.framebufferColorSampleCounts & properties_.limits.framebufferDepthSampleCounts;
    for (std::uint32_t s = wanted; s > 1; s >>= 1)
        if ((supported & s) != 0) return VkSampleCountFlagBits(s);
    return VK_SAMPLE_COUNT_1_BIT;
}

// ---------------------------------------------------------------- resources

Buffer Device::createBuffer(VkDeviceSize size, VkBufferUsageFlags usage, bool hostVisible, const char* name) {
    VkBufferCreateInfo info{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    info.size = std::max<VkDeviceSize>(size, 16);
    info.usage = usage | VK_BUFFER_USAGE_TRANSFER_DST_BIT;
    Buffer b;
    b.size = info.size;
    check(vkCreateBuffer(device_, &info, nullptr, &b.handle), name);
    VkMemoryRequirements requirements{};
    vkGetBufferMemoryRequirements(device_, b.handle, &requirements);
    const VkMemoryPropertyFlags required = hostVisible ? VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT : VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT;
    const bool addressed = (usage & VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT) != 0;
    b.memory = allocator_.allocate(requirements, required, addressed ? MemoryAllocator::Content::AddressedBuffer : MemoryAllocator::Content::Buffer, false);
    check(vkBindBufferMemory(device_, b.handle, b.memory.memory, b.memory.offset), name);
    return b;
}

namespace {
bool isDepth(VkFormat format) { return format == VK_FORMAT_D32_SFLOAT || format == VK_FORMAT_D16_UNORM; }
}  // namespace

Image Device::createImage(const ImageDesc& desc) {
    Image image;
    image.desc = desc;
    image.aspect = isDepth(desc.format) ? VK_IMAGE_ASPECT_DEPTH_BIT : VK_IMAGE_ASPECT_COLOR_BIT;
    VkImageCreateInfo info{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
    info.imageType = VK_IMAGE_TYPE_2D;
    info.format = desc.format;
    info.extent = {desc.width, desc.height, 1};
    info.mipLevels = desc.mips;
    info.arrayLayers = desc.layers;
    info.samples = desc.samples;
    info.usage = desc.usage;
    if (desc.cube) info.flags |= VK_IMAGE_CREATE_CUBE_COMPATIBLE_BIT;
    const std::array formats{desc.format, desc.mutableFormat};
    VkImageFormatListCreateInfo list{VK_STRUCTURE_TYPE_IMAGE_FORMAT_LIST_CREATE_INFO, nullptr, 2, formats.data()};
    if (desc.mutableFormat != VK_FORMAT_UNDEFINED) {
        info.flags |= VK_IMAGE_CREATE_MUTABLE_FORMAT_BIT | VK_IMAGE_CREATE_EXTENDED_USAGE_BIT;
        info.pNext = &list;
    }
    check(vkCreateImage(device_, &info, nullptr, &image.handle), desc.name);
    VkMemoryRequirements requirements{};
    vkGetImageMemoryRequirements(device_, image.handle, &requirements);
    const bool target = (desc.usage & (VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT)) != 0;
    image.memory = allocator_.allocate(requirements, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, MemoryAllocator::Content::Image, target && requirements.size > (8u << 20));
    check(vkBindImageMemory(device_, image.handle, image.memory.memory, image.memory.offset), desc.name);

    const VkImageViewType type = desc.cube ? VK_IMAGE_VIEW_TYPE_CUBE : (desc.layers > 1 || desc.array) ? VK_IMAGE_VIEW_TYPE_2D_ARRAY : VK_IMAGE_VIEW_TYPE_2D;
    image.view = createView(image, type, {});
    image.extraViews.clear();
    return image;
}

VkImageView Device::createView(Image& image, VkImageViewType type, ImageRange range, VkFormat format) {
    VkImageViewCreateInfo info{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
    info.image = image.handle;
    info.viewType = type;
    info.format = format == VK_FORMAT_UNDEFINED ? image.desc.format : format;
    info.subresourceRange = {image.aspect, range.mip, range.mips, range.layer, range.layers};
    // An sRGB view must not be writable from a shader: restrict it to reading.
    VkImageViewUsageCreateInfo usage{VK_STRUCTURE_TYPE_IMAGE_VIEW_USAGE_CREATE_INFO, nullptr, image.desc.usage & ~VkImageUsageFlags(VK_IMAGE_USAGE_STORAGE_BIT)};
    if (image.desc.mutableFormat != VK_FORMAT_UNDEFINED && info.format == image.desc.format) info.pNext = &usage;
    VkImageView view{};
    check(vkCreateImageView(device_, &info, nullptr, &view), image.desc.name);
    image.extraViews.push_back(view);
    return view;
}

VkSampler Device::createSampler(const VkSamplerCreateInfo& info) {
    VkSampler sampler{};
    check(vkCreateSampler(device_, &info, nullptr, &sampler), "Creating a sampler");
    samplers_.push_back(sampler);
    return sampler;
}

VkDeviceAddress Device::address(const Buffer& buffer) const {
    const VkBufferDeviceAddressInfo info{VK_STRUCTURE_TYPE_BUFFER_DEVICE_ADDRESS_INFO, nullptr, buffer.handle};
    return vkGetBufferDeviceAddress(device_, &info);
}

void Device::destroy(Buffer& buffer) {
    if (buffer.handle) vkDestroyBuffer(device_, buffer.handle, nullptr);
    allocator_.free(buffer.memory);
    buffer = {};
}

void Device::destroy(Image& image) {
    for (const VkImageView view : image.extraViews) vkDestroyImageView(device_, view, nullptr);
    if (image.view) vkDestroyImageView(device_, image.view, nullptr);
    if (image.handle) vkDestroyImage(device_, image.handle, nullptr);
    allocator_.free(image.memory);
    image = {};
}

// ---------------------------------------------------------------- uploads

void Device::immediate(const std::function<void(VkCommandBuffer)>& record) {
    VkCommandBufferAllocateInfo allocate{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
    allocate.commandPool = uploadPool_;
    allocate.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    allocate.commandBufferCount = 1;
    VkCommandBuffer cmd{};
    check(vkAllocateCommandBuffers(device_, &allocate, &cmd), "Upload command buffer");
    VkCommandBufferBeginInfo begin{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
    begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    check(vkBeginCommandBuffer(cmd, &begin), "Beginning command recording");
    record(cmd);
    check(vkEndCommandBuffer(cmd), "Ending command recording");
    VkCommandBufferSubmitInfo commands{VK_STRUCTURE_TYPE_COMMAND_BUFFER_SUBMIT_INFO};
    commands.commandBuffer = cmd;
    VkSubmitInfo2 submit{VK_STRUCTURE_TYPE_SUBMIT_INFO_2};
    submit.commandBufferInfoCount = 1;
    submit.pCommandBufferInfos = &commands;
    check(vkQueueSubmit2(queue_, 1, &submit, uploadFence_), "Submitting upload commands");
    check(vkWaitForFences(device_, 1, &uploadFence_, VK_TRUE, UINT64_MAX), "Waiting for the upload");
    check(vkResetFences(device_, 1, &uploadFence_), "Resetting a fence");
    vkFreeCommandBuffers(device_, uploadPool_, 1, &cmd);
}

Buffer& Device::staging(VkDeviceSize size) {
    if (staging_.size < size) {
        destroy(staging_);
        staging_ = createBuffer(std::max<VkDeviceSize>(size, 32u << 20), VK_BUFFER_USAGE_TRANSFER_SRC_BIT, true, "Staging buffer");
    }
    return staging_;
}

void Device::upload(const Buffer& target, VkDeviceSize offset, std::span<const std::byte> data) {
    if (data.empty()) return;
    const Buffer& source = staging(data.size());
    std::memcpy(source.memory.mapped, data.data(), data.size());
    immediate([&](VkCommandBuffer cmd) {
        const VkBufferCopy region{0, offset, data.size()};
        vkCmdCopyBuffer(cmd, source.handle, target.handle, 1, &region);
        memoryBarrier(cmd, VK_PIPELINE_STAGE_2_ALL_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_MEMORY_READ_BIT);
    });
}

void Device::upload(const Image& target, std::span<const ImageUpload> parts, bool withMips) {
    VkDeviceSize total = 0;
    for (const ImageUpload& p : parts) total += alignUp(p.pixels.size(), 16);
    const Buffer& source = staging(total);
    std::vector<VkBufferImageCopy> regions;
    VkDeviceSize offset = 0;
    for (const ImageUpload& p : parts) {
        std::memcpy(source.memory.mapped + offset, p.pixels.data(), p.pixels.size());
        VkBufferImageCopy region{};
        region.bufferOffset = offset;
        region.imageSubresource = {target.aspect, p.mip, p.layer, 1};
        region.imageExtent = {std::max(target.desc.width >> p.mip, 1u), std::max(target.desc.height >> p.mip, 1u), 1};
        regions.push_back(region);
        offset += alignUp(p.pixels.size(), 16);
    }
    immediate([&](VkCommandBuffer cmd) {
        barrier(cmd, target, use::kNone, use::kCopyTarget);
        vkCmdCopyBufferToImage(cmd, source.handle, target.handle, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, std::uint32_t(regions.size()), regions.data());
        if (withMips) generateMips(cmd, target, use::kCopyTarget);
        else barrier(cmd, target, use::kCopyTarget, use::kSampled);
    });
}

void Device::generateMips(VkCommandBuffer cmd, const Image& image, const Use& before) const {
    for (std::uint32_t mip = 1; mip < image.desc.mips; ++mip) {
        barrier(cmd, image, mip == 1 ? before : use::kCopyTarget, use::kCopySource, {mip - 1, 1});
        barrier(cmd, image, use::kDiscard, use::kCopyTarget, {mip, 1});
        VkImageBlit2 region{VK_STRUCTURE_TYPE_IMAGE_BLIT_2};
        region.srcSubresource = {image.aspect, mip - 1, 0, image.desc.layers};
        region.srcOffsets[1] = {std::int32_t(std::max(image.desc.width >> (mip - 1), 1u)), std::int32_t(std::max(image.desc.height >> (mip - 1), 1u)), 1};
        region.dstSubresource = {image.aspect, mip, 0, image.desc.layers};
        region.dstOffsets[1] = {std::int32_t(std::max(image.desc.width >> mip, 1u)), std::int32_t(std::max(image.desc.height >> mip, 1u)), 1};
        VkBlitImageInfo2 blit{VK_STRUCTURE_TYPE_BLIT_IMAGE_INFO_2};
        blit.srcImage = blit.dstImage = image.handle;
        blit.srcImageLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
        blit.dstImageLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
        blit.regionCount = 1;
        blit.pRegions = &region;
        blit.filter = VK_FILTER_LINEAR;
        vkCmdBlitImage2(cmd, &blit);
        barrier(cmd, image, use::kCopySource, use::kSampled, {mip - 1, 1});
    }
    barrier(cmd, image, image.desc.mips > 1 ? use::kCopyTarget : before, use::kSampled, {image.desc.mips - 1, 1});
}

}  // namespace kromka::gfx
