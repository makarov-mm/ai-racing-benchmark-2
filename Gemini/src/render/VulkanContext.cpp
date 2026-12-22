#include "render/VulkanContext.h"
#include <cstdio>
#include <cstring>
#include <algorithm>
#include <atomic>
#include <fstream>

namespace cv {

namespace {

std::atomic<uint32_t> g_valWarnings{0};
std::atomic<uint32_t> g_valErrors{0};

VKAPI_ATTR VkBool32 VKAPI_CALL vulkanDebugCallback(
    VkDebugUtilsMessageSeverityFlagBitsEXT severity,
    VkDebugUtilsMessageTypeFlagsEXT /*type*/,
    const VkDebugUtilsMessengerCallbackDataEXT* callbackData,
    void* /*userData*/)
{
    if (severity >= VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT) {
        g_valErrors.fetch_add(1, std::memory_order_relaxed);
    } else if (severity >= VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT) {
        g_valWarnings.fetch_add(1, std::memory_order_relaxed);
    }
    if (severity >= VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT && callbackData && callbackData->pMessage) {
        std::ofstream vlog("vulkan_validation_log.txt", std::ios::app);
        if (vlog.is_open()) {
            vlog << "[VULKAN VALIDATION] " << callbackData->pMessage << "\n";
        }
        OutputDebugStringA("[VULKAN VALIDATION] ");
        OutputDebugStringA(callbackData->pMessage);
        OutputDebugStringA("\n");
    }
    return VK_FALSE;
}

} // namespace

VulkanContext::~VulkanContext() {
    shutdown();
}

uint32_t VulkanContext::validationWarningCount() const {
    return g_valWarnings.load(std::memory_order_relaxed);
}

uint32_t VulkanContext::validationErrorCount() const {
    return g_valErrors.load(std::memory_order_relaxed);
}

std::string VulkanContext::driverVersionString() const {
    char buf[64];
    if (vendorId_ == 0x10DEu) { // NVIDIA driver packing: 10.8.8.6
        uint32_t major = (driverVersionRaw_ >> 22u) & 0x3FFu;
        uint32_t minor = (driverVersionRaw_ >> 14u) & 0xFFu;
        uint32_t sub   = (driverVersionRaw_ >> 6u)  & 0xFFu;
        std::snprintf(buf, sizeof(buf), "%u.%02u.%u", major, minor, sub);
    } else {
        std::snprintf(buf, sizeof(buf), "%u.%u.%u",
                      VK_API_VERSION_MAJOR(driverVersionRaw_),
                      VK_API_VERSION_MINOR(driverVersionRaw_),
                      VK_API_VERSION_PATCH(driverVersionRaw_));
    }
    return buf;
}

const char* VulkanContext::presentModeName() const {
    switch (presentMode_) {
        case VK_PRESENT_MODE_IMMEDIATE_KHR:   return "VK_PRESENT_MODE_IMMEDIATE_KHR";
        case VK_PRESENT_MODE_MAILBOX_KHR:     return "VK_PRESENT_MODE_MAILBOX_KHR";
        case VK_PRESENT_MODE_FIFO_KHR:        return "VK_PRESENT_MODE_FIFO_KHR";
        case VK_PRESENT_MODE_FIFO_RELAXED_KHR:return "VK_PRESENT_MODE_FIFO_RELAXED_KHR";
        default:                              return "VK_PRESENT_MODE_OTHER";
    }
}

bool VulkanContext::createInstance() {
    g_valWarnings.store(0, std::memory_order_relaxed);
    g_valErrors.store(0, std::memory_order_relaxed);

    VkApplicationInfo appInfo{};
    appInfo.sType              = VK_STRUCTURE_TYPE_APPLICATION_INFO;
    appInfo.pApplicationName   = "Costa Veloce";
    appInfo.applicationVersion = VK_MAKE_API_VERSION(0, 2, 0, 0);
    appInfo.pEngineName        = "CostaVeloceNative";
    appInfo.engineVersion      = VK_MAKE_API_VERSION(0, 2, 0, 0);
    appInfo.apiVersion         = VK_API_VERSION_1_3;

    std::vector<const char*> extensions = {
        VK_KHR_SURFACE_EXTENSION_NAME,
        VK_KHR_WIN32_SURFACE_EXTENSION_NAME
    };
    std::vector<const char*> layers;

#ifdef _DEBUG
    uint32_t layerCount = 0;
    vkEnumerateInstanceLayerProperties(&layerCount, nullptr);
    std::vector<VkLayerProperties> availLayers(layerCount);
    vkEnumerateInstanceLayerProperties(&layerCount, availLayers.data());

    bool hasValidation = false;
    for (const auto& lp : availLayers) {
        if (std::strcmp(lp.layerName, "VK_LAYER_KHRONOS_validation") == 0) {
            hasValidation = true;
            break;
        }
    }

    uint32_t extCount = 0;
    vkEnumerateInstanceExtensionProperties(nullptr, &extCount, nullptr);
    std::vector<VkExtensionProperties> availExts(extCount);
    vkEnumerateInstanceExtensionProperties(nullptr, &extCount, availExts.data());

    bool hasDebugUtils = false;
    for (const auto& ep : availExts) {
        if (std::strcmp(ep.extensionName, VK_EXT_DEBUG_UTILS_EXTENSION_NAME) == 0) {
            hasDebugUtils = true;
            break;
        }
    }

    if (hasValidation && hasDebugUtils) {
        layers.push_back("VK_LAYER_KHRONOS_validation");
        extensions.push_back(VK_EXT_DEBUG_UTILS_EXTENSION_NAME);
        validationEnabled_ = true;
    }
#endif

    VkDebugUtilsMessengerCreateInfoEXT dbgInfo{};
    dbgInfo.sType = VK_STRUCTURE_TYPE_DEBUG_UTILS_MESSENGER_CREATE_INFO_EXT;
    dbgInfo.messageSeverity = VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT |
                              VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT;
    dbgInfo.messageType     = VK_DEBUG_UTILS_MESSAGE_TYPE_GENERAL_BIT_EXT |
                              VK_DEBUG_UTILS_MESSAGE_TYPE_VALIDATION_BIT_EXT |
                              VK_DEBUG_UTILS_MESSAGE_TYPE_PERFORMANCE_BIT_EXT;
    dbgInfo.pfnUserCallback = vulkanDebugCallback;

    VkInstanceCreateInfo createInfo{};
    createInfo.sType                   = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO;
    createInfo.pApplicationInfo        = &appInfo;
    createInfo.enabledExtensionCount   = static_cast<uint32_t>(extensions.size());
    createInfo.ppEnabledExtensionNames = extensions.data();
    createInfo.enabledLayerCount       = static_cast<uint32_t>(layers.size());
    createInfo.ppEnabledLayerNames     = layers.empty() ? nullptr : layers.data();
    if (validationEnabled_) {
        createInfo.pNext = &dbgInfo;
    }

    if (vkCreateInstance(&createInfo, nullptr, &instance_) != VK_SUCCESS) {
        return false;
    }

    if (validationEnabled_) {
        auto createMessenger = reinterpret_cast<PFN_vkCreateDebugUtilsMessengerEXT>(
            vkGetInstanceProcAddr(instance_, "vkCreateDebugUtilsMessengerEXT"));
        if (createMessenger) {
            createMessenger(instance_, &dbgInfo, nullptr, &debugMessenger_);
        }
    }
    return true;
}

bool VulkanContext::selectPhysicalDeviceAndQueue() {
    uint32_t deviceCount = 0;
    vkEnumeratePhysicalDevices(instance_, &deviceCount, nullptr);
    if (deviceCount == 0) return false;

    std::vector<VkPhysicalDevice> devices(deviceCount);
    vkEnumeratePhysicalDevices(instance_, &deviceCount, devices.data());

    int bestScore = -1;
    VkPhysicalDevice bestDevice = VK_NULL_HANDLE;
    uint32_t bestQueueFamily = 0;
    bool bestHasTimestamp = false;

    for (VkPhysicalDevice dev : devices) {
        VkPhysicalDeviceProperties props{};
        vkGetPhysicalDeviceProperties(dev, &props);
        if (props.apiVersion < VK_API_VERSION_1_3) continue;

        uint32_t extCount = 0;
        vkEnumerateDeviceExtensionProperties(dev, nullptr, &extCount, nullptr);
        std::vector<VkExtensionProperties> exts(extCount);
        vkEnumerateDeviceExtensionProperties(dev, nullptr, &extCount, exts.data());
        bool hasSwapchain = false;
        for (const auto& e : exts) {
            if (std::strcmp(e.extensionName, VK_KHR_SWAPCHAIN_EXTENSION_NAME) == 0) {
                hasSwapchain = true;
                break;
            }
        }
        if (!hasSwapchain) continue;

        VkPhysicalDeviceVulkan13Features feat13{};
        feat13.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_3_FEATURES;
        VkPhysicalDeviceFeatures2 feat2{};
        feat2.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2;
        feat2.pNext = &feat13;
        vkGetPhysicalDeviceFeatures2(dev, &feat2);

        if (!feat13.dynamicRendering || !feat13.synchronization2 || !feat2.features.shaderClipDistance) {
            continue;
        }

        uint32_t qCount = 0;
        vkGetPhysicalDeviceQueueFamilyProperties(dev, &qCount, nullptr);
        std::vector<VkQueueFamilyProperties> qProps(qCount);
        vkGetPhysicalDeviceQueueFamilyProperties(dev, &qCount, qProps.data());

        int foundQueue = -1;
        bool qTimestamps = false;
        for (uint32_t q = 0; q < qCount; ++q) {
            VkBool32 presentSupport = VK_FALSE;
            vkGetPhysicalDeviceSurfaceSupportKHR(dev, q, surface_, &presentSupport);
            const VkQueueFlags req = VK_QUEUE_GRAPHICS_BIT | VK_QUEUE_COMPUTE_BIT;
            if ((qProps[q].queueFlags & req) == req && presentSupport == VK_TRUE) {
                foundQueue  = static_cast<int>(q);
                qTimestamps = (qProps[q].timestampValidBits >= 36);
                break;
            }
        }
        if (foundQueue < 0) continue;

        int score = 100;
        if (props.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU) {
            score += 10000;
        } else if (props.deviceType == VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU) {
            score += 1000;
        }
        score += static_cast<int>(props.limits.maxImageDimension2D / 1024);

        if (score > bestScore) {
            bestScore        = score;
            bestDevice       = dev;
            bestQueueFamily  = static_cast<uint32_t>(foundQueue);
            bestHasTimestamp = qTimestamps;
        }
    }

    if (bestDevice == VK_NULL_HANDLE) return false;

    physicalDevice_      = bestDevice;
    graphicsQueueFamily_ = bestQueueFamily;

    VkPhysicalDeviceDepthStencilResolveProperties depthResolveProps{};
    depthResolveProps.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_DEPTH_STENCIL_RESOLVE_PROPERTIES;

    VkPhysicalDeviceProperties2 props2{};
    props2.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2;
    props2.pNext = &depthResolveProps;
    vkGetPhysicalDeviceProperties2(physicalDevice_, &props2);

    gpuName_            = props2.properties.deviceName;
    vendorId_           = props2.properties.vendorID;
    driverVersionRaw_   = props2.properties.driverVersion;
    maxAnisotropy_      = std::min(16.0f, props2.properties.limits.maxSamplerAnisotropy);
    minUboAlignment_    = static_cast<uint32_t>(std::max<VkDeviceSize>(64, props2.properties.limits.minUniformBufferOffsetAlignment));
    supportsTimestamps_ = bestHasTimestamp && (props2.properties.limits.timestampComputeAndGraphics == VK_TRUE);
    timestampPeriodNs_  = props2.properties.limits.timestampPeriod;

    VkPhysicalDeviceMemoryProperties memProps{};
    vkGetPhysicalDeviceMemoryProperties(physicalDevice_, &memProps);
    uint64_t totalLocalBytes = 0;
    for (uint32_t h = 0; h < memProps.memoryHeapCount; ++h) {
        if (memProps.memoryHeaps[h].flags & VK_MEMORY_HEAP_DEVICE_LOCAL_BIT) {
            totalLocalBytes += memProps.memoryHeaps[h].size;
        }
    }
    deviceLocalVramMB_ = totalLocalBytes / (1024ULL * 1024ULL);

    VkSampleCountFlags counts = props2.properties.limits.framebufferColorSampleCounts &
                                props2.properties.limits.framebufferDepthSampleCounts;
    if ((counts & VK_SAMPLE_COUNT_4_BIT) && (depthResolveProps.supportedDepthResolveModes & VK_RESOLVE_MODE_SAMPLE_ZERO_BIT)) {
        msaaSamples_      = VK_SAMPLE_COUNT_4_BIT;
        depthResolveMode_ = VK_RESOLVE_MODE_SAMPLE_ZERO_BIT;
    } else if ((counts & VK_SAMPLE_COUNT_4_BIT) && (depthResolveProps.supportedDepthResolveModes & VK_RESOLVE_MODE_MIN_BIT)) {
        msaaSamples_      = VK_SAMPLE_COUNT_4_BIT;
        depthResolveMode_ = VK_RESOLVE_MODE_MIN_BIT;
    } else {
        msaaSamples_      = VK_SAMPLE_COUNT_1_BIT;
        depthResolveMode_ = VK_RESOLVE_MODE_NONE;
    }

    return true;
}

bool VulkanContext::createLogicalDevice(RtMode rtRequest, bool simulateMissingRt) {
    startupRtRequest_ = rtRequest;
    rtDeviceReady_    = false;
    bdaEnabled_       = false;
    rtProcs_          = RtDispatchTable{};
    rtFallbackReason_.clear();

    float queuePriority = 1.0f;
    VkDeviceQueueCreateInfo queueInfo{};
    queueInfo.sType            = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
    queueInfo.queueFamilyIndex = graphicsQueueFamily_;
    queueInfo.queueCount       = 1;
    queueInfo.pQueuePriorities = &queuePriority;

    VkPhysicalDeviceFeatures availFeat{};
    vkGetPhysicalDeviceFeatures(physicalDevice_, &availFeat);

    std::vector<const char*> enabledExts = { VK_KHR_SWAPCHAIN_EXTENSION_NAME };

    // Optional KHR Ray Tracing Capability Check (STRICTLY SKIPPED when rtRequest == RtMode::Off!)
    bool wantEnableRtOnDevice = false;
    if (rtRequest == RtMode::Off) {
        rtFallbackReason_ = "Forced off at launch (--rt off)";
    } else if (simulateMissingRt) {
        rtFallbackReason_ = "Simulated missing RT capabilities (--simulate-no-rt)";
    } else if (deviceLocalVramMB_ < 1024ULL) {
        rtFallbackReason_ = "Insufficient device-local VRAM (< 1024 MB)";
    } else {
        uint32_t extCount = 0;
        vkEnumerateDeviceExtensionProperties(physicalDevice_, nullptr, &extCount, nullptr);
        std::vector<VkExtensionProperties> exts(extCount);
        vkEnumerateDeviceExtensionProperties(physicalDevice_, nullptr, &extCount, exts.data());

        auto hasExt = [&](const char* name) {
            for (const auto& e : exts) {
                if (std::strcmp(e.extensionName, name) == 0) return true;
            }
            return false;
        };

        bool hasAs       = hasExt(VK_KHR_ACCELERATION_STRUCTURE_EXTENSION_NAME);
        bool hasRayQuery = hasExt(VK_KHR_RAY_QUERY_EXTENSION_NAME);
        bool hasDeferred = hasExt(VK_KHR_DEFERRED_HOST_OPERATIONS_EXTENSION_NAME);

        if (!hasAs || !hasRayQuery || !hasDeferred) {
            rtFallbackReason_ = "GPU lacks VK_KHR_acceleration_structure / VK_KHR_ray_query";
        } else {
            // Query actual feature bits & AS limits
            VkPhysicalDeviceRayQueryFeaturesKHR rqQuery{};
            rqQuery.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_RAY_QUERY_FEATURES_KHR;

            VkPhysicalDeviceAccelerationStructureFeaturesKHR asQuery{};
            asQuery.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ACCELERATION_STRUCTURE_FEATURES_KHR;
            asQuery.pNext = &rqQuery;

            VkPhysicalDeviceVulkan12Features v12Query{};
            v12Query.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES;
            v12Query.pNext = &asQuery;

            VkPhysicalDeviceFeatures2 f2Query{};
            f2Query.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2;
            f2Query.pNext = &v12Query;
            vkGetPhysicalDeviceFeatures2(physicalDevice_, &f2Query);

            VkPhysicalDeviceAccelerationStructurePropertiesKHR asProps{};
            asProps.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ACCELERATION_STRUCTURE_PROPERTIES_KHR;
            VkPhysicalDeviceProperties2 p2Query{};
            p2Query.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2;
            p2Query.pNext = &asProps;
            vkGetPhysicalDeviceProperties2(physicalDevice_, &p2Query);

            if (!v12Query.bufferDeviceAddress) {
                rtFallbackReason_ = "bufferDeviceAddress feature unsupported";
            } else if (!asQuery.accelerationStructure || !rqQuery.rayQuery) {
                rtFallbackReason_ = "accelerationStructure or rayQuery feature bit disabled";
            } else if (asProps.maxInstanceCount < 2048 || asProps.maxPrimitiveCount < 250000) {
                rtFallbackReason_ = "Acceleration structure instance/primitive limits too low";
            } else {
                minAsScratchAlign_   = std::max<uint32_t>(256u, asProps.minAccelerationStructureScratchOffsetAlignment);
                wantEnableRtOnDevice = true;
            }
        }
    }

    auto tryCreateDevice = [&](bool withRtChain) -> bool {
        std::vector<const char*> devExts = enabledExts;
        if (withRtChain) {
            devExts.push_back(VK_KHR_ACCELERATION_STRUCTURE_EXTENSION_NAME);
            devExts.push_back(VK_KHR_RAY_QUERY_EXTENSION_NAME);
            devExts.push_back(VK_KHR_DEFERRED_HOST_OPERATIONS_EXTENSION_NAME);
        }

        VkPhysicalDeviceRayQueryFeaturesKHR rqEnable{};
        rqEnable.sType    = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_RAY_QUERY_FEATURES_KHR;
        rqEnable.rayQuery = VK_TRUE;

        VkPhysicalDeviceAccelerationStructureFeaturesKHR asEnable{};
        asEnable.sType                 = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ACCELERATION_STRUCTURE_FEATURES_KHR;
        asEnable.pNext                 = &rqEnable;
        asEnable.accelerationStructure = VK_TRUE;

        VkPhysicalDeviceVulkan12Features feat12{};
        feat12.sType               = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES;
        feat12.pNext               = &asEnable;
        feat12.bufferDeviceAddress = VK_TRUE;

        VkPhysicalDeviceVulkan13Features feat13{};
        feat13.sType                          = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_3_FEATURES;
        feat13.pNext                          = withRtChain ? static_cast<void*>(&feat12) : nullptr;
        feat13.dynamicRendering               = VK_TRUE;
        feat13.synchronization2               = VK_TRUE;
        feat13.shaderDemoteToHelperInvocation = VK_TRUE;

        VkPhysicalDeviceFeatures2 feat2{};
        feat2.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2;
        feat2.pNext = &feat13;
        feat2.features.samplerAnisotropy  = availFeat.samplerAnisotropy;
        feat2.features.shaderClipDistance = VK_TRUE;
        feat2.features.depthBiasClamp     = availFeat.depthBiasClamp;
        feat2.features.imageCubeArray     = availFeat.imageCubeArray;
        feat2.features.independentBlend   = availFeat.independentBlend;

        VkDeviceCreateInfo devInfo{};
        devInfo.sType                   = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO;
        devInfo.pNext                   = &feat2;
        devInfo.queueCreateInfoCount    = 1;
        devInfo.pQueueCreateInfos       = &queueInfo;
        devInfo.enabledExtensionCount   = static_cast<uint32_t>(devExts.size());
        devInfo.ppEnabledExtensionNames = devExts.data();

        return vkCreateDevice(physicalDevice_, &devInfo, nullptr, &device_) == VK_SUCCESS;
    };

    if (wantEnableRtOnDevice) {
        if (tryCreateDevice(true)) {
            rtProcs_.createAccelerationStructure = reinterpret_cast<PFN_vkCreateAccelerationStructureKHR>(
                vkGetDeviceProcAddr(device_, "vkCreateAccelerationStructureKHR"));
            rtProcs_.destroyAccelerationStructure = reinterpret_cast<PFN_vkDestroyAccelerationStructureKHR>(
                vkGetDeviceProcAddr(device_, "vkDestroyAccelerationStructureKHR"));
            rtProcs_.getAccelerationStructureBuildSizes = reinterpret_cast<PFN_vkGetAccelerationStructureBuildSizesKHR>(
                vkGetDeviceProcAddr(device_, "vkGetAccelerationStructureBuildSizesKHR"));
            rtProcs_.cmdBuildAccelerationStructures = reinterpret_cast<PFN_vkCmdBuildAccelerationStructuresKHR>(
                vkGetDeviceProcAddr(device_, "vkCmdBuildAccelerationStructuresKHR"));
            rtProcs_.getAccelerationStructureAddress = reinterpret_cast<PFN_vkGetAccelerationStructureDeviceAddressKHR>(
                vkGetDeviceProcAddr(device_, "vkGetAccelerationStructureDeviceAddressKHR"));

            if (rtProcs_.isComplete()) {
                rtDeviceReady_ = true;
                bdaEnabled_    = true;
            } else {
                vkDestroyDevice(device_, nullptr);
                device_ = VK_NULL_HANDLE;
                rtProcs_ = RtDispatchTable{};
                rtFallbackReason_ = "Failed loading KHR acceleration structure device procedures";
            }
        } else {
            rtFallbackReason_ = "vkCreateDevice with KHR ray tracing extensions failed";
        }
    }

    // Pure Vulkan 1.3 Raster Device (when --rt off, unsupported GPU, or RT device creation fallback)
    if (!device_) {
        if (!tryCreateDevice(false)) {
            return false;
        }
    }

    if (!rtDeviceReady_ && rtRequest == RtMode::On) {
        std::fprintf(stderr, "[RT FALLBACK WARNING] Requested --rt on, launching in Raster mode: %s\n",
                     rtFallbackReason_.c_str());
        OutputDebugStringA("[RT FALLBACK WARNING] Requested --rt on, launching in Raster mode: ");
        OutputDebugStringA(rtFallbackReason_.c_str());
        OutputDebugStringA("\n");
    }

    vkGetDeviceQueue(device_, graphicsQueueFamily_, 0, &graphicsQueue_);

    VkCommandPoolCreateInfo poolInfo{};
    poolInfo.sType            = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
    poolInfo.flags            = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
    poolInfo.queueFamilyIndex = graphicsQueueFamily_;
    return vkCreateCommandPool(device_, &poolInfo, nullptr, &commandPool_) == VK_SUCCESS;
}

bool VulkanContext::initialize(
    HINSTANCE hInstance, HWND hwnd, uint32_t width, uint32_t height,
    bool uncappedBenchmark, RtMode initialRtRequest, bool simulateMissingRt)
{
    if (!createInstance()) return false;

    VkWin32SurfaceCreateInfoKHR surfInfo{};
    surfInfo.sType     = VK_STRUCTURE_TYPE_WIN32_SURFACE_CREATE_INFO_KHR;
    surfInfo.hinstance = hInstance;
    surfInfo.hwnd      = hwnd;
    if (vkCreateWin32SurfaceKHR(instance_, &surfInfo, nullptr, &surface_) != VK_SUCCESS) {
        return false;
    }

    if (!selectPhysicalDeviceAndQueue()) return false;
    if (!createLogicalDevice(initialRtRequest, simulateMissingRt)) return false;
    return recreateSwapchain(width, height, uncappedBenchmark);
}

void VulkanContext::cleanupSwapchain() {
    if (!device_) return;
    for (VkSemaphore sem : imageRenderFinishedSemaphores_) {
        if (sem) vkDestroySemaphore(device_, sem, nullptr);
    }
    imageRenderFinishedSemaphores_.clear();

    for (VkImageView v : swapchainViews_) {
        if (v) vkDestroyImageView(device_, v, nullptr);
    }
    swapchainViews_.clear();
    swapchainImages_.clear();

    if (swapchain_) {
        vkDestroySwapchainKHR(device_, swapchain_, nullptr);
        swapchain_ = VK_NULL_HANDLE;
    }
}

bool VulkanContext::recreateSwapchain(uint32_t width, uint32_t height, bool uncappedBenchmark) {
    if (width == 0 || height == 0) return false;
    vkDeviceWaitIdle(device_);

    VkSurfaceCapabilitiesKHR caps{};
    if (vkGetPhysicalDeviceSurfaceCapabilitiesKHR(physicalDevice_, surface_, &caps) != VK_SUCCESS) {
        return false;
    }
    if (caps.currentExtent.width == 0 || caps.currentExtent.height == 0) {
        return false;
    }

    uint32_t fmtCount = 0;
    vkGetPhysicalDeviceSurfaceFormatsKHR(physicalDevice_, surface_, &fmtCount, nullptr);
    std::vector<VkSurfaceFormatKHR> formats(fmtCount);
    vkGetPhysicalDeviceSurfaceFormatsKHR(physicalDevice_, surface_, &fmtCount, formats.data());

    VkSurfaceFormatKHR chosenFmt = formats[0];
    swapchainIsSrgb_ = false;
    for (const auto& f : formats) {
        if ((f.format == VK_FORMAT_B8G8R8A8_SRGB || f.format == VK_FORMAT_R8G8B8A8_SRGB) &&
            f.colorSpace == VK_COLOR_SPACE_SRGB_NONLINEAR_KHR)
        {
            chosenFmt        = f;
            swapchainIsSrgb_ = true;
            break;
        }
    }
    swapchainFormat_ = chosenFmt.format;

    uint32_t pmCount = 0;
    vkGetPhysicalDeviceSurfacePresentModesKHR(physicalDevice_, surface_, &pmCount, nullptr);
    std::vector<VkPresentModeKHR> modes(pmCount);
    vkGetPhysicalDeviceSurfacePresentModesKHR(physicalDevice_, surface_, &pmCount, modes.data());

    auto hasMode = [&](VkPresentModeKHR m) {
        return std::find(modes.begin(), modes.end(), m) != modes.end();
    };

    if (uncappedBenchmark) {
        if (hasMode(VK_PRESENT_MODE_IMMEDIATE_KHR))    presentMode_ = VK_PRESENT_MODE_IMMEDIATE_KHR;
        else if (hasMode(VK_PRESENT_MODE_MAILBOX_KHR)) presentMode_ = VK_PRESENT_MODE_MAILBOX_KHR;
        else                                           presentMode_ = VK_PRESENT_MODE_FIFO_KHR;
    } else {
        if (hasMode(VK_PRESENT_MODE_MAILBOX_KHR))      presentMode_ = VK_PRESENT_MODE_MAILBOX_KHR;
        else                                           presentMode_ = VK_PRESENT_MODE_FIFO_KHR;
    }

    VkExtent2D extent = caps.currentExtent;
    if (extent.width == UINT32_MAX) {
        extent.width  = std::clamp(width,  caps.minImageExtent.width,  caps.maxImageExtent.width);
        extent.height = std::clamp(height, caps.minImageExtent.height, caps.maxImageExtent.height);
    }
    swapchainExtent_ = extent;

    uint32_t imageCount = caps.minImageCount + 1;
    if (caps.maxImageCount > 0 && imageCount > caps.maxImageCount) {
        imageCount = caps.maxImageCount;
    }

    cleanupSwapchain();

    VkSwapchainCreateInfoKHR scInfo{};
    scInfo.sType            = VK_STRUCTURE_TYPE_SWAPCHAIN_CREATE_INFO_KHR;
    scInfo.surface          = surface_;
    scInfo.minImageCount    = imageCount;
    scInfo.imageFormat      = chosenFmt.format;
    scInfo.imageColorSpace  = chosenFmt.colorSpace;
    scInfo.imageExtent      = extent;
    scInfo.imageArrayLayers = 1;
    scInfo.imageUsage       = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT;
    if (caps.supportedUsageFlags & VK_IMAGE_USAGE_TRANSFER_SRC_BIT) {
        scInfo.imageUsage |= VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
    }
    scInfo.imageSharingMode = VK_SHARING_MODE_EXCLUSIVE;
    scInfo.preTransform     = caps.currentTransform;
    scInfo.compositeAlpha   = VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR;
    scInfo.presentMode      = presentMode_;
    scInfo.clipped          = VK_TRUE;

    if (vkCreateSwapchainKHR(device_, &scInfo, nullptr, &swapchain_) != VK_SUCCESS) {
        return false;
    }

    uint32_t actualCount = 0;
    vkGetSwapchainImagesKHR(device_, swapchain_, &actualCount, nullptr);
    swapchainImages_.resize(actualCount);
    vkGetSwapchainImagesKHR(device_, swapchain_, &actualCount, swapchainImages_.data());

    swapchainViews_.resize(actualCount, VK_NULL_HANDLE);
    imageRenderFinishedSemaphores_.resize(actualCount, VK_NULL_HANDLE);

    for (uint32_t i = 0; i < actualCount; ++i) {
        VkImageViewCreateInfo viewInfo{};
        viewInfo.sType                           = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
        viewInfo.image                           = swapchainImages_[i];
        viewInfo.viewType                        = VK_IMAGE_VIEW_TYPE_2D;
        viewInfo.format                          = swapchainFormat_;
        viewInfo.subresourceRange.aspectMask     = VK_IMAGE_ASPECT_COLOR_BIT;
        viewInfo.subresourceRange.baseMipLevel   = 0;
        viewInfo.subresourceRange.levelCount     = 1;
        viewInfo.subresourceRange.baseArrayLayer = 0;
        viewInfo.subresourceRange.layerCount     = 1;
        if (vkCreateImageView(device_, &viewInfo, nullptr, &swapchainViews_[i]) != VK_SUCCESS) {
            return false;
        }

        VkSemaphoreCreateInfo semInfo{};
        semInfo.sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO;
        if (vkCreateSemaphore(device_, &semInfo, nullptr, &imageRenderFinishedSemaphores_[i]) != VK_SUCCESS) {
            return false;
        }
    }
    return true;
}

void VulkanContext::shutdown() {
    if (device_) {
        vkDeviceWaitIdle(device_);
        cleanupSwapchain();
        if (commandPool_) {
            vkDestroyCommandPool(device_, commandPool_, nullptr);
            commandPool_ = VK_NULL_HANDLE;
        }
        vkDestroyDevice(device_, nullptr);
        device_ = VK_NULL_HANDLE;
    }
    if (instance_) {
        if (surface_) {
            vkDestroySurfaceKHR(instance_, surface_, nullptr);
            surface_ = VK_NULL_HANDLE;
        }
        if (debugMessenger_) {
            auto destroyMessenger = reinterpret_cast<PFN_vkDestroyDebugUtilsMessengerEXT>(
                vkGetInstanceProcAddr(instance_, "vkDestroyDebugUtilsMessengerEXT"));
            if (destroyMessenger) {
                destroyMessenger(instance_, debugMessenger_, nullptr);
            }
            debugMessenger_ = VK_NULL_HANDLE;
        }
        vkDestroyInstance(instance_, nullptr);
        instance_ = VK_NULL_HANDLE;
    }
    totalAllocatedBytes_ = 0;
}

uint32_t VulkanContext::findMemoryType(uint32_t typeFilter, VkMemoryPropertyFlags properties) const {
    VkPhysicalDeviceMemoryProperties memProps{};
    vkGetPhysicalDeviceMemoryProperties(physicalDevice_, &memProps);
    for (uint32_t i = 0; i < memProps.memoryTypeCount; ++i) {
        if ((typeFilter & (1u << i)) && ((memProps.memoryTypes[i].propertyFlags & properties) == properties)) {
            return i;
        }
    }
    return UINT32_MAX;
}

bool VulkanContext::createBuffer(
    VkDeviceSize size, VkBufferUsageFlags usage,
    VkMemoryPropertyFlags properties, GpuBuffer& outBuffer,
    bool mapPersistent, uint32_t minAddressAlignment) const
{
    destroyBuffer(outBuffer);
    if (size == 0) return false;

    const VkDeviceSize extraPad = (minAddressAlignment > 16u) ? static_cast<VkDeviceSize>(minAddressAlignment) : 0ULL;
    const VkDeviceSize allocBufSize = size + extraPad;

    VkBufferCreateInfo bufInfo{};
    bufInfo.sType       = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
    bufInfo.size        = allocBufSize;
    bufInfo.usage       = usage;
    bufInfo.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    if (vkCreateBuffer(device_, &bufInfo, nullptr, &outBuffer.buffer) != VK_SUCCESS) {
        return false;
    }

    VkMemoryRequirements memReq{};
    vkGetBufferMemoryRequirements(device_, outBuffer.buffer, &memReq);

    uint32_t memType = findMemoryType(memReq.memoryTypeBits, properties);
    if (memType == UINT32_MAX) {
        destroyBuffer(outBuffer);
        return false;
    }

    const bool needsBda = bdaEnabled_ && ((usage & VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT) != 0);
    VkMemoryAllocateFlagsInfo flagsInfo{};
    flagsInfo.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_FLAGS_INFO;
    flagsInfo.flags = needsBda ? VK_MEMORY_ALLOCATE_DEVICE_ADDRESS_BIT : 0;

    VkMemoryAllocateInfo allocInfo{};
    allocInfo.sType           = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    allocInfo.pNext           = needsBda ? &flagsInfo : nullptr;
    allocInfo.allocationSize  = memReq.size;
    allocInfo.memoryTypeIndex = memType;
    if (vkAllocateMemory(device_, &allocInfo, nullptr, &outBuffer.memory) != VK_SUCCESS) {
        destroyBuffer(outBuffer);
        return false;
    }

    vkBindBufferMemory(device_, outBuffer.buffer, outBuffer.memory, 0);
    outBuffer.size = allocBufSize;
    totalAllocatedBytes_ += memReq.size;

    if (needsBda) {
        VkBufferDeviceAddressInfo addrInfo{};
        addrInfo.sType  = VK_STRUCTURE_TYPE_BUFFER_DEVICE_ADDRESS_INFO;
        addrInfo.buffer = outBuffer.buffer;
        VkDeviceAddress rawAddr = vkGetBufferDeviceAddress(device_, &addrInfo);
        if (minAddressAlignment > 1u) {
            VkDeviceAddress mask = static_cast<VkDeviceAddress>(minAddressAlignment) - 1ULL;
            VkDeviceAddress alignedAddr = (rawAddr + mask) & ~mask;
            outBuffer.deviceAddress = alignedAddr;
            outBuffer.alignedOffset = alignedAddr - rawAddr;
        } else {
            outBuffer.deviceAddress = rawAddr;
            outBuffer.alignedOffset = 0;
        }
    }

    if (mapPersistent) {
        if (vkMapMemory(device_, outBuffer.memory, 0, allocBufSize, 0, &outBuffer.mappedPtr) != VK_SUCCESS) {
            destroyBuffer(outBuffer);
            return false;
        }
    }
    return true;
}

void VulkanContext::destroyBuffer(GpuBuffer& buf) const {
    if (!device_) return;
    if (buf.mappedPtr && buf.memory) {
        vkUnmapMemory(device_, buf.memory);
        buf.mappedPtr = nullptr;
    }
    if (buf.buffer) {
        vkDestroyBuffer(device_, buf.buffer, nullptr);
        buf.buffer = VK_NULL_HANDLE;
    }
    if (buf.memory) {
        if (totalAllocatedBytes_ >= buf.size) totalAllocatedBytes_ -= buf.size;
        vkFreeMemory(device_, buf.memory, nullptr);
        buf.memory = VK_NULL_HANDLE;
    }
    buf.size          = 0;
    buf.deviceAddress = 0;
    buf.alignedOffset = 0;
}

VkCommandBuffer VulkanContext::beginSingleTimeCommands() const {
    VkCommandBufferAllocateInfo allocInfo{};
    allocInfo.sType              = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
    allocInfo.level              = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    allocInfo.commandPool        = commandPool_;
    allocInfo.commandBufferCount = 1;

    VkCommandBuffer cmd = VK_NULL_HANDLE;
    vkAllocateCommandBuffers(device_, &allocInfo, &cmd);

    VkCommandBufferBeginInfo beginInfo{};
    beginInfo.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
    beginInfo.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    vkBeginCommandBuffer(cmd, &beginInfo);
    return cmd;
}

void VulkanContext::endSingleTimeCommands(VkCommandBuffer cmd) const {
    vkEndCommandBuffer(cmd);
    VkSubmitInfo submitInfo{};
    submitInfo.sType              = VK_STRUCTURE_TYPE_SUBMIT_INFO;
    submitInfo.commandBufferCount = 1;
    submitInfo.pCommandBuffers    = &cmd;
    vkQueueSubmit(graphicsQueue_, 1, &submitInfo, VK_NULL_HANDLE);
    vkQueueWaitIdle(graphicsQueue_);
    vkFreeCommandBuffers(device_, commandPool_, 1, &cmd);
}

bool VulkanContext::uploadToDeviceBuffer(
    const void* srcData, VkDeviceSize size,
    VkBufferUsageFlags usage, GpuBuffer& outBuffer) const
{
    if (!srcData || size == 0) return false;
    GpuBuffer staging;
    if (!createBuffer(size, VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
                      VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
                      staging, true))
    {
        return false;
    }
    std::memcpy(staging.mappedPtr, srcData, static_cast<size_t>(size));

    if (!createBuffer(size, usage | VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                      VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, outBuffer, false))
    {
        destroyBuffer(staging);
        return false;
    }

    VkCommandBuffer cmd = beginSingleTimeCommands();
    VkBufferCopy copyRegion{0, 0, size};
    vkCmdCopyBuffer(cmd, staging.buffer, outBuffer.buffer, 1, &copyRegion);
    endSingleTimeCommands(cmd);

    destroyBuffer(staging);
    return true;
}

bool VulkanContext::createImage(
    uint32_t width, uint32_t height, uint32_t mipLevels, uint32_t arrayLayers,
    VkSampleCountFlagBits samples, VkFormat format, VkImageTiling tiling,
    VkImageUsageFlags usage, VkImageCreateFlags flags,
    VkImageAspectFlags viewAspect, VkImageViewType viewType,
    GpuImage& outImage) const
{
    destroyImage(outImage);

    VkImageCreateInfo imgInfo{};
    imgInfo.sType         = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
    imgInfo.flags         = flags;
    imgInfo.imageType     = VK_IMAGE_TYPE_2D;
    imgInfo.extent        = {width, height, 1};
    imgInfo.mipLevels     = mipLevels;
    imgInfo.arrayLayers   = arrayLayers;
    imgInfo.format        = format;
    imgInfo.tiling        = tiling;
    imgInfo.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    imgInfo.usage         = usage;
    imgInfo.samples       = samples;
    imgInfo.sharingMode   = VK_SHARING_MODE_EXCLUSIVE;

    if (vkCreateImage(device_, &imgInfo, nullptr, &outImage.image) != VK_SUCCESS) {
        return false;
    }

    VkMemoryRequirements memReq{};
    vkGetImageMemoryRequirements(device_, outImage.image, &memReq);
    uint32_t memType = findMemoryType(memReq.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
    if (memType == UINT32_MAX) {
        destroyImage(outImage);
        return false;
    }

    VkMemoryAllocateInfo allocInfo{};
    allocInfo.sType           = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    allocInfo.allocationSize  = memReq.size;
    allocInfo.memoryTypeIndex = memType;
    if (vkAllocateMemory(device_, &allocInfo, nullptr, &outImage.memory) != VK_SUCCESS) {
        destroyImage(outImage);
        return false;
    }
    vkBindImageMemory(device_, outImage.image, outImage.memory, 0);
    totalAllocatedBytes_ += memReq.size;

    VkImageViewCreateInfo viewInfo{};
    viewInfo.sType                           = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
    viewInfo.image                           = outImage.image;
    viewInfo.viewType                        = viewType;
    viewInfo.format                          = format;
    viewInfo.subresourceRange.aspectMask     = viewAspect;
    viewInfo.subresourceRange.baseMipLevel   = 0;
    viewInfo.subresourceRange.levelCount     = mipLevels;
    viewInfo.subresourceRange.baseArrayLayer = 0;
    viewInfo.subresourceRange.layerCount     = arrayLayers;

    if (vkCreateImageView(device_, &viewInfo, nullptr, &outImage.view) != VK_SUCCESS) {
        destroyImage(outImage);
        return false;
    }

    outImage.format      = format;
    outImage.width       = width;
    outImage.height      = height;
    outImage.mipLevels   = mipLevels;
    outImage.arrayLayers = arrayLayers;
    return true;
}

void VulkanContext::destroyImage(GpuImage& img) const {
    if (!device_) return;
    if (img.view) {
        vkDestroyImageView(device_, img.view, nullptr);
        img.view = VK_NULL_HANDLE;
    }
    if (img.image) {
        vkDestroyImage(device_, img.image, nullptr);
        img.image = VK_NULL_HANDLE;
    }
    if (img.memory) {
        vkFreeMemory(device_, img.memory, nullptr);
        img.memory = VK_NULL_HANDLE;
    }
}

} // namespace cv
