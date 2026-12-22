#include "render/VulkanContext.h"
#include "core/PathUtil.h"
#include <iostream>
#include <fstream>
#include <sstream>
#include <algorithm>
#include <cstring>
#include <cmath>

namespace sc {

namespace {

std::ofstream gValidationLog;

VKAPI_ATTR VkBool32 VKAPI_CALL debugCallback(
    VkDebugUtilsMessageSeverityFlagBitsEXT severity,
    VkDebugUtilsMessageTypeFlagsEXT /*type*/,
    const VkDebugUtilsMessengerCallbackDataEXT* data,
    void* userData)
{
    if (severity >= VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT) {
        const char* prefix = (severity >= VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT) ? "[VK ERROR] " : "[VK WARN] ";
        std::string msg = std::string(prefix) + (data && data->pMessage ? data->pMessage : "") + "\n";
        OutputDebugStringA(msg.c_str());
        std::cerr << msg;
        if (gValidationLog.is_open()) {
            gValidationLog << msg;
            gValidationLog.flush();
        }
        if (severity >= VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT && userData) {
            ++(*static_cast<uint32_t*>(userData));
        }
    }
    return VK_FALSE;
}

const char* presentModeToString(VkPresentModeKHR m) {
    switch (m) {
        case VK_PRESENT_MODE_IMMEDIATE_KHR:    return "IMMEDIATE (Uncapped)";
        case VK_PRESENT_MODE_MAILBOX_KHR:      return "MAILBOX (Low-Latency)";
        case VK_PRESENT_MODE_FIFO_KHR:         return "FIFO (VSync)";
        case VK_PRESENT_MODE_FIFO_RELAXED_KHR: return "FIFO_RELAXED";
        default:                               return "OTHER";
    }
}

std::string formatDriverVersion(uint32_t vendorId, uint32_t rawVer) {
    std::ostringstream oss;
    if (vendorId == 0x10DEu) { // NVIDIA encoding
        oss << ((rawVer >> 22) & 0x3FFu) << "." << ((rawVer >> 14) & 0xFFu) << "."
            << ((rawVer >> 6) & 0xFFu) << "." << (rawVer & 0x3Fu);
    } else {
        oss << VK_API_VERSION_MAJOR(rawVer) << "." << VK_API_VERSION_MINOR(rawVer) << "." << VK_API_VERSION_PATCH(rawVer);
    }
    return oss.str();
}

} // namespace

VulkanContext::~VulkanContext() {
    shutdown();
}

bool VulkanContext::init(HWND hwnd, HINSTANCE hInstance, bool preferUncappedPresent,
                         RtModeRequest rtRequested, bool simulateNoRt) {
    preferUncappedPresent_ = preferUncappedPresent;
    rtRequested_ = rtRequested;
    simulateNoRt_ = simulateNoRt;
    trackedDeviceBytes_ = 0;

    if (!createInstance()) return false;
    if (!createSurface(hwnd, hInstance)) return false;
    if (!pickPhysicalDevice()) return false;
    if (!createLogicalDevice()) return false;

    VkCommandPoolCreateInfo poolCI{VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO};
    poolCI.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
    poolCI.queueFamilyIndex = graphicsFamily_;
    if (vkCreateCommandPool(device_, &poolCI, nullptr, &commandPool_) != VK_SUCCESS) return false;

    RECT rc{};
    GetClientRect(hwnd, &rc);
    uint32_t w = static_cast<uint32_t>(std::max<LONG>(1, rc.right - rc.left));
    uint32_t h = static_cast<uint32_t>(std::max<LONG>(1, rc.bottom - rc.top));
    if (!createSwapchain(w, h)) return false;

    return true;
}

void VulkanContext::shutdown() {
    if (device_ != VK_NULL_HANDLE) {
        vkDeviceWaitIdle(device_);
        destroySwapchain();
        if (commandPool_ != VK_NULL_HANDLE) {
            vkDestroyCommandPool(device_, commandPool_, nullptr);
            commandPool_ = VK_NULL_HANDLE;
        }
        vkDestroyDevice(device_, nullptr);
        device_ = VK_NULL_HANDLE;
    }
    rtProcs_ = {};
    if (surface_ != VK_NULL_HANDLE && instance_ != VK_NULL_HANDLE) {
        vkDestroySurfaceKHR(instance_, surface_, nullptr);
        surface_ = VK_NULL_HANDLE;
    }
    if (debugMessenger_ != VK_NULL_HANDLE && instance_ != VK_NULL_HANDLE) {
        auto fn = reinterpret_cast<PFN_vkDestroyDebugUtilsMessengerEXT>(
            vkGetInstanceProcAddr(instance_, "vkDestroyDebugUtilsMessengerEXT"));
        if (fn) fn(instance_, debugMessenger_, nullptr);
        debugMessenger_ = VK_NULL_HANDLE;
    }
    if (instance_ != VK_NULL_HANDLE) {
        vkDestroyInstance(instance_, nullptr);
        instance_ = VK_NULL_HANDLE;
    }
    if (gValidationLog.is_open()) gValidationLog.close();
}

bool VulkanContext::createInstance() {
    VkApplicationInfo appInfo{VK_STRUCTURE_TYPE_APPLICATION_INFO};
    appInfo.pApplicationName = "Solaris Corsa";
    appInfo.applicationVersion = VK_MAKE_API_VERSION(0, 2, 0, 0);
    appInfo.pEngineName = "SolarisEngine";
    appInfo.engineVersion = VK_MAKE_API_VERSION(0, 2, 0, 0);
    appInfo.apiVersion = VK_API_VERSION_1_3;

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
    for (const auto& lp : availLayers) {
        if (std::strcmp(lp.layerName, "VK_LAYER_KHRONOS_validation") == 0) {
            validationEnabled_ = true;
            layers.push_back("VK_LAYER_KHRONOS_validation");
            extensions.push_back(VK_EXT_DEBUG_UTILS_EXTENSION_NAME);
            gValidationLog.open(resolveAssetPath("vulkan_debug.log"), std::ios::trunc);
            break;
        }
    }
#endif

    VkInstanceCreateInfo ci{VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO};
    ci.pApplicationInfo = &appInfo;
    ci.enabledExtensionCount = static_cast<uint32_t>(extensions.size());
    ci.ppEnabledExtensionNames = extensions.data();
    ci.enabledLayerCount = static_cast<uint32_t>(layers.size());
    ci.ppEnabledLayerNames = layers.data();

    VkDebugUtilsMessengerCreateInfoEXT dbgCI{VK_STRUCTURE_TYPE_DEBUG_UTILS_MESSENGER_CREATE_INFO_EXT};
    if (validationEnabled_) {
        dbgCI.messageSeverity = VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT |
                                VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT;
        dbgCI.messageType = VK_DEBUG_UTILS_MESSAGE_TYPE_GENERAL_BIT_EXT |
                            VK_DEBUG_UTILS_MESSAGE_TYPE_VALIDATION_BIT_EXT |
                            VK_DEBUG_UTILS_MESSAGE_TYPE_PERFORMANCE_BIT_EXT;
        dbgCI.pfnUserCallback = debugCallback;
        dbgCI.pUserData = &validationErrorCount_;
        ci.pNext = &dbgCI;
    }

    if (vkCreateInstance(&ci, nullptr, &instance_) != VK_SUCCESS) {
        return false;
    }

    if (validationEnabled_) {
        auto fn = reinterpret_cast<PFN_vkCreateDebugUtilsMessengerEXT>(
            vkGetInstanceProcAddr(instance_, "vkCreateDebugUtilsMessengerEXT"));
        if (fn) {
            fn(instance_, &dbgCI, nullptr, &debugMessenger_);
        }
    }
    return true;
}

bool VulkanContext::createSurface(HWND hwnd, HINSTANCE hInstance) {
    VkWin32SurfaceCreateInfoKHR sci{VK_STRUCTURE_TYPE_WIN32_SURFACE_CREATE_INFO_KHR};
    sci.hwnd = hwnd;
    sci.hinstance = hInstance;
    return vkCreateWin32SurfaceKHR(instance_, &sci, nullptr, &surface_) == VK_SUCCESS;
}

void VulkanContext::queryRtCapabilities(VkPhysicalDevice pd) {
    rtCaps_ = {};
    uint32_t extCount = 0;
    vkEnumerateDeviceExtensionProperties(pd, nullptr, &extCount, nullptr);
    std::vector<VkExtensionProperties> exts(extCount);
    vkEnumerateDeviceExtensionProperties(pd, nullptr, &extCount, exts.data());

    for (const auto& e : exts) {
        if (std::strcmp(e.extensionName, VK_KHR_ACCELERATION_STRUCTURE_EXTENSION_NAME) == 0) rtCaps_.extAccelStruct = true;
        if (std::strcmp(e.extensionName, VK_KHR_RAY_QUERY_EXTENSION_NAME) == 0) rtCaps_.extRayQuery = true;
        if (std::strcmp(e.extensionName, VK_KHR_DEFERRED_HOST_OPERATIONS_EXTENSION_NAME) == 0) rtCaps_.extDeferredHostOps = true;
        if (std::strcmp(e.extensionName, VK_KHR_BUFFER_DEVICE_ADDRESS_EXTENSION_NAME) == 0) rtCaps_.extBufferDeviceAddress = true;
    }

    VkPhysicalDeviceVulkan12Features f12{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES};
    VkPhysicalDeviceAccelerationStructureFeaturesKHR fAS{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ACCELERATION_STRUCTURE_FEATURES_KHR};
    VkPhysicalDeviceRayQueryFeaturesKHR fRQ{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_RAY_QUERY_FEATURES_KHR};
    VkPhysicalDeviceFeatures2 f2{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2};
    f2.pNext = &f12;
    f12.pNext = &fAS;
    fAS.pNext = &fRQ;
    vkGetPhysicalDeviceFeatures2(pd, &f2);

    rtCaps_.featBufferDeviceAddress = (f12.bufferDeviceAddress == VK_TRUE);
    if (rtCaps_.featBufferDeviceAddress) rtCaps_.extBufferDeviceAddress = true; // Core in Vulkan 1.2+
    rtCaps_.featAccelStruct = (fAS.accelerationStructure == VK_TRUE);
    rtCaps_.featRayQuery    = (fRQ.rayQuery == VK_TRUE);

    if (rtCaps_.extAccelStruct) {
        VkPhysicalDeviceAccelerationStructurePropertiesKHR asProps{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ACCELERATION_STRUCTURE_PROPERTIES_KHR};
        VkPhysicalDeviceProperties2 p2{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2};
        p2.pNext = &asProps;
        vkGetPhysicalDeviceProperties2(pd, &p2);
        rtCaps_.minScratchAlignment = std::max<uint32_t>(128u, asProps.minAccelerationStructureScratchOffsetAlignment);
    }
}

bool VulkanContext::pickPhysicalDevice() {
    uint32_t count = 0;
    vkEnumeratePhysicalDevices(instance_, &count, nullptr);
    if (count == 0) return false;
    std::vector<VkPhysicalDevice> gpus(count);
    vkEnumeratePhysicalDevices(instance_, &count, gpus.data());

    int bestScore = -1;
    for (VkPhysicalDevice pd : gpus) {
        VkPhysicalDeviceProperties props{};
        VkPhysicalDeviceFeatures feats{};
        vkGetPhysicalDeviceProperties(pd, &props);
        vkGetPhysicalDeviceFeatures(pd, &feats);

        if (props.apiVersion < VK_API_VERSION_1_2) continue;

        uint32_t qCount = 0;
        vkGetPhysicalDeviceQueueFamilyProperties(pd, &qCount, nullptr);
        std::vector<VkQueueFamilyProperties> qProps(qCount);
        vkGetPhysicalDeviceQueueFamilyProperties(pd, &qCount, qProps.data());

        int gFam = -1, pFam = -1;
        uint32_t tsValidBits = 0;
        for (uint32_t i = 0; i < qCount; ++i) {
            if ((qProps[i].queueFlags & VK_QUEUE_GRAPHICS_BIT) && (qProps[i].queueFlags & VK_QUEUE_COMPUTE_BIT)) {
                gFam = static_cast<int>(i);
                tsValidBits = qProps[i].timestampValidBits;
            }
            VkBool32 present = VK_FALSE;
            vkGetPhysicalDeviceSurfaceSupportKHR(pd, i, surface_, &present);
            if (present && pFam < 0) pFam = static_cast<int>(i);
            if (present && gFam == static_cast<int>(i)) pFam = static_cast<int>(i);
        }
        if (gFam < 0 || pFam < 0) continue;

        uint32_t extCount = 0;
        vkEnumerateDeviceExtensionProperties(pd, nullptr, &extCount, nullptr);
        std::vector<VkExtensionProperties> exts(extCount);
        vkEnumerateDeviceExtensionProperties(pd, nullptr, &extCount, exts.data());
        bool hasSwapchain = false;
        for (const auto& e : exts) {
            if (std::strcmp(e.extensionName, VK_KHR_SWAPCHAIN_EXTENSION_NAME) == 0) {
                hasSwapchain = true;
                break;
            }
        }
        if (!hasSwapchain) continue;

        int score = 0;
        if (props.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU) score += 10000;
        else if (props.deviceType == VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU) score += 1000;
        score += static_cast<int>(props.limits.maxImageDimension2D / 256);
        if (feats.samplerAnisotropy) score += 200;
        if (feats.shaderClipDistance) score += 200;

        if (score > bestScore) {
            bestScore = score;
            physicalDevice_ = pd;
            graphicsFamily_ = static_cast<uint32_t>(gFam);
            presentFamily_  = static_cast<uint32_t>(pFam);
            gpuName_ = props.deviceName;
            driverVersion_ = formatDriverVersion(props.vendorID, props.driverVersion);
            maxAnisotropy_ = feats.samplerAnisotropy ? std::min(8.0f, props.limits.maxSamplerAnisotropy) : 1.0f;
            timestampPeriodNs_ = props.limits.timestampPeriod;
            timestampsSupported_ = (tsValidBits > 0 && props.limits.timestampPeriod > 0.0f);
        }
    }

    if (physicalDevice_ == VK_NULL_HANDLE) return false;
    vkGetPhysicalDeviceMemoryProperties(physicalDevice_, &memProps_);

    // Only inspect hardware RT capabilities if user did not explicitly specify --rt off
    if (rtRequested_ != RtModeRequest::Off) {
        queryRtCapabilities(physicalDevice_);
    }
    rtRes_ = resolveRtPolicy(rtRequested_, rtCaps_, simulateNoRt_);
    return true;
}

bool VulkanContext::createLogicalDevice() {
    std::vector<uint32_t> uniqueFamilies = {graphicsFamily_};
    if (presentFamily_ != graphicsFamily_) uniqueFamilies.push_back(presentFamily_);

    float prio = 1.0f;
    std::vector<VkDeviceQueueCreateInfo> qCIs;
    for (uint32_t fam : uniqueFamilies) {
        VkDeviceQueueCreateInfo qci{VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO};
        qci.queueFamilyIndex = fam;
        qci.queueCount = 1;
        qci.pQueuePriorities = &prio;
        qCIs.push_back(qci);
    }

    VkPhysicalDeviceVulkan13Features avail13{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_3_FEATURES};
    VkPhysicalDeviceVulkan12Features avail12{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES};
    VkPhysicalDeviceFeatures2 avail2{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2};
    avail2.pNext = &avail13;
    avail13.pNext = &avail12;
    vkGetPhysicalDeviceFeatures2(physicalDevice_, &avail2);

    VkPhysicalDeviceVulkan13Features enabled13{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_3_FEATURES};
    enabled13.shaderDemoteToHelperInvocation = avail13.shaderDemoteToHelperInvocation;

    VkPhysicalDeviceVulkan12Features enabled12{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES};
    VkPhysicalDeviceAccelerationStructureFeaturesKHR enabledAS{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ACCELERATION_STRUCTURE_FEATURES_KHR};
    VkPhysicalDeviceRayQueryFeaturesKHR enabledRQ{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_RAY_QUERY_FEATURES_KHR};

    VkPhysicalDeviceFeatures enabledFeats{};
    enabledFeats.samplerAnisotropy = avail2.features.samplerAnisotropy;
    enabledFeats.shaderClipDistance = avail2.features.shaderClipDistance;
    enabledFeats.depthClamp = avail2.features.depthClamp;
    enabledFeats.independentBlend = avail2.features.independentBlend;

    std::vector<const char*> devExts = {VK_KHR_SWAPCHAIN_EXTENSION_NAME};

    // STRICT SEPARATION: Only enable RT extensions, BDA, shaderInt64, and RT feature structs when RT is actually active!
    if (rtRes_.enableRtDeviceFeatures) {
        enabledFeats.shaderInt64 = avail2.features.shaderInt64;
        enabled12.bufferDeviceAddress = VK_TRUE;
        enabled12.scalarBlockLayout = avail12.scalarBlockLayout;
        enabled12.runtimeDescriptorArray = avail12.runtimeDescriptorArray;
        enabledAS.accelerationStructure = VK_TRUE;
        enabledRQ.rayQuery = VK_TRUE;

        enabled13.pNext = &enabled12;
        enabled12.pNext = &enabledAS;
        enabledAS.pNext = &enabledRQ;

        devExts.push_back(VK_KHR_DEFERRED_HOST_OPERATIONS_EXTENSION_NAME);
        devExts.push_back(VK_KHR_ACCELERATION_STRUCTURE_EXTENSION_NAME);
        devExts.push_back(VK_KHR_RAY_QUERY_EXTENSION_NAME);
    }

    VkDeviceCreateInfo dci{VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO};
    dci.pNext = &enabled13;
    dci.queueCreateInfoCount = static_cast<uint32_t>(qCIs.size());
    dci.pQueueCreateInfos = qCIs.data();
    dci.enabledExtensionCount = static_cast<uint32_t>(devExts.size());
    dci.ppEnabledExtensionNames = devExts.data();
    dci.pEnabledFeatures = &enabledFeats;

    if (vkCreateDevice(physicalDevice_, &dci, nullptr, &device_) != VK_SUCCESS) return false;
    vkGetDeviceQueue(device_, graphicsFamily_, 0, &graphicsQueue_);
    vkGetDeviceQueue(device_, presentFamily_, 0, &presentQueue_);

    if (rtRes_.enableRtDeviceFeatures) {
        rtProcs_.vkGetBufferDeviceAddress = reinterpret_cast<PFN_vkGetBufferDeviceAddressKHR>(
            vkGetDeviceProcAddr(device_, "vkGetBufferDeviceAddress"));
        if (!rtProcs_.vkGetBufferDeviceAddress) {
            rtProcs_.vkGetBufferDeviceAddress = reinterpret_cast<PFN_vkGetBufferDeviceAddressKHR>(
                vkGetDeviceProcAddr(device_, "vkGetBufferDeviceAddressKHR"));
        }
        rtProcs_.vkCreateAccelerationStructureKHR = reinterpret_cast<PFN_vkCreateAccelerationStructureKHR>(
            vkGetDeviceProcAddr(device_, "vkCreateAccelerationStructureKHR"));
        rtProcs_.vkDestroyAccelerationStructureKHR = reinterpret_cast<PFN_vkDestroyAccelerationStructureKHR>(
            vkGetDeviceProcAddr(device_, "vkDestroyAccelerationStructureKHR"));
        rtProcs_.vkGetAccelerationStructureBuildSizesKHR = reinterpret_cast<PFN_vkGetAccelerationStructureBuildSizesKHR>(
            vkGetDeviceProcAddr(device_, "vkGetAccelerationStructureBuildSizesKHR"));
        rtProcs_.vkCmdBuildAccelerationStructuresKHR = reinterpret_cast<PFN_vkCmdBuildAccelerationStructuresKHR>(
            vkGetDeviceProcAddr(device_, "vkCmdBuildAccelerationStructuresKHR"));
        rtProcs_.vkGetAccelerationStructureDeviceAddressKHR = reinterpret_cast<PFN_vkGetAccelerationStructureDeviceAddressKHR>(
            vkGetDeviceProcAddr(device_, "vkGetAccelerationStructureDeviceAddressKHR"));

        if (!rtProcs_.valid()) {
            rtRes_.effective = RtEffectiveMode::RasterFallback;
            rtRes_.enableRtDeviceFeatures = false;
            rtRes_.warnUserFallback = true;
            rtRes_.reason = "Failed to load Vulkan RT device entry points; raster fallback active";
        }
    }
    return true;
}

bool VulkanContext::createSwapchain(uint32_t width, uint32_t height) {
    VkSurfaceCapabilitiesKHR caps{};
    vkGetPhysicalDeviceSurfaceCapabilitiesKHR(physicalDevice_, surface_, &caps);

    uint32_t fmtCount = 0;
    vkGetPhysicalDeviceSurfaceFormatsKHR(physicalDevice_, surface_, &fmtCount, nullptr);
    std::vector<VkSurfaceFormatKHR> fmts(fmtCount);
    vkGetPhysicalDeviceSurfaceFormatsKHR(physicalDevice_, surface_, &fmtCount, fmts.data());
    if (fmts.empty()) return false;

    VkSurfaceFormatKHR chosenFmt = fmts[0];
    for (const auto& f : fmts) {
        if (f.format == VK_FORMAT_B8G8R8A8_UNORM && f.colorSpace == VK_COLOR_SPACE_SRGB_NONLINEAR_KHR) {
            chosenFmt = f;
            break;
        }
    }

    uint32_t pmCount = 0;
    vkGetPhysicalDeviceSurfacePresentModesKHR(physicalDevice_, surface_, &pmCount, nullptr);
    std::vector<VkPresentModeKHR> pms(pmCount);
    vkGetPhysicalDeviceSurfacePresentModesKHR(physicalDevice_, surface_, &pmCount, pms.data());

    VkPresentModeKHR chosenPM = VK_PRESENT_MODE_FIFO_KHR;
    auto hasPM = [&](VkPresentModeKHR m) {
        return std::find(pms.begin(), pms.end(), m) != pms.end();
    };
    if (preferUncappedPresent_) {
        if (hasPM(VK_PRESENT_MODE_IMMEDIATE_KHR)) chosenPM = VK_PRESENT_MODE_IMMEDIATE_KHR;
        else if (hasPM(VK_PRESENT_MODE_MAILBOX_KHR)) chosenPM = VK_PRESENT_MODE_MAILBOX_KHR;
    } else {
        if (hasPM(VK_PRESENT_MODE_MAILBOX_KHR)) chosenPM = VK_PRESENT_MODE_MAILBOX_KHR;
        else chosenPM = VK_PRESENT_MODE_FIFO_KHR;
    }
    presentModeName_ = presentModeToString(chosenPM);

    VkExtent2D extent{};
    if (caps.currentExtent.width != UINT32_MAX) {
        extent = caps.currentExtent;
    } else {
        extent.width  = std::clamp(width,  caps.minImageExtent.width,  caps.maxImageExtent.width);
        extent.height = std::clamp(height, caps.minImageExtent.height, caps.maxImageExtent.height);
    }
    if (extent.width == 0 || extent.height == 0) return false;

    uint32_t imgCount = std::max(caps.minImageCount + 1, 3u);
    if (caps.maxImageCount > 0 && imgCount > caps.maxImageCount) imgCount = caps.maxImageCount;

    VkSwapchainCreateInfoKHR sci{VK_STRUCTURE_TYPE_SWAPCHAIN_CREATE_INFO_KHR};
    sci.surface = surface_;
    sci.minImageCount = imgCount;
    sci.imageFormat = chosenFmt.format;
    sci.imageColorSpace = chosenFmt.colorSpace;
    sci.imageExtent = extent;
    sci.imageArrayLayers = 1;
    sci.imageUsage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT;

    uint32_t qFams[2] = {graphicsFamily_, presentFamily_};
    if (graphicsFamily_ != presentFamily_) {
        sci.imageSharingMode = VK_SHARING_MODE_CONCURRENT;
        sci.queueFamilyIndexCount = 2;
        sci.pQueueFamilyIndices = qFams;
    } else {
        sci.imageSharingMode = VK_SHARING_MODE_EXCLUSIVE;
    }
    sci.preTransform = caps.currentTransform;
    sci.compositeAlpha = VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR;
    sci.presentMode = chosenPM;
    sci.clipped = VK_TRUE;

    if (vkCreateSwapchainKHR(device_, &sci, nullptr, &swapchain_) != VK_SUCCESS) return false;

    swapchainFormat_ = chosenFmt.format;
    swapchainExtent_ = extent;

    uint32_t scImgCount = 0;
    vkGetSwapchainImagesKHR(device_, swapchain_, &scImgCount, nullptr);
    swapchainImages_.resize(scImgCount);
    vkGetSwapchainImagesKHR(device_, swapchain_, &scImgCount, swapchainImages_.data());

    swapchainImageViews_.resize(scImgCount);
    for (uint32_t i = 0; i < scImgCount; ++i) {
        VkImageViewCreateInfo iv{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
        iv.image = swapchainImages_[i];
        iv.viewType = VK_IMAGE_VIEW_TYPE_2D;
        iv.format = swapchainFormat_;
        iv.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
        if (vkCreateImageView(device_, &iv, nullptr, &swapchainImageViews_[i]) != VK_SUCCESS) return false;
    }
    return true;
}

void VulkanContext::destroySwapchain() {
    for (auto iv : swapchainImageViews_) {
        if (iv != VK_NULL_HANDLE) vkDestroyImageView(device_, iv, nullptr);
    }
    swapchainImageViews_.clear();
    swapchainImages_.clear();
    if (swapchain_ != VK_NULL_HANDLE) {
        vkDestroySwapchainKHR(device_, swapchain_, nullptr);
        swapchain_ = VK_NULL_HANDLE;
    }
}

bool VulkanContext::recreateSwapchain(uint32_t width, uint32_t height) {
    if (width == 0 || height == 0) return false;
    vkDeviceWaitIdle(device_);
    destroySwapchain();
    return createSwapchain(width, height);
}

uint32_t VulkanContext::findMemoryType(uint32_t typeFilter, VkMemoryPropertyFlags props) const {
    for (uint32_t i = 0; i < memProps_.memoryTypeCount; ++i) {
        if ((typeFilter & (1u << i)) && (memProps_.memoryTypes[i].propertyFlags & props) == props) {
            return i;
        }
    }
    return 0;
}

VkDeviceAddress VulkanContext::getBufferAddress(VkBuffer buf) const {
    if (!rtEnabled() || buf == VK_NULL_HANDLE) return 0;
    VkBufferDeviceAddressInfo info{VK_STRUCTURE_TYPE_BUFFER_DEVICE_ADDRESS_INFO};
    info.buffer = buf;
    return rtProcs_.vkGetBufferDeviceAddress(device_, &info);
}

GpuBuffer VulkanContext::createBuffer(VkDeviceSize size, VkBufferUsageFlags usage, VkMemoryPropertyFlags props, bool mapPersistent) const {
    GpuBuffer out{};
    out.size = size;
    VkBufferCreateInfo bci{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    bci.size = std::max<VkDeviceSize>(size, 16);
    bci.usage = usage;
    bci.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    vkCreateBuffer(device_, &bci, nullptr, &out.buffer);

    VkMemoryRequirements req{};
    vkGetBufferMemoryRequirements(device_, out.buffer, &req);

    VkMemoryAllocateFlagsInfo flagsInfo{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_FLAGS_INFO};
    flagsInfo.flags = VK_MEMORY_ALLOCATE_DEVICE_ADDRESS_BIT;

    VkMemoryAllocateInfo mai{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    mai.allocationSize = req.size;
    mai.memoryTypeIndex = findMemoryType(req.memoryTypeBits, props);
    if ((usage & VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT) && rtEnabled()) {
        mai.pNext = &flagsInfo;
    }
    vkAllocateMemory(device_, &mai, nullptr, &out.memory);
    vkBindBufferMemory(device_, out.buffer, out.memory, 0);

    if (props & VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT) {
        trackedDeviceBytes_ += req.size;
    }
    if ((usage & VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT) && rtEnabled()) {
        out.deviceAddress = getBufferAddress(out.buffer);
    }
    if (mapPersistent) {
        vkMapMemory(device_, out.memory, 0, bci.size, 0, &out.mapped);
    }
    return out;
}

void VulkanContext::destroyBuffer(GpuBuffer& b) const {
    if (b.mapped && b.memory != VK_NULL_HANDLE) {
        vkUnmapMemory(device_, b.memory);
        b.mapped = nullptr;
    }
    if (b.buffer != VK_NULL_HANDLE) {
        vkDestroyBuffer(device_, b.buffer, nullptr);
        b.buffer = VK_NULL_HANDLE;
    }
    if (b.memory != VK_NULL_HANDLE) {
        vkFreeMemory(device_, b.memory, nullptr);
        b.memory = VK_NULL_HANDLE;
    }
    b.size = 0;
    b.deviceAddress = 0;
}

GpuBuffer VulkanContext::createDeviceLocalBuffer(const void* data, VkDeviceSize size, VkBufferUsageFlags usage) const {
    GpuBuffer staging = createBuffer(size, VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
                                     VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT, true);
    if (data && size > 0) std::memcpy(staging.mapped, data, static_cast<size_t>(size));

    GpuBuffer gpu = createBuffer(size, usage | VK_BUFFER_USAGE_TRANSFER_DST_BIT, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
    immediateSubmit([&](VkCommandBuffer cmd) {
        VkBufferCopy cp{0, 0, std::max<VkDeviceSize>(size, 16)};
        vkCmdCopyBuffer(cmd, staging.buffer, gpu.buffer, 1, &cp);
    });
    destroyBuffer(staging);
    return gpu;
}

GpuImage VulkanContext::createImage(uint32_t w, uint32_t h, VkFormat format, VkImageUsageFlags usage,
                                    VkImageAspectFlags aspect, uint32_t mipLevels, uint32_t layers,
                                    VkImageCreateFlags flags, VkImageViewType viewType) const {
    GpuImage img{};
    img.format = format;
    img.width = w;
    img.height = h;
    img.mipLevels = mipLevels;
    img.arrayLayers = layers;

    VkImageCreateInfo ici{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
    ici.flags = flags;
    ici.imageType = VK_IMAGE_TYPE_2D;
    ici.format = format;
    ici.extent = {w, h, 1};
    ici.mipLevels = mipLevels;
    ici.arrayLayers = layers;
    ici.samples = VK_SAMPLE_COUNT_1_BIT;
    ici.tiling = VK_IMAGE_TILING_OPTIMAL;
    ici.usage = usage;
    ici.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    ici.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    vkCreateImage(device_, &ici, nullptr, &img.image);

    VkMemoryRequirements req{};
    vkGetImageMemoryRequirements(device_, img.image, &req);

    VkMemoryAllocateInfo mai{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    mai.allocationSize = req.size;
    mai.memoryTypeIndex = findMemoryType(req.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
    vkAllocateMemory(device_, &mai, nullptr, &img.memory);
    vkBindImageMemory(device_, img.image, img.memory, 0);
    trackedDeviceBytes_ += req.size;

    VkImageViewCreateInfo iv{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
    iv.image = img.image;
    iv.viewType = viewType;
    iv.format = format;
    iv.subresourceRange = {aspect, 0, mipLevels, 0, layers};
    vkCreateImageView(device_, &iv, nullptr, &img.view);
    return img;
}

void VulkanContext::destroyImage(GpuImage& img) const {
    if (img.view != VK_NULL_HANDLE) { vkDestroyImageView(device_, img.view, nullptr); img.view = VK_NULL_HANDLE; }
    if (img.image != VK_NULL_HANDLE) { vkDestroyImage(device_, img.image, nullptr); img.image = VK_NULL_HANDLE; }
    if (img.memory != VK_NULL_HANDLE) { vkFreeMemory(device_, img.memory, nullptr); img.memory = VK_NULL_HANDLE; }
}

void VulkanContext::immediateSubmit(const std::function<void(VkCommandBuffer)>& fn) const {
    VkCommandBufferAllocateInfo ai{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
    ai.commandPool = commandPool_;
    ai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    ai.commandBufferCount = 1;

    VkCommandBuffer cmd = VK_NULL_HANDLE;
    vkAllocateCommandBuffers(device_, &ai, &cmd);

    VkCommandBufferBeginInfo bi{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
    bi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    vkBeginCommandBuffer(cmd, &bi);
    fn(cmd);
    vkEndCommandBuffer(cmd);

    VkFenceCreateInfo fci{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
    VkFence fence = VK_NULL_HANDLE;
    vkCreateFence(device_, &fci, nullptr, &fence);

    VkSubmitInfo si{VK_STRUCTURE_TYPE_SUBMIT_INFO};
    si.commandBufferCount = 1;
    si.pCommandBuffers = &cmd;
    vkQueueSubmit(graphicsQueue_, 1, &si, fence);
    vkWaitForFences(device_, 1, &fence, VK_TRUE, UINT64_MAX);

    vkDestroyFence(device_, fence, nullptr);
    vkFreeCommandBuffers(device_, commandPool_, 1, &cmd);
}

void VulkanContext::transitionImageLayout(VkCommandBuffer cmd, VkImage image,
                                          VkImageLayout oldLayout, VkImageLayout newLayout,
                                          VkImageAspectFlags aspect,
                                          uint32_t baseMip, uint32_t mipCount,
                                          uint32_t baseLayer, uint32_t layerCount) {
    VkImageMemoryBarrier b{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
    b.oldLayout = oldLayout;
    b.newLayout = newLayout;
    b.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    b.image = image;
    b.subresourceRange = {aspect, baseMip, mipCount, baseLayer, layerCount};

    VkPipelineStageFlags srcStage = VK_PIPELINE_STAGE_ALL_COMMANDS_BIT;
    VkPipelineStageFlags dstStage = VK_PIPELINE_STAGE_ALL_COMMANDS_BIT;

    if (oldLayout == VK_IMAGE_LAYOUT_UNDEFINED) {
        b.srcAccessMask = 0;
        srcStage = VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT;
    } else if (oldLayout == VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL) {
        b.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
        srcStage = VK_PIPELINE_STAGE_TRANSFER_BIT;
    } else if (oldLayout == VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL) {
        b.srcAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
        srcStage = VK_PIPELINE_STAGE_TRANSFER_BIT;
    } else if (oldLayout == VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL) {
        b.srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
        srcStage = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    } else if (oldLayout == VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL) {
        b.srcAccessMask = VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
        srcStage = VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT;
    } else if (oldLayout == VK_IMAGE_LAYOUT_GENERAL) {
        b.srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT | VK_ACCESS_SHADER_READ_BIT;
        srcStage = VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT;
    } else if (oldLayout == VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL || oldLayout == VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL) {
        b.srcAccessMask = VK_ACCESS_SHADER_READ_BIT;
        srcStage = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT;
    }

    if (newLayout == VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL) {
        b.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
        dstStage = VK_PIPELINE_STAGE_TRANSFER_BIT;
    } else if (newLayout == VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL) {
        b.dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
        dstStage = VK_PIPELINE_STAGE_TRANSFER_BIT;
    } else if (newLayout == VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL || newLayout == VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL) {
        b.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
        dstStage = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT;
    } else if (newLayout == VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL) {
        b.dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT | VK_ACCESS_COLOR_ATTACHMENT_READ_BIT;
        dstStage = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    } else if (newLayout == VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL) {
        b.dstAccessMask = VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT | VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_READ_BIT;
        dstStage = VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT;
    } else if (newLayout == VK_IMAGE_LAYOUT_GENERAL) {
        b.dstAccessMask = VK_ACCESS_SHADER_WRITE_BIT | VK_ACCESS_SHADER_READ_BIT;
        dstStage = VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT;
    }

    vkCmdPipelineBarrier(cmd, srcStage, dstStage, 0, 0, nullptr, 0, nullptr, 1, &b);
}

GpuImage VulkanContext::uploadTexture2D(const ImageData& img, bool generateMipmaps) const {
    VkFormat fmt = VK_FORMAT_R8G8B8A8_UNORM;
    if (img.channels == 1) fmt = VK_FORMAT_R8_UNORM;
    else if (img.srgb) fmt = VK_FORMAT_R8G8B8A8_SRGB;

    uint32_t mips = generateMipmaps
        ? static_cast<uint32_t>(std::floor(std::log2(std::max(img.width, img.height)))) + 1
        : 1u;

    GpuImage gpu = createImage(static_cast<uint32_t>(img.width), static_cast<uint32_t>(img.height),
                               fmt,
                               VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
                               VK_IMAGE_ASPECT_COLOR_BIT, mips, 1);

    VkDeviceSize byteSize = static_cast<VkDeviceSize>(img.pixels.size());
    GpuBuffer staging = createBuffer(byteSize, VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
                                     VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT, true);
    std::memcpy(staging.mapped, img.pixels.data(), static_cast<size_t>(byteSize));

    immediateSubmit([&](VkCommandBuffer cmd) {
        transitionImageLayout(cmd, gpu.image, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                              VK_IMAGE_ASPECT_COLOR_BIT, 0, mips, 0, 1);

        VkBufferImageCopy region{};
        region.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
        region.imageExtent = {static_cast<uint32_t>(img.width), static_cast<uint32_t>(img.height), 1};
        vkCmdCopyBufferToImage(cmd, staging.buffer, gpu.image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &region);

        int32_t mipW = img.width;
        int32_t mipH = img.height;
        for (uint32_t i = 1; i < mips; ++i) {
            transitionImageLayout(cmd, gpu.image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                                  VK_IMAGE_ASPECT_COLOR_BIT, i - 1, 1, 0, 1);

            VkImageBlit blit{};
            blit.srcSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, i - 1, 0, 1};
            blit.srcOffsets[1] = {mipW, mipH, 1};
            blit.dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, i, 0, 1};
            blit.dstOffsets[1] = {std::max(1, mipW / 2), std::max(1, mipH / 2), 1};
            vkCmdBlitImage(cmd, gpu.image, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                           gpu.image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                           1, &blit, VK_FILTER_LINEAR);

            transitionImageLayout(cmd, gpu.image, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                                  VK_IMAGE_ASPECT_COLOR_BIT, i - 1, 1, 0, 1);
            mipW = std::max(1, mipW / 2);
            mipH = std::max(1, mipH / 2);
        }

        transitionImageLayout(cmd, gpu.image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                              VK_IMAGE_ASPECT_COLOR_BIT, mips - 1, 1, 0, 1);
    });

    destroyBuffer(staging);
    return gpu;
}

VkShaderModule VulkanContext::loadShaderModule(const std::string& relativeSpvPath) const {
    std::vector<uint8_t> bytes;
    std::string fullPath = resolveAssetPath(relativeSpvPath);
    if (!readBinaryFile(fullPath, bytes) || bytes.empty()) {
        std::cerr << "[ERROR] Failed to load shader SPIR-V: " << fullPath << "\n";
        return VK_NULL_HANDLE;
    }
    VkShaderModuleCreateInfo ci{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    ci.codeSize = bytes.size();
    ci.pCode = reinterpret_cast<const uint32_t*>(bytes.data());
    VkShaderModule mod = VK_NULL_HANDLE;
    if (vkCreateShaderModule(device_, &ci, nullptr, &mod) != VK_SUCCESS) return VK_NULL_HANDLE;
    return mod;
}

} // namespace sc
