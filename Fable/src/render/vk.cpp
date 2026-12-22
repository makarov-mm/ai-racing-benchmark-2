#include "vk.h"

#include <algorithm>
#include <cstdio>
#include <cstring>

#include "../core/log.h"

namespace hr {
namespace {

VKAPI_ATTR VkBool32 VKAPI_CALL debugCallback(VkDebugUtilsMessageSeverityFlagBitsEXT severity, VkDebugUtilsMessageTypeFlagsEXT, const VkDebugUtilsMessengerCallbackDataEXT* data,
                                             void* user) {
    Gpu* gpu = static_cast<Gpu*>(user);
    if (severity & (VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT | VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT)) {
        gpu->validationMessages++;
        if (gpu->validationMessages <= 200)
            logf("[vulkan %s] %s", (severity & VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT) ? "ERROR" : "warning", data->pMessage);
    }
    return VK_FALSE;
}

void layoutAccess(VkImageLayout l, VkPipelineStageFlags2& stage, VkAccessFlags2& access) {
    switch (l) {
        case VK_IMAGE_LAYOUT_UNDEFINED: stage = VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT; access = 0; break;
        case VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL:
            stage = VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT;
            access = VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT | VK_ACCESS_2_COLOR_ATTACHMENT_READ_BIT;
            break;
        case VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL:
            stage = VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT;
            access = VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT | VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT;
            break;
        case VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL:
            stage = VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT;
            access = VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT | VK_ACCESS_2_SHADER_SAMPLED_READ_BIT;
            break;
        case VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL:
            stage = VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_2_VERTEX_SHADER_BIT;
            access = VK_ACCESS_2_SHADER_SAMPLED_READ_BIT;
            break;
        case VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL: stage = VK_PIPELINE_STAGE_2_TRANSFER_BIT; access = VK_ACCESS_2_TRANSFER_READ_BIT; break;
        case VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL: stage = VK_PIPELINE_STAGE_2_TRANSFER_BIT; access = VK_ACCESS_2_TRANSFER_WRITE_BIT; break;
        case VK_IMAGE_LAYOUT_PRESENT_SRC_KHR: stage = VK_PIPELINE_STAGE_2_BOTTOM_OF_PIPE_BIT; access = 0; break;
        default: stage = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT; access = 0; break;
    }
}

}  // namespace

// ------------------------------------------------------------------------------------------
bool Gpu::init(const InitInfo& info, std::string& error) {
    // ---- instance
    uint32_t apiVersion = VK_API_VERSION_1_0;
    vkEnumerateInstanceVersion(&apiVersion);
    if (apiVersion < VK_API_VERSION_1_3) {
        error = "The installed Vulkan loader is older than 1.3. Please update the graphics driver.";
        return false;
    }
    std::vector<const char*> layers;
    std::vector<const char*> exts = info.instanceExtensions;
    hasSurfaceExt_ = !exts.empty();
    if (info.validation) {
        uint32_t n = 0;
        vkEnumerateInstanceLayerProperties(&n, nullptr);
        std::vector<VkLayerProperties> avail(n);
        vkEnumerateInstanceLayerProperties(&n, avail.data());
        for (const auto& l : avail)
            if (std::strcmp(l.layerName, "VK_LAYER_KHRONOS_validation") == 0) validationActive = true;
        uint32_t ne = 0;
        vkEnumerateInstanceExtensionProperties(nullptr, &ne, nullptr);
        std::vector<VkExtensionProperties> ee(ne);
        vkEnumerateInstanceExtensionProperties(nullptr, &ne, ee.data());
        bool hasDebugUtils = false;
        for (const auto& e : ee)
            if (std::strcmp(e.extensionName, VK_EXT_DEBUG_UTILS_EXTENSION_NAME) == 0) hasDebugUtils = true;
        if (validationActive && hasDebugUtils) {
            layers.push_back("VK_LAYER_KHRONOS_validation");
            exts.push_back(VK_EXT_DEBUG_UTILS_EXTENSION_NAME);
        } else {
            validationActive = false;
            logf("Validation layers requested but not available on this system.");
        }
    }
    VkApplicationInfo app{VK_STRUCTURE_TYPE_APPLICATION_INFO};
    app.pApplicationName = "Halcyon Ridge";
    app.applicationVersion = VK_MAKE_VERSION(1, 0, 0);
    app.pEngineName = "hr";
    app.apiVersion = VK_API_VERSION_1_3;
    VkInstanceCreateInfo ici{VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO};
    ici.pApplicationInfo = &app;
    ici.enabledLayerCount = static_cast<uint32_t>(layers.size());
    ici.ppEnabledLayerNames = layers.data();
    ici.enabledExtensionCount = static_cast<uint32_t>(exts.size());
    ici.ppEnabledExtensionNames = exts.data();
    VkResult r = vkCreateInstance(&ici, nullptr, &instance);
    if (r != VK_SUCCESS) {
        error = "vkCreateInstance failed (" + std::to_string(r) + "). A Vulkan 1.3 capable driver is required.";
        return false;
    }
    if (validationActive) {
        VkDebugUtilsMessengerCreateInfoEXT mi{VK_STRUCTURE_TYPE_DEBUG_UTILS_MESSENGER_CREATE_INFO_EXT};
        mi.messageSeverity = VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT | VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT;
        mi.messageType = VK_DEBUG_UTILS_MESSAGE_TYPE_GENERAL_BIT_EXT | VK_DEBUG_UTILS_MESSAGE_TYPE_VALIDATION_BIT_EXT;
        mi.pfnUserCallback = debugCallback;
        mi.pUserData = this;
        auto fn = reinterpret_cast<PFN_vkCreateDebugUtilsMessengerEXT>(vkGetInstanceProcAddr(instance, "vkCreateDebugUtilsMessengerEXT"));
        if (fn) fn(instance, &mi, nullptr, &messenger_);
        logf("Vulkan validation layers enabled.");
    }
    if (info.createSurface) {
        surface = info.createSurface(instance);
        if (surface == VK_NULL_HANDLE) {
            error = "Could not create a Vulkan surface for the window.";
            return false;
        }
    }

    // ---- physical device: needs Vulkan 1.3, the required features and a graphics (+present) queue
    uint32_t count = 0;
    vkEnumeratePhysicalDevices(instance, &count, nullptr);
    std::vector<VkPhysicalDevice> devices(count);
    vkEnumeratePhysicalDevices(instance, &count, devices.data());
    int bestScore = -1;
    std::string why = "no Vulkan device found";
    for (VkPhysicalDevice pd : devices) {
        VkPhysicalDeviceProperties p;
        vkGetPhysicalDeviceProperties(pd, &p);
        if (p.apiVersion < VK_API_VERSION_1_3) { why = std::string(p.deviceName) + ": Vulkan 1.3 not supported"; continue; }
        VkPhysicalDeviceVulkan13Features f13{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_3_FEATURES};
        VkPhysicalDeviceFeatures2 f2{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2};
        f2.pNext = &f13;
        vkGetPhysicalDeviceFeatures2(pd, &f2);
        if (!f13.dynamicRendering || !f13.synchronization2) { why = std::string(p.deviceName) + ": dynamic rendering / synchronization2 missing"; continue; }
        if (!f2.features.shaderClipDistance || !f2.features.samplerAnisotropy) { why = std::string(p.deviceName) + ": clip distance or anisotropic filtering missing"; continue; }
        uint32_t qn = 0;
        vkGetPhysicalDeviceQueueFamilyProperties(pd, &qn, nullptr);
        std::vector<VkQueueFamilyProperties> qf(qn);
        vkGetPhysicalDeviceQueueFamilyProperties(pd, &qn, qf.data());
        int family = -1;
        for (uint32_t i = 0; i < qn; ++i) {
            if (!(qf[i].queueFlags & VK_QUEUE_GRAPHICS_BIT)) continue;
            if (surface != VK_NULL_HANDLE) {
                VkBool32 present = VK_FALSE;
                vkGetPhysicalDeviceSurfaceSupportKHR(pd, i, surface, &present);
                if (!present) continue;
            }
            family = static_cast<int>(i);
            break;
        }
        if (family < 0) { why = std::string(p.deviceName) + ": no graphics queue that can present"; continue; }
        int score = p.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU ? 3 : (p.deviceType == VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU ? 2 : 1);
        if (score > bestScore) {
            bestScore = score;
            phys = pd;
            queueFamily = static_cast<uint32_t>(family);
            props = p;
        }
    }
    if (phys == VK_NULL_HANDLE) {
        error = "No suitable GPU: " + why + ".";
        return false;
    }
    vkGetPhysicalDeviceMemoryProperties(phys, &memProps);
    gpuName = props.deviceName;
    {
        VkPhysicalDeviceVulkan12Properties p12{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_PROPERTIES};
        VkPhysicalDeviceProperties2 p2{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2};
        p2.pNext = &p12;
        vkGetPhysicalDeviceProperties2(phys, &p2);
        driverInfo = std::string(p12.driverName) + " " + p12.driverInfo;
    }
    maxAnisotropy = std::min(props.limits.maxSamplerAnisotropy, 16.0f);
    logf("GPU: %s (%s), Vulkan %u.%u.%u", gpuName.c_str(), driverInfo.c_str(), VK_API_VERSION_MAJOR(props.apiVersion), VK_API_VERSION_MINOR(props.apiVersion),
         VK_API_VERSION_PATCH(props.apiVersion));

    {   // timestamps for the GPU timings shown in the diagnostics
        uint32_t qn = 0;
        vkGetPhysicalDeviceQueueFamilyProperties(phys, &qn, nullptr);
        std::vector<VkQueueFamilyProperties> qf(qn);
        vkGetPhysicalDeviceQueueFamilyProperties(phys, &qn, qf.data());
        timestampPeriod = qf[queueFamily].timestampValidBits > 0 ? props.limits.timestampPeriod : 0.0f;
    }
    // ---- optional ray tracing: probed only when it was asked for
    std::vector<const char*> devExts;
    VkPhysicalDeviceVulkan12Features f12{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES};
    VkPhysicalDeviceAccelerationStructureFeaturesKHR fAs{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ACCELERATION_STRUCTURE_FEATURES_KHR};
    VkPhysicalDeviceRayQueryFeaturesKHR fRq{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_RAY_QUERY_FEATURES_KHR};
    rtCaps = RtCaps{};
    rtDevice = false;
    rtSimulateMissing = info.rtSimulateMissing;
    {
        uint32_t en = 0;
        vkEnumerateDeviceExtensionProperties(phys, nullptr, &en, nullptr);
        std::vector<VkExtensionProperties> avail(en);
        vkEnumerateDeviceExtensionProperties(phys, nullptr, &en, avail.data());
        auto has = [&](const char* name) {
            for (const auto& e : avail)
                if (std::strcmp(e.extensionName, name) == 0) return true;
            return false;
        };
        hasMemoryBudget_ = has(VK_EXT_MEMORY_BUDGET_EXTENSION_NAME);
        if (hasMemoryBudget_) devExts.push_back(VK_EXT_MEMORY_BUDGET_EXTENSION_NAME);
        if (info.rtRequest != RtRequest::Off) {
            RtCaps& c = rtCaps;
            c.queried = true;
            c.api13 = props.apiVersion >= VK_API_VERSION_1_3;
            c.extAccelerationStructure = has(VK_KHR_ACCELERATION_STRUCTURE_EXTENSION_NAME);
            c.extRayQuery = has(VK_KHR_RAY_QUERY_EXTENSION_NAME);
            c.extDeferredHostOperations = has(VK_KHR_DEFERRED_HOST_OPERATIONS_EXTENSION_NAME);
            // feature bits: the extension structures may only be chained when the extension exists
            VkPhysicalDeviceVulkan12Features q12{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES};
            VkPhysicalDeviceAccelerationStructureFeaturesKHR qAs{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ACCELERATION_STRUCTURE_FEATURES_KHR};
            VkPhysicalDeviceRayQueryFeaturesKHR qRq{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_RAY_QUERY_FEATURES_KHR};
            VkPhysicalDeviceFeatures2 q2{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2};
            q2.pNext = &q12;
            void** tail = &q12.pNext;
            if (c.extAccelerationStructure) { *tail = &qAs; tail = &qAs.pNext; }
            if (c.extRayQuery) { *tail = &qRq; tail = &qRq.pNext; }
            vkGetPhysicalDeviceFeatures2(phys, &q2);
            c.featBufferDeviceAddress = q12.bufferDeviceAddress == VK_TRUE;
            c.featAccelerationStructure = c.extAccelerationStructure && qAs.accelerationStructure == VK_TRUE;
            c.featRayQuery = c.extRayQuery && qRq.rayQuery == VK_TRUE;
            if (c.extAccelerationStructure) {
                VkPhysicalDeviceAccelerationStructurePropertiesKHR pAs{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ACCELERATION_STRUCTURE_PROPERTIES_KHR};
                VkPhysicalDeviceProperties2 p2{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2};
                p2.pNext = &pAs;
                vkGetPhysicalDeviceProperties2(phys, &p2);
                c.maxGeometryCount = pAs.maxGeometryCount;
                c.maxInstanceCount = pAs.maxInstanceCount;
                c.maxPrimitiveCount = pAs.maxPrimitiveCount;
                c.minScratchAlignment = pAs.minAccelerationStructureScratchOffsetAlignment;
            }
            c.memoryBudgetBytes = deviceLocalBudget();
            if (!info.rtSimulateMissing.empty()) {
                if (simulateMissing(c, info.rtSimulateMissing)) logf("Ray tracing: simulating a device without '%s'.", info.rtSimulateMissing.c_str());
                else logf("Ray tracing: unknown capability name '%s' ignored.", info.rtSimulateMissing.c_str());
            }
        }
        rtDecision = decideRt(info.rtRequest, rtCaps, RtNeeds{}, 0);
        if (rtDecision.effective == RtPath::RayQuery) {
            devExts.push_back(VK_KHR_ACCELERATION_STRUCTURE_EXTENSION_NAME);
            devExts.push_back(VK_KHR_RAY_QUERY_EXTENSION_NAME);
            devExts.push_back(VK_KHR_DEFERRED_HOST_OPERATIONS_EXTENSION_NAME);
            f12.bufferDeviceAddress = VK_TRUE;
            fAs.accelerationStructure = VK_TRUE;
            fRq.rayQuery = VK_TRUE;
            rtDevice = true;
        }
    }

    // ---- logical device
    float prio = 1.0f;
    VkDeviceQueueCreateInfo qci{VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO};
    qci.queueFamilyIndex = queueFamily;
    qci.queueCount = 1;
    qci.pQueuePriorities = &prio;
    VkPhysicalDeviceFeatures supported;
    vkGetPhysicalDeviceFeatures(phys, &supported);
    VkPhysicalDeviceVulkan13Features f13{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_3_FEATURES};
    f13.dynamicRendering = VK_TRUE;
    f13.synchronization2 = VK_TRUE;
    VkPhysicalDeviceFeatures2 f2{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2};
    f2.pNext = &f13;
    f2.features.samplerAnisotropy = VK_TRUE;
    f2.features.shaderClipDistance = VK_TRUE;
    f2.features.depthBiasClamp = supported.depthBiasClamp;
    f2.features.depthClamp = supported.depthClamp;
    if (rtDevice) {   // separate, optional part of the feature chain: absent in the raster-only device
        f13.pNext = &f12;
        f12.pNext = &fAs;
        fAs.pNext = &fRq;
    }
    if (surface != VK_NULL_HANDLE) devExts.push_back(VK_KHR_SWAPCHAIN_EXTENSION_NAME);
    VkDeviceCreateInfo dci{VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO};
    dci.pNext = &f2;
    dci.queueCreateInfoCount = 1;
    dci.pQueueCreateInfos = &qci;
    dci.enabledExtensionCount = static_cast<uint32_t>(devExts.size());
    dci.ppEnabledExtensionNames = devExts.data();
    r = vkCreateDevice(phys, &dci, nullptr, &dev);
    if (r != VK_SUCCESS && rtDevice) {
        // the ray-tracing device could not be created: the raster device must still work
        logf("Device creation with ray tracing failed (%d); creating the raster device instead.", static_cast<int>(r));
        rtDevice = false;
        rtCaps.featAccelerationStructure = false;
        rtDecision = decideRt(info.rtRequest, rtCaps, RtNeeds{}, 0);
        f13.pNext = nullptr;
        devExts.erase(std::remove_if(devExts.begin(), devExts.end(),
                                     [](const char* e) {
                                         return std::strcmp(e, VK_KHR_ACCELERATION_STRUCTURE_EXTENSION_NAME) == 0 || std::strcmp(e, VK_KHR_RAY_QUERY_EXTENSION_NAME) == 0 ||
                                                std::strcmp(e, VK_KHR_DEFERRED_HOST_OPERATIONS_EXTENSION_NAME) == 0;
                                     }),
                      devExts.end());
        dci.enabledExtensionCount = static_cast<uint32_t>(devExts.size());
        dci.ppEnabledExtensionNames = devExts.data();
        r = vkCreateDevice(phys, &dci, nullptr, &dev);
    }
    if (r != VK_SUCCESS) {
        error = "vkCreateDevice failed (" + std::to_string(r) + ").";
        return false;
    }
    rt = RtProcs{};
    if (rtDevice) {
        rt.create = reinterpret_cast<PFN_vkCreateAccelerationStructureKHR>(vkGetDeviceProcAddr(dev, "vkCreateAccelerationStructureKHR"));
        rt.destroy = reinterpret_cast<PFN_vkDestroyAccelerationStructureKHR>(vkGetDeviceProcAddr(dev, "vkDestroyAccelerationStructureKHR"));
        rt.buildSizes = reinterpret_cast<PFN_vkGetAccelerationStructureBuildSizesKHR>(vkGetDeviceProcAddr(dev, "vkGetAccelerationStructureBuildSizesKHR"));
        rt.cmdBuild = reinterpret_cast<PFN_vkCmdBuildAccelerationStructuresKHR>(vkGetDeviceProcAddr(dev, "vkCmdBuildAccelerationStructuresKHR"));
        rt.address = reinterpret_cast<PFN_vkGetAccelerationStructureDeviceAddressKHR>(vkGetDeviceProcAddr(dev, "vkGetAccelerationStructureDeviceAddressKHR"));
        rtCaps.deviceProcedures = rt.create && rt.destroy && rt.buildSizes && rt.cmdBuild && rt.address;
        if (info.rtSimulateMissing == "procedures") rtCaps.deviceProcedures = false;
    }
    logf("Ray tracing: requested %s; %s.", rtRequestName(info.rtRequest), rtDecision.reason.c_str());
    vkGetDeviceQueue(dev, queueFamily, 0, &queue);
    VkCommandPoolCreateInfo cpi{VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO};
    cpi.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
    cpi.queueFamilyIndex = queueFamily;
    vkCreateCommandPool(dev, &cpi, nullptr, &pool);
    return true;
}

VkDeviceAddress Gpu::bufferAddress(const GpuBuffer& b) const {
    VkBufferDeviceAddressInfo ai{VK_STRUCTURE_TYPE_BUFFER_DEVICE_ADDRESS_INFO};
    ai.buffer = b.buffer;
    return vkGetBufferDeviceAddress(dev, &ai);
}

uint64_t Gpu::deviceLocalBudget() const {
    VkPhysicalDeviceMemoryBudgetPropertiesEXT budget{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_MEMORY_BUDGET_PROPERTIES_EXT};
    VkPhysicalDeviceMemoryProperties2 mp{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_MEMORY_PROPERTIES_2};
    if (hasMemoryBudget_) mp.pNext = &budget;
    vkGetPhysicalDeviceMemoryProperties2(phys, &mp);
    uint64_t best = 0;
    for (uint32_t i = 0; i < mp.memoryProperties.memoryHeapCount; ++i) {
        if (!(mp.memoryProperties.memoryHeaps[i].flags & VK_MEMORY_HEAP_DEVICE_LOCAL_BIT)) continue;
        uint64_t freeBytes = mp.memoryProperties.memoryHeaps[i].size;
        if (hasMemoryBudget_) freeBytes = budget.heapBudget[i] > budget.heapUsage[i] ? budget.heapBudget[i] - budget.heapUsage[i] : 0;
        best = std::max(best, freeBytes);
    }
    return best;
}

void Gpu::shutdown() {
    if (dev) {
        vkDeviceWaitIdle(dev);
        destroySwapchain();
        for (MemBlock& b : blocks_) vkFreeMemory(dev, b.mem, nullptr);
        blocks_.clear();
        if (pool) vkDestroyCommandPool(dev, pool, nullptr);
        vkDestroyDevice(dev, nullptr);
        dev = VK_NULL_HANDLE;
        pool = VK_NULL_HANDLE;
        queue = VK_NULL_HANDLE;
    }
    if (instance) {
        if (surface) vkDestroySurfaceKHR(instance, surface, nullptr);
        if (messenger_) {
            auto fn = reinterpret_cast<PFN_vkDestroyDebugUtilsMessengerEXT>(vkGetInstanceProcAddr(instance, "vkDestroyDebugUtilsMessengerEXT"));
            if (fn) fn(instance, messenger_, nullptr);
        }
        vkDestroyInstance(instance, nullptr);
        instance = VK_NULL_HANDLE;
        surface = VK_NULL_HANDLE;
        messenger_ = VK_NULL_HANDLE;
    }
    // everything is back in its initial state: init() may be called again (the game does this when the
    // reflection mode is changed in the menu, because the two modes use differently created devices)
    phys = VK_NULL_HANDLE;
    rtDevice = false;
    rt = RtProcs{};
}

uint64_t Gpu::deviceLocalUsage() const {
    if (!hasMemoryBudget_ || !phys) return 0;
    VkPhysicalDeviceMemoryBudgetPropertiesEXT budget{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_MEMORY_BUDGET_PROPERTIES_EXT};
    VkPhysicalDeviceMemoryProperties2 mp{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_MEMORY_PROPERTIES_2};
    mp.pNext = &budget;
    vkGetPhysicalDeviceMemoryProperties2(phys, &mp);
    uint64_t used = 0;
    for (uint32_t i = 0; i < mp.memoryProperties.memoryHeapCount; ++i)
        if (mp.memoryProperties.memoryHeaps[i].flags & VK_MEMORY_HEAP_DEVICE_LOCAL_BIT) used += budget.heapUsage[i];
    return used;
}

// ------------------------------------------------------------------------------------------
const char* Gpu::presentModeName(VkPresentModeKHR m) {
    switch (m) {
        case VK_PRESENT_MODE_IMMEDIATE_KHR: return "IMMEDIATE (no vsync)";
        case VK_PRESENT_MODE_MAILBOX_KHR: return "MAILBOX (no tearing, uncapped)";
        case VK_PRESENT_MODE_FIFO_KHR: return "FIFO (vsync)";
        case VK_PRESENT_MODE_FIFO_RELAXED_KHR: return "FIFO_RELAXED";
        default: return "other";
    }
}

bool Gpu::createSwapchain(uint32_t width, uint32_t height, bool vsync, std::string& error) {
    VkSurfaceCapabilitiesKHR caps;
    if (vkGetPhysicalDeviceSurfaceCapabilitiesKHR(phys, surface, &caps) != VK_SUCCESS) {
        error = "surface capabilities query failed";
        return false;
    }
    VkExtent2D extent = caps.currentExtent;
    if (extent.width == 0xFFFFFFFFu) {
        extent.width = std::clamp(width, caps.minImageExtent.width, caps.maxImageExtent.width);
        extent.height = std::clamp(height, caps.minImageExtent.height, caps.maxImageExtent.height);
    }
    if (extent.width == 0 || extent.height == 0) {   // minimised: keep the old chain, render nothing
        error.clear();
        return false;
    }
    uint32_t n = 0;
    vkGetPhysicalDeviceSurfaceFormatsKHR(phys, surface, &n, nullptr);
    std::vector<VkSurfaceFormatKHR> formats(n);
    vkGetPhysicalDeviceSurfaceFormatsKHR(phys, surface, &n, formats.data());
    VkSurfaceFormatKHR chosen = formats[0];
    for (const auto& f : formats)
        if ((f.format == VK_FORMAT_B8G8R8A8_SRGB || f.format == VK_FORMAT_R8G8B8A8_SRGB) && f.colorSpace == VK_COLOR_SPACE_SRGB_NONLINEAR_KHR) { chosen = f; break; }
    vkGetPhysicalDeviceSurfacePresentModesKHR(phys, surface, &n, nullptr);
    std::vector<VkPresentModeKHR> modes(n);
    vkGetPhysicalDeviceSurfacePresentModesKHR(phys, surface, &n, modes.data());
    VkPresentModeKHR mode = VK_PRESENT_MODE_FIFO_KHR;
    if (!vsync) {
        bool imm = std::find(modes.begin(), modes.end(), VK_PRESENT_MODE_IMMEDIATE_KHR) != modes.end();
        bool mail = std::find(modes.begin(), modes.end(), VK_PRESENT_MODE_MAILBOX_KHR) != modes.end();
        mode = imm ? VK_PRESENT_MODE_IMMEDIATE_KHR : (mail ? VK_PRESENT_MODE_MAILBOX_KHR : VK_PRESENT_MODE_FIFO_KHR);
    }
    uint32_t imageCount = caps.minImageCount + 1;
    if (caps.maxImageCount > 0 && imageCount > caps.maxImageCount) imageCount = caps.maxImageCount;
    VkCompositeAlphaFlagBitsKHR alpha = VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR;
    if (!(caps.supportedCompositeAlpha & alpha)) {
        for (VkCompositeAlphaFlagBitsKHR a : {VK_COMPOSITE_ALPHA_INHERIT_BIT_KHR, VK_COMPOSITE_ALPHA_PRE_MULTIPLIED_BIT_KHR, VK_COMPOSITE_ALPHA_POST_MULTIPLIED_BIT_KHR})
            if (caps.supportedCompositeAlpha & a) { alpha = a; break; }
    }
    VkSwapchainCreateInfoKHR sci{VK_STRUCTURE_TYPE_SWAPCHAIN_CREATE_INFO_KHR};
    sci.surface = surface;
    sci.minImageCount = imageCount;
    sci.imageFormat = chosen.format;
    sci.imageColorSpace = chosen.colorSpace;
    sci.imageExtent = extent;
    sci.imageArrayLayers = 1;
    sci.imageUsage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | (caps.supportedUsageFlags & VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    sci.imageSharingMode = VK_SHARING_MODE_EXCLUSIVE;
    sci.preTransform = caps.currentTransform;
    sci.compositeAlpha = alpha;
    sci.presentMode = mode;
    sci.clipped = VK_TRUE;
    sci.oldSwapchain = swap.handle;
    VkSwapchainKHR handle = VK_NULL_HANDLE;
    VkResult r = vkCreateSwapchainKHR(dev, &sci, nullptr, &handle);
    if (r != VK_SUCCESS) {
        error = "vkCreateSwapchainKHR failed (" + std::to_string(r) + ")";
        return false;
    }
    // the old chain was retired by passing it as oldSwapchain; release its views and handle
    for (GpuImage& img : swap.images) vkDestroyImageView(dev, img.view, nullptr);
    if (swap.handle) vkDestroySwapchainKHR(dev, swap.handle, nullptr);
    swap.images.clear();
    swap.handle = handle;
    swap.format = chosen.format;
    swap.colorSpace = chosen.colorSpace;
    swap.presentMode = mode;
    swap.extent = extent;
    swap.srgbFormat = chosen.format == VK_FORMAT_B8G8R8A8_SRGB || chosen.format == VK_FORMAT_R8G8B8A8_SRGB;
    vkGetSwapchainImagesKHR(dev, handle, &n, nullptr);
    std::vector<VkImage> imgs(n);
    vkGetSwapchainImagesKHR(dev, handle, &n, imgs.data());
    for (VkImage im : imgs) {
        GpuImage g;
        g.image = im;
        g.format = chosen.format;
        g.width = extent.width;
        g.height = extent.height;
        g.external = true;
        g.view = createView(g, VK_IMAGE_VIEW_TYPE_2D, 0, 1, 0, 1);
        swap.images.push_back(g);
    }
    return true;
}

void Gpu::destroySwapchain() {
    if (!dev) return;
    for (GpuImage& img : swap.images) vkDestroyImageView(dev, img.view, nullptr);
    swap.images.clear();
    if (swap.handle) vkDestroySwapchainKHR(dev, swap.handle, nullptr);
    swap.handle = VK_NULL_HANDLE;
}

// ------------------------------------------------------------------------------------------
uint32_t Gpu::findMemoryType(uint32_t bits, VkMemoryPropertyFlags flags) const {
    for (uint32_t i = 0; i < memProps.memoryTypeCount; ++i)
        if ((bits & (1u << i)) && (memProps.memoryTypes[i].propertyFlags & flags) == flags) return i;
    return 0xFFFFFFFFu;
}

// Sub-allocates from large blocks (bump pointer; buffers and images use separate blocks so
// bufferImageGranularity never matters). Dedicated allocations are used for resizable targets.
bool Gpu::allocate(const VkMemoryRequirements& req, VkMemoryPropertyFlags flags, bool image, bool dedicated, VkDeviceMemory& mem, VkDeviceSize& offset, void** mapped,
                   bool deviceAddress) {
    uint32_t type = findMemoryType(req.memoryTypeBits, flags);
    if (type == 0xFFFFFFFFu && (flags & VK_MEMORY_PROPERTY_HOST_CACHED_BIT)) type = findMemoryType(req.memoryTypeBits, flags & ~static_cast<VkMemoryPropertyFlags>(VK_MEMORY_PROPERTY_HOST_CACHED_BIT));
    if (type == 0xFFFFFFFFu) return false;
    const bool host = (flags & VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT) != 0;
    if (dedicated) {
        VkMemoryAllocateInfo ai{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
        ai.allocationSize = req.size;
        ai.memoryTypeIndex = type;
        VkMemoryAllocateFlagsInfo fi{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_FLAGS_INFO};
        fi.flags = VK_MEMORY_ALLOCATE_DEVICE_ADDRESS_BIT;
        if (deviceAddress) ai.pNext = &fi;
        if (vkAllocateMemory(dev, &ai, nullptr, &mem) != VK_SUCCESS) return false;
        offset = 0;
        if (host && mapped) vkMapMemory(dev, mem, 0, VK_WHOLE_SIZE, 0, mapped);
        return true;
    }
    for (MemBlock& b : blocks_) {
        if (b.type != type || b.image != image || (b.mapped != nullptr) != host) continue;
        VkDeviceSize start = (b.used + req.alignment - 1) / req.alignment * req.alignment;
        if (start + req.size <= b.size) {
            b.used = start + req.size;
            mem = b.mem;
            offset = start;
            if (mapped) *mapped = host ? static_cast<char*>(b.mapped) + start : nullptr;
            return true;
        }
    }
    MemBlock nb;
    nb.size = std::max<VkDeviceSize>(req.size, 96ull << 20);
    nb.type = type;
    nb.image = image;
    VkMemoryAllocateInfo ai{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    ai.allocationSize = nb.size;
    ai.memoryTypeIndex = type;
    if (vkAllocateMemory(dev, &ai, nullptr, &nb.mem) != VK_SUCCESS) {
        nb.size = req.size;   // a smaller block may still fit on a tight heap
        ai.allocationSize = nb.size;
        if (vkAllocateMemory(dev, &ai, nullptr, &nb.mem) != VK_SUCCESS) return false;
    }
    if (host) vkMapMemory(dev, nb.mem, 0, VK_WHOLE_SIZE, 0, &nb.mapped);
    nb.used = req.size;
    mem = nb.mem;
    offset = 0;
    if (mapped) *mapped = nb.mapped;
    blocks_.push_back(nb);
    return true;
}

GpuBuffer Gpu::createBuffer(VkDeviceSize size, VkBufferUsageFlags usage, bool hostVisible, bool dedicated) {
    GpuBuffer b;
    b.size = size;
    b.dedicated = dedicated;
    VkBufferCreateInfo bi{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    bi.size = size;
    bi.usage = usage;
    bi.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    vkCreateBuffer(dev, &bi, nullptr, &b.buffer);
    VkMemoryRequirements req;
    vkGetBufferMemoryRequirements(dev, b.buffer, &req);
    VkMemoryPropertyFlags flags = hostVisible ? (VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT) : VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT;
    const bool address = (usage & VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT) != 0;   // such buffers get their own allocation with the address flag
    if (address) b.dedicated = dedicated = true;
    if (!allocate(req, flags, false, dedicated, b.memory, b.offset, &b.mapped, address)) {
        logf("Out of GPU memory allocating a %llu byte buffer.", static_cast<unsigned long long>(size));
        return b;
    }
    vkBindBufferMemory(dev, b.buffer, b.memory, b.offset);
    return b;
}

void Gpu::destroyBuffer(GpuBuffer& b) {
    if (b.buffer) vkDestroyBuffer(dev, b.buffer, nullptr);
    if (b.dedicated && b.memory) vkFreeMemory(dev, b.memory, nullptr);
    b = GpuBuffer{};
}

GpuBuffer Gpu::uploadBuffer(const void* data, VkDeviceSize size, VkBufferUsageFlags usage) {
    GpuBuffer staging = createBuffer(size, VK_BUFFER_USAGE_TRANSFER_SRC_BIT, true, true);
    std::memcpy(staging.mapped, data, static_cast<size_t>(size));
    GpuBuffer dst = createBuffer(size, usage | VK_BUFFER_USAGE_TRANSFER_DST_BIT, false);
    VkCommandBuffer cmd = beginOneTime();
    VkBufferCopy region{0, 0, size};
    vkCmdCopyBuffer(cmd, staging.buffer, dst.buffer, 1, &region);
    endOneTime(cmd);
    destroyBuffer(staging);
    return dst;
}

VkImageView Gpu::createView(const GpuImage& img, VkImageViewType type, uint32_t baseMip, uint32_t mipCount, uint32_t baseLayer, uint32_t layerCount) {
    VkImageViewCreateInfo vi{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
    vi.image = img.image;
    vi.viewType = type;
    vi.format = img.format;
    vi.subresourceRange = {img.aspect, baseMip, mipCount, baseLayer, layerCount};
    VkImageView v = VK_NULL_HANDLE;
    vkCreateImageView(dev, &vi, nullptr, &v);
    return v;
}

GpuImage Gpu::createImage(const ImageDesc& d) {
    GpuImage img;
    img.format = d.format;
    img.width = d.width;
    img.height = d.height;
    img.mips = d.mips;
    img.layers = d.cube ? 6 : d.layers;
    img.dedicated = d.dedicated;
    const bool depth = d.format == VK_FORMAT_D32_SFLOAT || d.format == VK_FORMAT_D16_UNORM;
    img.aspect = depth ? VK_IMAGE_ASPECT_DEPTH_BIT : VK_IMAGE_ASPECT_COLOR_BIT;
    VkImageCreateInfo ii{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
    ii.imageType = VK_IMAGE_TYPE_2D;
    ii.format = d.format;
    ii.extent = {d.width, d.height, 1};
    ii.mipLevels = d.mips;
    ii.arrayLayers = img.layers;
    ii.samples = VK_SAMPLE_COUNT_1_BIT;
    ii.tiling = VK_IMAGE_TILING_OPTIMAL;
    ii.usage = d.usage;
    ii.flags = d.cube ? VK_IMAGE_CREATE_CUBE_COMPATIBLE_BIT : 0;
    ii.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    vkCreateImage(dev, &ii, nullptr, &img.image);
    VkMemoryRequirements req;
    vkGetImageMemoryRequirements(dev, img.image, &req);
    VkDeviceSize offset = 0;
    if (!allocate(req, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, true, d.dedicated, img.memory, offset, nullptr)) {
        logf("Out of GPU memory allocating a %ux%u image.", d.width, d.height);
        return img;
    }
    vkBindImageMemory(dev, img.image, img.memory, offset);
    VkImageViewType vt = d.cube ? VK_IMAGE_VIEW_TYPE_CUBE : ((img.layers > 1 || d.arrayView) ? VK_IMAGE_VIEW_TYPE_2D_ARRAY : VK_IMAGE_VIEW_TYPE_2D);
    img.view = createView(img, vt, 0, d.mips, 0, img.layers);
    return img;
}

void Gpu::destroyImage(GpuImage& img) {
    if (img.view) vkDestroyImageView(dev, img.view, nullptr);
    if (!img.external) {
        if (img.image) vkDestroyImage(dev, img.image, nullptr);
        if (img.dedicated && img.memory) vkFreeMemory(dev, img.memory, nullptr);
    }
    img = GpuImage{};
}

void Gpu::uploadImage(GpuImage& img, const std::vector<std::vector<uint8_t>>& mips, uint32_t bytesPerPixel) {
    VkDeviceSize total = 0;
    for (const auto& m : mips) total += m.size();
    GpuBuffer staging = createBuffer(total, VK_BUFFER_USAGE_TRANSFER_SRC_BIT, true, true);
    std::vector<VkBufferImageCopy> regions;
    VkDeviceSize off = 0;
    for (uint32_t m = 0; m < mips.size(); ++m) {
        std::memcpy(static_cast<char*>(staging.mapped) + off, mips[m].data(), mips[m].size());
        VkBufferImageCopy rg{};
        rg.bufferOffset = off;
        rg.imageSubresource = {img.aspect, m, 0, img.layers};
        rg.imageExtent = {std::max(1u, img.width >> m), std::max(1u, img.height >> m), 1};
        regions.push_back(rg);
        off += mips[m].size();
    }
    (void)bytesPerPixel;
    VkCommandBuffer cmd = beginOneTime();
    transition(cmd, img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL);
    vkCmdCopyBufferToImage(cmd, staging.buffer, img.image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, static_cast<uint32_t>(regions.size()), regions.data());
    transition(cmd, img, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
    endOneTime(cmd);
    destroyBuffer(staging);
}

VkSampler Gpu::createSampler(VkFilter filter, VkSamplerMipmapMode mip, VkSamplerAddressMode address, float anisotropy, bool compare, float maxLod) {
    VkSamplerCreateInfo si{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
    si.magFilter = filter;
    si.minFilter = filter;
    si.mipmapMode = mip;
    si.addressModeU = si.addressModeV = si.addressModeW = address;
    si.anisotropyEnable = anisotropy > 1.0f ? VK_TRUE : VK_FALSE;
    si.maxAnisotropy = std::min(anisotropy, maxAnisotropy);
    si.compareEnable = compare ? VK_TRUE : VK_FALSE;
    si.compareOp = VK_COMPARE_OP_LESS_OR_EQUAL;
    si.minLod = 0.0f;
    si.maxLod = maxLod;
    si.borderColor = VK_BORDER_COLOR_FLOAT_OPAQUE_WHITE;
    VkSampler s = VK_NULL_HANDLE;
    vkCreateSampler(dev, &si, nullptr, &s);
    return s;
}

bool Gpu::formatSupports(VkFormat f, VkFormatFeatureFlags features) const {
    VkFormatProperties p;
    vkGetPhysicalDeviceFormatProperties(phys, f, &p);
    return (p.optimalTilingFeatures & features) == features;
}

// ------------------------------------------------------------------------------------------
VkCommandBuffer Gpu::beginOneTime() {
    VkCommandBufferAllocateInfo ai{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
    ai.commandPool = pool;
    ai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    ai.commandBufferCount = 1;
    VkCommandBuffer cmd;
    vkAllocateCommandBuffers(dev, &ai, &cmd);
    VkCommandBufferBeginInfo bi{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
    bi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    vkBeginCommandBuffer(cmd, &bi);
    return cmd;
}

void Gpu::endOneTime(VkCommandBuffer cmd) {
    vkEndCommandBuffer(cmd);
    VkSubmitInfo si{VK_STRUCTURE_TYPE_SUBMIT_INFO};
    si.commandBufferCount = 1;
    si.pCommandBuffers = &cmd;
    vkQueueSubmit(queue, 1, &si, VK_NULL_HANDLE);
    vkQueueWaitIdle(queue);   // start-up / resize only, never per frame
    vkFreeCommandBuffers(dev, pool, 1, &cmd);
}

void Gpu::transitionRange(VkCommandBuffer cmd, const GpuImage& img, VkImageLayout oldLayout, VkImageLayout newLayout, uint32_t baseMip, uint32_t mipCount, uint32_t baseLayer,
                          uint32_t layerCount) {
    VkImageMemoryBarrier2 b{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2};
    layoutAccess(oldLayout, b.srcStageMask, b.srcAccessMask);
    layoutAccess(newLayout, b.dstStageMask, b.dstAccessMask);
    b.oldLayout = oldLayout;
    b.newLayout = newLayout;
    b.srcQueueFamilyIndex = b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    b.image = img.image;
    b.subresourceRange = {img.aspect, baseMip, mipCount, baseLayer, layerCount};
    VkDependencyInfo di{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
    di.imageMemoryBarrierCount = 1;
    di.pImageMemoryBarriers = &b;
    vkCmdPipelineBarrier2(cmd, &di);
}

void Gpu::transition(VkCommandBuffer cmd, GpuImage& img, VkImageLayout newLayout) {
    if (img.layout == newLayout) return;
    transitionRange(cmd, img, img.layout, newLayout, 0, VK_REMAINING_MIP_LEVELS, 0, VK_REMAINING_ARRAY_LAYERS);
    img.layout = newLayout;
}

// ------------------------------------------------------------------------------------------
VkShaderModule Gpu::loadShader(const std::string& path, std::string& error) {
    FILE* f = std::fopen(path.c_str(), "rb");
    if (!f) {
        error = "Shader file not found: " + path;
        return VK_NULL_HANDLE;
    }
    std::fseek(f, 0, SEEK_END);
    long size = std::ftell(f);
    std::fseek(f, 0, SEEK_SET);
    std::vector<uint32_t> code(static_cast<size_t>(size + 3) / 4);
    size_t rd = std::fread(code.data(), 1, static_cast<size_t>(size), f);
    std::fclose(f);
    if (rd != static_cast<size_t>(size) || size < 20 || code[0] != 0x07230203u) {
        error = "Shader file is not valid SPIR-V: " + path;
        return VK_NULL_HANDLE;
    }
    VkShaderModuleCreateInfo ci{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    ci.codeSize = static_cast<size_t>(size);
    ci.pCode = code.data();
    VkShaderModule m = VK_NULL_HANDLE;
    if (vkCreateShaderModule(dev, &ci, nullptr, &m) != VK_SUCCESS) error = "vkCreateShaderModule failed: " + path;
    return m;
}

VkDescriptorSetLayout Gpu::createSetLayout(const std::vector<VkDescriptorSetLayoutBinding>& bindings) {
    VkDescriptorSetLayoutCreateInfo ci{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    ci.bindingCount = static_cast<uint32_t>(bindings.size());
    ci.pBindings = bindings.data();
    VkDescriptorSetLayout l = VK_NULL_HANDLE;
    vkCreateDescriptorSetLayout(dev, &ci, nullptr, &l);
    return l;
}

VkPipeline Gpu::createPipeline(const PipelineDesc& d) {
    VkPipelineShaderStageCreateInfo stages[2]{};
    uint32_t stageCount = 0;
    stages[stageCount] = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
    stages[stageCount].stage = VK_SHADER_STAGE_VERTEX_BIT;
    stages[stageCount].module = d.vs;
    stages[stageCount].pName = "main";
    ++stageCount;
    if (d.fs) {
        stages[stageCount] = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
        stages[stageCount].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
        stages[stageCount].module = d.fs;
        stages[stageCount].pName = "main";
        ++stageCount;
    }
    VkPipelineVertexInputStateCreateInfo vin{VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO};
    vin.vertexBindingDescriptionCount = static_cast<uint32_t>(d.bindings.size());
    vin.pVertexBindingDescriptions = d.bindings.data();
    vin.vertexAttributeDescriptionCount = static_cast<uint32_t>(d.attributes.size());
    vin.pVertexAttributeDescriptions = d.attributes.data();
    VkPipelineInputAssemblyStateCreateInfo ia{VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO};
    ia.topology = d.topology;
    VkPipelineViewportStateCreateInfo vp{VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO};
    vp.viewportCount = 1;
    vp.scissorCount = 1;
    VkPipelineRasterizationStateCreateInfo rs{VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO};
    rs.polygonMode = VK_POLYGON_MODE_FILL;
    rs.cullMode = VK_CULL_MODE_BACK_BIT;            // dynamic
    rs.frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE; // dynamic
    rs.lineWidth = 1.0f;
    rs.depthBiasEnable = d.depthBias ? VK_TRUE : VK_FALSE;
    rs.depthClampEnable = d.depthClamp ? VK_TRUE : VK_FALSE;
    VkPipelineMultisampleStateCreateInfo ms{VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO};
    ms.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;
    VkPipelineDepthStencilStateCreateInfo ds{VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO};
    ds.depthTestEnable = d.depthTest ? VK_TRUE : VK_FALSE;
    ds.depthWriteEnable = d.depthWrite ? VK_TRUE : VK_FALSE;
    ds.depthCompareOp = d.depthCompare;
    VkPipelineColorBlendAttachmentState att{};
    att.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT | VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
    switch (d.blend) {
        case BlendMode::Alpha:
            att.blendEnable = VK_TRUE;
            att.srcColorBlendFactor = VK_BLEND_FACTOR_SRC_ALPHA;
            att.dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
            att.srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
            att.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
            break;
        case BlendMode::Premultiplied:
            att.blendEnable = VK_TRUE;
            att.srcColorBlendFactor = VK_BLEND_FACTOR_ONE;
            att.dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
            att.srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
            att.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
            break;
        case BlendMode::Additive:
            att.blendEnable = VK_TRUE;
            att.srcColorBlendFactor = VK_BLEND_FACTOR_ONE;
            att.dstColorBlendFactor = VK_BLEND_FACTOR_ONE;
            att.srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
            att.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
            break;
        default: break;
    }
    att.colorBlendOp = att.alphaBlendOp = VK_BLEND_OP_ADD;
    VkPipelineColorBlendStateCreateInfo cb{VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO};
    cb.attachmentCount = d.colorFormat != VK_FORMAT_UNDEFINED ? 1u : 0u;
    cb.pAttachments = &att;
    std::vector<VkDynamicState> dyn = {VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR, VK_DYNAMIC_STATE_CULL_MODE, VK_DYNAMIC_STATE_FRONT_FACE};
    if (d.depthBias) dyn.push_back(VK_DYNAMIC_STATE_DEPTH_BIAS);
    VkPipelineDynamicStateCreateInfo dynState{VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO};
    dynState.dynamicStateCount = static_cast<uint32_t>(dyn.size());
    dynState.pDynamicStates = dyn.data();
    VkPipelineRenderingCreateInfo rend{VK_STRUCTURE_TYPE_PIPELINE_RENDERING_CREATE_INFO};
    rend.colorAttachmentCount = d.colorFormat != VK_FORMAT_UNDEFINED ? 1u : 0u;
    rend.pColorAttachmentFormats = &d.colorFormat;
    rend.depthAttachmentFormat = d.depthFormat;
    VkGraphicsPipelineCreateInfo ci{VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO};
    ci.pNext = &rend;
    ci.stageCount = stageCount;
    ci.pStages = stages;
    ci.pVertexInputState = &vin;
    ci.pInputAssemblyState = &ia;
    ci.pViewportState = &vp;
    ci.pRasterizationState = &rs;
    ci.pMultisampleState = &ms;
    ci.pDepthStencilState = &ds;
    ci.pColorBlendState = &cb;
    ci.pDynamicState = &dynState;
    ci.layout = d.layout;
    VkPipeline p = VK_NULL_HANDLE;
    VkResult r = vkCreateGraphicsPipelines(dev, VK_NULL_HANDLE, 1, &ci, nullptr, &p);
    if (r != VK_SUCCESS) logf("vkCreateGraphicsPipelines failed (%d)", static_cast<int>(r));
    return p;
}

}  // namespace hr
