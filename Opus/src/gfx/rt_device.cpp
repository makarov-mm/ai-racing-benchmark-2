#include "gfx/rt_device.hpp"

#include <algorithm>
#include <cstring>
#include <vector>

namespace kromka::gfx {

RtProbe probeRayTracing(VkPhysicalDevice gpu) {
    std::uint32_t count = 0;
    vkEnumerateDeviceExtensionProperties(gpu, nullptr, &count, nullptr);
    std::vector<VkExtensionProperties> extensions(count);
    vkEnumerateDeviceExtensionProperties(gpu, nullptr, &count, extensions.data());
    const auto has = [&](const char* name) { return std::ranges::any_of(extensions, [&](const VkExtensionProperties& e) { return std::strcmp(e.extensionName, name) == 0; }); };

    RtProbe probe;
    probe.accelerationStructureExtension = has(VK_KHR_ACCELERATION_STRUCTURE_EXTENSION_NAME);
    probe.rayQueryExtension = has(VK_KHR_RAY_QUERY_EXTENSION_NAME);
    probe.deferredHostOperationsExtension = has(VK_KHR_DEFERRED_HOST_OPERATIONS_EXTENSION_NAME);
    if (!probe.accelerationStructureExtension || !probe.rayQueryExtension) return probe;  // their structures may only be used when they exist

    RayTracingFeatures features;
    VkPhysicalDeviceVulkan12Features v12{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES};
    VkPhysicalDeviceFeatures2 supported{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2, features.link(&v12), {}};
    vkGetPhysicalDeviceFeatures2(gpu, &supported);
    probe.accelerationStructureFeature = features.structures.accelerationStructure == VK_TRUE;
    probe.rayQueryFeature = features.queries.rayQuery == VK_TRUE;
    probe.bufferDeviceAddress = v12.bufferDeviceAddress == VK_TRUE;

    VkPhysicalDeviceAccelerationStructurePropertiesKHR limits{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ACCELERATION_STRUCTURE_PROPERTIES_KHR};
    VkPhysicalDeviceProperties2 properties{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2, &limits, {}};
    vkGetPhysicalDeviceProperties2(gpu, &properties);
    probe.maxGeometries = limits.maxGeometryCount;
    probe.maxInstances = limits.maxInstanceCount;
    probe.maxPrimitives = limits.maxPrimitiveCount;
    probe.maxStructuresPerStage = limits.maxPerStageDescriptorAccelerationStructures;
    probe.scratchAlignment = limits.minAccelerationStructureScratchOffsetAlignment;

    VkFormatProperties format{};
    vkGetPhysicalDeviceFormatProperties(gpu, VK_FORMAT_R32G32B32_SFLOAT, &format);
    probe.vertexFormat = (format.bufferFeatures & VK_FORMAT_FEATURE_ACCELERATION_STRUCTURE_VERTEX_BUFFER_BIT_KHR) != 0;

    if (has(VK_EXT_MEMORY_BUDGET_EXTENSION_NAME)) {
        VkPhysicalDeviceMemoryBudgetPropertiesEXT budget{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_MEMORY_BUDGET_PROPERTIES_EXT};
        VkPhysicalDeviceMemoryProperties2 memory{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_MEMORY_PROPERTIES_2, &budget, {}};
        vkGetPhysicalDeviceMemoryProperties2(gpu, &memory);
        for (std::uint32_t i = 0; i < memory.memoryProperties.memoryHeapCount; ++i)
            if ((memory.memoryProperties.memoryHeaps[i].flags & VK_MEMORY_HEAP_DEVICE_LOCAL_BIT) != 0 && budget.heapBudget[i] > budget.heapUsage[i])
                probe.freeMemory = std::max<std::uint64_t>(probe.freeMemory, budget.heapBudget[i] - budget.heapUsage[i]);
    }
    return probe;
}

RayTracingApi RayTracingApi::load(VkDevice device, std::uint32_t alignment) {
    RayTracingApi api;
    const auto get = [&]<class F>(F& function, const char* name) { function = reinterpret_cast<F>(vkGetDeviceProcAddr(device, name)); };
    get(api.create, "vkCreateAccelerationStructureKHR");
    get(api.destroy, "vkDestroyAccelerationStructureKHR");
    get(api.buildSizes, "vkGetAccelerationStructureBuildSizesKHR");
    get(api.address, "vkGetAccelerationStructureDeviceAddressKHR");
    get(api.build, "vkCmdBuildAccelerationStructuresKHR");
    get(api.copy, "vkCmdCopyAccelerationStructureKHR");
    get(api.writeProperties, "vkCmdWriteAccelerationStructuresPropertiesKHR");
    api.scratchAlignment = std::max(alignment, 1u);
    return api;
}

}  // namespace kromka::gfx
