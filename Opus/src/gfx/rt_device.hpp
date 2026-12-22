// Vulkan side of ray tracing: what the driver reports, the optional feature chain of the logical device and the entry points.
// With --rt off nothing here is called.
#pragma once

#include <vulkan/vulkan_core.h>

#include <array>

#include "gfx/rt_support.hpp"

namespace kromka::gfx {

inline constexpr std::array kRayTracingExtensions{VK_KHR_ACCELERATION_STRUCTURE_EXTENSION_NAME, VK_KHR_RAY_QUERY_EXTENSION_NAME, VK_KHR_DEFERRED_HOST_OPERATIONS_EXTENSION_NAME};

// Asks the driver without creating anything.
RtProbe probeRayTracing(VkPhysicalDevice gpu);

// Features that are added to the chain of the raster device. bufferDeviceAddress belongs to the shared Vulkan 1.2 structure.
struct RayTracingFeatures {
    VkPhysicalDeviceAccelerationStructureFeaturesKHR structures{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ACCELERATION_STRUCTURE_FEATURES_KHR};
    VkPhysicalDeviceRayQueryFeaturesKHR queries{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_RAY_QUERY_FEATURES_KHR};

    void* link(void* next) {
        structures.pNext = &queries;
        queries.pNext = next;
        return &structures;
    }
};

// Entry points of VK_KHR_acceleration_structure. Ray queries themselves live in the shaders.
struct RayTracingApi {
    PFN_vkCreateAccelerationStructureKHR create{};
    PFN_vkDestroyAccelerationStructureKHR destroy{};
    PFN_vkGetAccelerationStructureBuildSizesKHR buildSizes{};
    PFN_vkGetAccelerationStructureDeviceAddressKHR address{};
    PFN_vkCmdBuildAccelerationStructuresKHR build{};
    PFN_vkCmdCopyAccelerationStructureKHR copy{};
    PFN_vkCmdWriteAccelerationStructuresPropertiesKHR writeProperties{};
    VkDeviceSize scratchAlignment{1};

    static RayTracingApi load(VkDevice device, std::uint32_t scratchAlignment);
    bool complete() const { return create && destroy && buildSizes && address && build && copy && writeProperties; }
};

}  // namespace kromka::gfx
