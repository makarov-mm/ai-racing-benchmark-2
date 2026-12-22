#pragma once
#include "core/Types.h"
#include <string>

namespace sc {

struct RtCapabilityInfo {
    bool extAccelStruct = false;
    bool extRayQuery = false;
    bool extDeferredHostOps = false;
    bool extBufferDeviceAddress = false;
    bool featAccelStruct = false;
    bool featRayQuery = false;
    bool featBufferDeviceAddress = false;
    uint32_t minScratchAlignment = 128;

    bool fullySupported() const {
        return extAccelStruct && extRayQuery && extDeferredHostOps && extBufferDeviceAddress &&
               featAccelStruct && featRayQuery && featBufferDeviceAddress;
    }

    std::string missingSummary() const {
        std::string s;
        auto add = [&](const char* name) {
            if (!s.empty()) s += ", ";
            s += name;
        };
        if (!extAccelStruct || !featAccelStruct) add("VK_KHR_acceleration_structure");
        if (!extRayQuery || !featRayQuery) add("VK_KHR_ray_query");
        if (!extDeferredHostOps) add("VK_KHR_deferred_host_operations");
        if (!extBufferDeviceAddress || !featBufferDeviceAddress) add("VK_KHR_buffer_device_address");
        return s.empty() ? "None" : s;
    }
};

struct RtResolution {
    RtEffectiveMode effective = RtEffectiveMode::RasterFallback;
    bool enableRtDeviceFeatures = false;
    bool warnUserFallback = false;
    std::string reason;
};

// Authoritative RT mode resolver shared by VulkanContext, Graphics menu, and headless tests.
// Guarantees strict separation when RtModeRequest::Off (never requests RT extensions) and
// explicit English fallback reason when hardware RT is unsupported or simulated unavailable.
inline RtResolution resolveRtPolicy(RtModeRequest requested,
                                    const RtCapabilityInfo& hwCaps,
                                    bool simulateNoRt)
{
    RtResolution res;
    if (requested == RtModeRequest::Off) {
        res.effective = RtEffectiveMode::RasterFallback;
        res.enableRtDeviceFeatures = false;
        res.warnUserFallback = false;
        res.reason = "Disabled by user (--rt off); raster fallback active";
        return res;
    }

    if (simulateNoRt) {
        res.effective = RtEffectiveMode::RasterFallback;
        res.enableRtDeviceFeatures = false;
        res.warnUserFallback = (requested == RtModeRequest::On);
        res.reason = "Hardware RT simulated unavailable (--simulate-no-rt); raster fallback active";
        return res;
    }

    if (!hwCaps.fullySupported()) {
        res.effective = RtEffectiveMode::RasterFallback;
        res.enableRtDeviceFeatures = false;
        res.warnUserFallback = (requested == RtModeRequest::On);
        res.reason = "GPU/driver missing " + hwCaps.missingSummary() + "; raster fallback active";
        return res;
    }

    res.effective = RtEffectiveMode::HardwareRT;
    res.enableRtDeviceFeatures = true;
    res.warnUserFallback = false;
    res.reason = (requested == RtModeRequest::On)
        ? "Hardware Vulkan ray-query reflections active (--rt on)"
        : "Hardware Vulkan ray-query reflections active (--rt auto)";
    return res;
}

} // namespace sc
