#include "rt_caps.h"

#include <cstdio>
#include <cstring>

namespace hr {

const char* rtRequestName(RtRequest r) {
    switch (r) {
        case RtRequest::On: return "on";
        case RtRequest::Off: return "off";
        default: return "auto";
    }
}

const char* rtPathName(RtPath p) { return p == RtPath::RayQuery ? "ray tracing (ray queries)" : "raster"; }

bool parseRtRequest(const char* text, RtRequest& out) {
    if (!text) return false;
    if (std::strcmp(text, "auto") == 0) { out = RtRequest::Auto; return true; }
    if (std::strcmp(text, "on") == 0) { out = RtRequest::On; return true; }
    if (std::strcmp(text, "off") == 0) { out = RtRequest::Off; return true; }
    return false;
}

bool simulateMissing(RtCaps& c, const std::string& name) {
    if (name == "extension-as") c.extAccelerationStructure = false;
    else if (name == "extension-rq") c.extRayQuery = false;
    else if (name == "extension-dho") c.extDeferredHostOperations = false;
    else if (name == "feature-bda") c.featBufferDeviceAddress = false;
    else if (name == "feature-as") c.featAccelerationStructure = false;
    else if (name == "feature-rq") c.featRayQuery = false;
    else if (name == "limits") c.maxInstanceCount = 16;
    else if (name == "memory") c.memoryBudgetBytes = 8ull << 20;
    else if (name == "procedures") c.deviceProcedures = false;
    else if (name == "shaders") c.shadersPresent = false;
    else return false;
    return true;
}

RtDecision decideRt(RtRequest request, const RtCaps& c, const RtNeeds& n, int stage) {
    RtDecision d;
    d.requested = request;
    d.effective = RtPath::Raster;
    if (request == RtRequest::Off) {
        d.reason = "ray tracing is switched off (requested: off)";
        return d;
    }
    const char* missing = nullptr;
    char buf[200];
    if (!c.queried) missing = "the device was not probed for ray tracing";
    else if (!c.api13) missing = "the device does not support Vulkan 1.3";
    else if (!c.extAccelerationStructure) missing = "extension VK_KHR_acceleration_structure is not available";
    else if (!c.extRayQuery) missing = "extension VK_KHR_ray_query is not available";
    else if (!c.extDeferredHostOperations) missing = "extension VK_KHR_deferred_host_operations (required by acceleration structures) is not available";
    else if (!c.featBufferDeviceAddress) missing = "feature bufferDeviceAddress is not supported";
    else if (!c.featAccelerationStructure) missing = "feature accelerationStructure is not supported";
    else if (!c.featRayQuery) missing = "feature rayQuery is not supported";
    else if (c.maxInstanceCount < 64 || c.maxGeometryCount < 4 || c.maxPrimitiveCount < (1u << 16)) missing = "the acceleration-structure limits of the device are too small";
    if (!missing && stage >= 1) {
        if (!c.deviceProcedures) missing = "the driver did not provide the acceleration-structure procedures";
        else if (!c.shadersPresent) missing = "the ray-tracing shader binaries (*_rt.frag.spv) were not found";
        else if (n.instances > c.maxInstanceCount || n.geometriesPerBlas > c.maxGeometryCount || n.largestBlasPrimitives > c.maxPrimitiveCount) {
            std::snprintf(buf, sizeof(buf), "the scene exceeds the device limits (%llu instances, %llu triangles in the largest structure)", static_cast<unsigned long long>(n.instances),
                          static_cast<unsigned long long>(n.largestBlasPrimitives));
            missing = buf;
        } else if (n.memoryBytes > 0 && c.memoryBudgetBytes > 0 && n.memoryBytes + (192ull << 20) > c.memoryBudgetBytes) {
            std::snprintf(buf, sizeof(buf), "not enough free GPU memory for the acceleration structures (%llu MB needed, %llu MB free)", static_cast<unsigned long long>(n.memoryBytes >> 20),
                          static_cast<unsigned long long>(c.memoryBudgetBytes >> 20));
            missing = buf;
        }
    }
    if (missing) {
        d.warn = request == RtRequest::On;
        d.reason = std::string(request == RtRequest::On ? "ray tracing was requested but is not possible: " : "raster fallback: ") + missing;
        return d;
    }
    d.effective = RtPath::RayQuery;
    d.reason = stage >= 1 ? "hardware ray tracing active (VK_KHR_ray_query)" : "ray tracing supported by the device";
    return d;
}

}  // namespace hr
