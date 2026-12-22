#include "gfx/rt_support.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <format>
#include <utility>

namespace kromka::gfx {

std::string_view name(RayTracingRequest request) {
    constexpr std::array<std::string_view, 3> names{"AUTO", "ON", "OFF"};
    return names[std::size_t(request)];
}

std::optional<RayTracingRequest> parseRayTracingRequest(std::string_view text) {
    if (text == "auto") return RayTracingRequest::Auto;
    if (text == "on") return RayTracingRequest::On;
    if (text == "off") return RayTracingRequest::Off;
    return std::nullopt;
}

RtVerdict judge(const RtProbe& p, const RtNeeds& needs) {
    const auto no = [](std::string reason) { return RtVerdict{false, std::move(reason)}; };
    if (!p.accelerationStructureExtension) return no("the driver has no VK_KHR_acceleration_structure");
    if (!p.rayQueryExtension) return no("the driver has no VK_KHR_ray_query");
    if (!p.deferredHostOperationsExtension) return no("the driver has no VK_KHR_deferred_host_operations");
    if (!p.accelerationStructureFeature) return no("the feature accelerationStructure is not supported");
    if (!p.rayQueryFeature) return no("the feature rayQuery is not supported");
    if (!p.bufferDeviceAddress) return no("the feature bufferDeviceAddress is not supported");
    if (!p.vertexFormat) return no("the structure builder cannot read R32G32B32_SFLOAT positions");
    if (p.maxGeometries < needs.geometries || p.maxInstances < needs.instances || p.maxPrimitives < needs.primitives)
        return no(std::format("the limits are too low: {} geometries, {} instances, {} primitives", p.maxGeometries, p.maxInstances, p.maxPrimitives));
    if (p.maxStructuresPerStage < 1) return no("no acceleration structure can be bound to a shader stage");
    if (!std::has_single_bit(p.scratchAlignment)) return no("the driver reports an invalid scratch alignment");
    if (!p.procedures) return no("the driver does not provide the entry points of the extensions");
    if (p.freeMemory != 0 && p.freeMemory < needs.memory) return no(std::format("not enough free video memory: {} MB, {} MB needed", p.freeMemory >> 20, needs.memory >> 20));
    return {true, {}};
}

namespace {

struct Defect {
    std::string_view name;
    void (*apply)(RtProbe&);
};
constexpr std::array kDefects{
    Defect{"extensions", [](RtProbe& p) { p.accelerationStructureExtension = p.rayQueryExtension = p.deferredHostOperationsExtension = false; }},
    Defect{"ray-query", [](RtProbe& p) { p.rayQueryExtension = false; }},
    Defect{"deferred-host", [](RtProbe& p) { p.deferredHostOperationsExtension = false; }},
    Defect{"features", [](RtProbe& p) { p.accelerationStructureFeature = p.rayQueryFeature = false; }},
    Defect{"device-address", [](RtProbe& p) { p.bufferDeviceAddress = false; }},
    Defect{"limits", [](RtProbe& p) { p.maxInstances = 1024; }},
    Defect{"procedures", [](RtProbe& p) { p.procedures = false; }},
    Defect{"memory", [](RtProbe& p) { p.freeMemory = 64ull << 20; }},
    // Failures after the check: the shader binaries are absent, or the setup stops half-way.
    Defect{"shaders", [](RtProbe&) {}},
    Defect{"build", [](RtProbe&) {}},
    // The device is lost after a few seconds of ray tracing.
    Defect{"device-lost", [](RtProbe&) {}},
};

}  // namespace

std::vector<std::string_view> simulatedDefects() {
    std::vector<std::string_view> names;
    for (const Defect& d : kDefects) names.push_back(d.name);
    return names;
}

bool applyDefect(RtProbe& probe, std::string_view defect) {
    const auto it = std::ranges::find(kDefects, defect, &Defect::name);
    if (it == kDefects.end()) return false;
    it->apply(probe);
    return true;
}

}  // namespace kromka::gfx
