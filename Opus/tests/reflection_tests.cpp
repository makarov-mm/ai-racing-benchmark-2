// Choice between ray-traced and raster reflections. The decision works on plain data, so any kind of hardware can be tested without a graphics card.
#include <set>

#include "checks.hpp"
#include "gfx/rt_support.hpp"

namespace kromka::testing {
namespace {

using namespace gfx;

RtProbe completeHardware() {
    RtProbe p;
    p.accelerationStructureExtension = p.rayQueryExtension = p.deferredHostOperationsExtension = true;
    p.bufferDeviceAddress = p.accelerationStructureFeature = p.rayQueryFeature = p.vertexFormat = true;
    p.maxGeometries = p.maxInstances = (1ull << 24) - 1;
    p.maxPrimitives = (1ull << 29) - 1;
    p.maxStructuresPerStage = 16;
    p.scratchAlignment = 128;
    p.freeMemory = 4ull << 30;
    return p;
}

}  // namespace

void testReflectionChoice() {
    section("Choice of the reflection mode");
    check(judge(completeHardware()).available, "complete hardware is accepted");
    check(!judge(RtProbe{}).available, "a driver without ray tracing is refused");

    // Every simulated defect that can be seen before the setup must lead to raster reflections with a reason of its own.
    std::set<std::string> reasons;
    std::string silent;
    int refused = 0, late = 0;
    for (const std::string_view defect : simulatedDefects()) {
        RtProbe p = completeHardware();
        check(applyDefect(p, defect), std::format("the defect '{}' can be simulated", defect));
        const RtVerdict v = judge(p);
        if (v.available) {
            ++late;  // shaders, build, device-lost: they fail later, inside the renderer
            continue;
        }
        ++refused;
        reasons.insert(v.reason);
        if (v.reason.empty()) silent += std::string(defect) + " ";
    }
    check(refused >= 8 && silent.empty(), std::format("{} defects are refused with a reason{}, {} appear only during the setup", refused, silent.empty() ? "" : ", silent: " + silent, late));
    check(reasons.size() == std::size_t(refused), std::format("{} different explanations", reasons.size()));
    RtProbe untouched = completeHardware();
    check(!applyDefect(untouched, "no-such-defect") && judge(untouched).available, "an unknown defect changes nothing");

    const RtNeeds needs;
    RtProbe edge = completeHardware();
    edge.maxGeometries = needs.geometries;
    edge.maxInstances = needs.instances;
    edge.maxPrimitives = needs.primitives;
    edge.freeMemory = needs.memory;
    check(judge(edge).available, "limits that are just sufficient are accepted");
    --edge.freeMemory;
    check(!judge(edge).available, "one byte less than the needed memory is refused");
    edge.freeMemory = 0;
    check(judge(edge).available, "a driver that does not report its free memory is not refused for that");
    edge.scratchAlignment = 96;
    check(!judge(edge).available, "a scratch alignment that is not a power of two is refused");

    check(parseRayTracingRequest("auto") == RayTracingRequest::Auto && parseRayTracingRequest("on") == RayTracingRequest::On && parseRayTracingRequest("off") == RayTracingRequest::Off,
          "--rt understands auto, on and off");
    check(!parseRayTracingRequest("ON!") && !parseRayTracingRequest(""), "--rt refuses everything else");
}

}  // namespace kromka::testing
