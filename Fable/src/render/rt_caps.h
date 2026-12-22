// Selection of the reflection path: hardware ray tracing (inline ray queries) or the complete
// raster fallback. Pure logic without Vulkan types, so the automated tests can run it with
// simulated devices. The renderer fills RtCaps from what the driver reports.
#pragma once
#include <cstdint>
#include <string>

namespace hr {

enum class RtRequest { Auto, On, Off };       // --rt auto|on|off and the graphics menu
enum class RtPath { Raster, RayQuery };       // what actually runs

struct RtCaps {
    bool queried = false;                     // false when the request was "off": nothing was probed
    bool api13 = false;
    // extensions
    bool extAccelerationStructure = false, extRayQuery = false, extDeferredHostOperations = false;
    // feature bits
    bool featBufferDeviceAddress = false, featAccelerationStructure = false, featRayQuery = false;
    // limits and properties
    uint64_t maxGeometryCount = 0, maxInstanceCount = 0, maxPrimitiveCount = 0;
    uint32_t minScratchAlignment = 0;
    uint64_t memoryBudgetBytes = 0;           // free device-local memory (VK_EXT_memory_budget) or the heap size
    // after device creation
    bool deviceProcedures = false;            // every acceleration-structure entry point resolved
    bool shadersPresent = false;              // the *_rt.spv shader binaries were found
};

struct RtNeeds {                              // what the scene asks for (0 = not known yet)
    uint64_t instances = 0, geometriesPerBlas = 0, largestBlasPrimitives = 0, memoryBytes = 0;
};

struct RtDecision {
    RtRequest requested = RtRequest::Auto;
    RtPath effective = RtPath::Raster;
    bool warn = false;                        // "on" was requested but cannot be honoured
    std::string reason;                       // plain English, shown in the menu and written to the log
};

// 'stage': 0 = before device creation (extensions, features, limits), 1 = after it (procedures,
// shader binaries, memory for the scene).
RtDecision decideRt(RtRequest request, const RtCaps& caps, const RtNeeds& needs, int stage);

// Removes one capability, as if the hardware lacked it (option --rt-simulate-missing <name>).
// Names: extension-as, extension-rq, extension-dho, feature-bda, feature-as, feature-rq, limits,
// memory, procedures, shaders. Returns false for an unknown name.
bool simulateMissing(RtCaps& caps, const std::string& name);

const char* rtRequestName(RtRequest r);
const char* rtPathName(RtPath p);
bool parseRtRequest(const char* text, RtRequest& out);

}  // namespace hr
