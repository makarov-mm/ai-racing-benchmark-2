// Decides whether hardware ray tracing can be used. The decision works on plain data without Vulkan types,
// so every missing capability can be simulated in the game and tested without a graphics card.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace kromka::gfx {

// What the player asked for with --rt or in the menu.
enum class RayTracingRequest : std::uint8_t { Auto, On, Off };
std::string_view name(RayTracingRequest request);
std::optional<RayTracingRequest> parseRayTracingRequest(std::string_view text);

// Everything that the driver reports about ray tracing.
struct RtProbe {
    // Extensions
    bool accelerationStructureExtension{}, rayQueryExtension{}, deferredHostOperationsExtension{};
    // Feature bits
    bool bufferDeviceAddress{}, accelerationStructureFeature{}, rayQueryFeature{};
    // Limits
    std::uint64_t maxGeometries{}, maxInstances{}, maxPrimitives{};
    std::uint32_t maxStructuresPerStage{}, scratchAlignment{};
    // Entry points of the created device
    bool procedures{true};
    // Free device memory in bytes; zero means that the driver does not report a budget
    std::uint64_t freeMemory{};
    bool vertexFormat{};  // three floats can be read as positions by the structure builder
};

// What the world of the game asks for: geometries and triangles in one structure, instances in the scene, memory while the structures are built.
struct RtNeeds {
    std::uint64_t geometries{1024}, instances{12288}, primitives{2'000'000};
    std::uint64_t memory{600ull << 20};
};

struct RtVerdict {
    bool available{};
    std::string reason;  // why not, in plain English
};
RtVerdict judge(const RtProbe& probe, const RtNeeds& needs = {});

// Simulated defects for --simulate-missing: the probe looks as if the named capability were absent.
std::vector<std::string_view> simulatedDefects();
bool applyDefect(RtProbe& probe, std::string_view defect);  // false for an unknown name

}  // namespace kromka::gfx
