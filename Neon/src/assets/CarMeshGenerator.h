#pragma once
#include "core/Math.h"
#include "core/Types.h"
#include <vector>

namespace sc {

struct MeshData {
    std::vector<Vertex> vertices;
    std::vector<uint32_t> indices;
    MaterialId material = MaterialId::CarPaint;
    AABB bounds;
    bool transparent = false;
    bool doubleSided = false;
};

struct CarPaintPalette {
    Vec3 baseColorLinear{0.44f, 0.015f, 0.018f}; // Linear PBR base paint color
    Vec3 rimColorLinear{0.76f, 0.78f, 0.81f};    // Linear alloy wheel color
    Vec3 caliperColorLinear{0.72f, 0.04f, 0.04f};// Linear brake caliper color
    float metallic = 0.62f;
    float roughness = 0.14f;
    float clearcoat = 1.0f;
};

struct CarMeshes {
    CarArchetype archetype = CarArchetype::PlayerRed;
    CarPaintPalette palette{};
    Vec3 steeringWheelLocalPos{0.34f, 0.27f, 0.32f};
    std::vector<MeshData> chassisOpaque;      // Paint, Plastic, Interior, Aluminum, Plate, Headlight, Taillight, Reverse
    std::vector<MeshData> chassisTransparent; // Tinted Glass windows (drawn after opaque so cabin reads cleanly)
    std::vector<MeshData> steeringWheel;      // Rotates inside cabin with steering
    std::vector<MeshData> wheelRotating;      // Tire, Alloy Rim/Spokes/Bolts, Slotted Brake Rotor
    std::vector<MeshData> wheelCaliper;       // Non-rotating painted brake caliper
    MeshData contactShadow;                   // Soft shadow quad under chassis
};

// Procedurally builds any of the 4 distinct vehicle archetypes with unique silhouettes,
// matched physical dimensions/wheelbases/arches, lighting signatures, plates, and wheels.
CarMeshes generateCarMeshes(CarArchetype archetype);

// Convenience wrapper for the player's Solara GT-8 coupe
inline CarMeshes generateSolaraCoupeMeshes() {
    return generateCarMeshes(CarArchetype::PlayerRed);
}

// Helper to compute smooth normals + tangents on any indexed mesh
void computeMeshNormalsAndTangents(MeshData& mesh, bool preserveExistingNormals = false);

} // namespace sc
