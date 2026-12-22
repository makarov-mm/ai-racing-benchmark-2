#pragma once
#include "core/Math.h"
#include "core/Types.h"
#include "track/Track.h"
#include "assets/CarMeshGenerator.h"
#include <vector>

namespace sc {

struct InstanceTransform {
    Mat4 model;
    Vec4 colorTint{1.0f, 1.0f, 1.0f, 1.0f}; // rgb = tint, a = extra/phase
};

struct InstancedPropBatch {
    MeshData mesh;
    std::vector<InstanceTransform> instances;
    AABB totalBounds;
};

struct GalleryLight {
    Vec3 position;
    Vec3 color;
    float radius = 26.0f;
};

struct WorldMeshes {
    // Frustum-culled static meshes (road chunks, curbs, shoulders, gallery, arch, terrain chunks, sea, mountains, buildings)
    std::vector<MeshData> staticMeshes;
    MeshData seaMesh;
    MeshData distantMountains;

    // Instanced vegetation & roadside props (drawn with vkCmdDrawIndexed instancing!)
    std::vector<InstancedPropBatch> instancedBatches;

    // Gallery interior point lights (illuminated inside the covered coastal gallery)
    std::vector<GalleryLight> galleryLights;

    // Countdown light pods on the Start Arch (positions for dynamic emissive lights)
    std::vector<Vec3> startArchLampPositions;
};

// Deterministically builds the entire Costa Solare coastal mountain world from the unified Track geometry
WorldMeshes generateWorldMeshes(const Track& track, uint64_t seed = 0xC057A2026ULL);

} // namespace sc
