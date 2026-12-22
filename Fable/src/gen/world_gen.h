// Procedural world: terrain, sea, road render mesh, barriers, props, buildings, vegetation.
// Everything is generated from the Track and a fixed seed - no asset files.
#pragma once
#include <cstdint>
#include <vector>

#include "../core/track.h"
#include "mesh.h"

namespace hr {

enum class WorldPass : uint8_t { World = 0, Road, Terrain, Sea };

struct StaticBatch {
    uint32_t firstIndex = 0, indexCount = 0;
    Aabb box;
    WorldPass pass = WorldPass::World;
    bool castShadow = true;
    bool inReflections = true;   // drawn into the reflection cube / planar reflection
    float maxDistance = 0.0f;    // 0 = always, otherwise culled beyond this distance from the camera
};

struct TreeInstance {            // 32 bytes, per-instance vertex data
    float x, y, z, scale;
    float yaw, tiltX, tiltZ, hue;
};
struct TreeType {
    uint32_t firstIndex[2] = {0, 0}, indexCount[2] = {0, 0};   // LOD 0 / LOD 1
    float radius = 4.0f, height = 8.0f;
};
struct TreeBatch {
    int type = 0;
    uint32_t first = 0, count = 0;
    Aabb box;
};

struct LightDef {
    Vec3 pos, color;
    float radius = 20.0f;
};
struct GlowDef {
    Vec3 pos, color;
    float size = 0.5f;
};
struct WetPlane {
    Vec3 center, normal;
    float radius = 20.0f;
};

struct World {
    MeshData mesh;                       // all static geometry
    std::vector<StaticBatch> batches;
    MeshData treeMesh;
    std::vector<TreeType> treeTypes;
    std::vector<TreeInstance> trees;
    std::vector<TreeBatch> treeBatches;
    std::vector<uint32_t> reflectTrees;   // vegetation close enough to the road to matter in ray-traced reflections (indices into 'trees')
    std::vector<LightDef> lights;
    std::vector<GlowDef> glows;
    std::vector<WetPlane> wetPlanes;
    Vec3 sunDir{0, 1, 0};                // direction towards the sun

    // terrain height field (2 m grid) for the camera, particles and the sea shader
    int hW = 0, hH = 0;
    float hX0 = 0, hZ0 = 0, hCell = 2.0f;
    std::vector<float> heights;
    float heightAt(float x, float z) const;
};

void buildWorld(World& w, const Track& track, uint32_t seed);

// implemented in world_props.cpp
void buildTreeTypes(World& w, uint32_t seed);
void buildProps(World& w, const Track& track, std::vector<MeshData>& sections, MeshData& global, uint32_t seed);
int sectionOf(const Track& track, float s, int sectionCount);

}  // namespace hr
