// The finished world: meshes, instances, textures and light sources. The renderer receives it whole and does not know how it was built.
#pragma once

#include <memory>
#include <string>
#include <vector>

#include "sim/car_models.hpp"
#include "track/ground_mesh.hpp"
#include "track/track.hpp"
#include "track/water.hpp"
#include "world/mesh.hpp"
#include "world/terrain.hpp"

namespace kromka {

struct MeshRange {
    std::uint32_t firstIndex{}, indexCount{};
};

enum class ChunkKind : std::uint8_t { Ground, Terrain, Prop, Cutout };

// A piece of static geometry: the unit of culling and detail selection.
struct DrawChunk {
    std::array<MeshRange, 3> lods{};  // an empty level is replaced by the previous one
    Aabb bounds;
    ChunkKind kind{ChunkKind::Prop};
    bool castsShadow{true};
    float lodDistance{120};           // distance to the first simplification, the second is three times farther
    float maxDistance{1e9f};
};

// Plant species: two meshes and a plane with pre-rendered views.
struct PlantSpecies {
    MeshRange near, middle, impostor;
    float radius{}, height{};
    float middleDistance{30}, impostorDistance{90}, maxDistance{4000};
    std::uint32_t impostorSlot{};
    bool castsShadow{true};
    bool grass{};
};

struct PlantCell {
    std::uint32_t species{}, firstInstance{}, count{};
    Aabb bounds;
};

// Levels and layers of one texture: levels[mip * layers + layer].
struct TextureData {
    std::uint32_t width{}, height{}, layers{1}, mips{1};
    std::vector<std::vector<std::uint8_t>> levels;
};

struct StaticLight {
    Vec3 position, color, direction;
    float radius{}, innerCosine{1}, outerCosine{-2};
};

// Car parts inside the shared vertex arrays.
struct CarModel {
    MeshRange body, glass, interior;
    MeshRange farBody;                  // the same shape with fewer triangles for distant views, probes and shadows
    std::array<MeshRange, 2> wheel;     // front, rear; the wheel axis is X, the outer side is +X
    std::array<MeshRange, 2> farWheel;
    std::array<MeshRange, 4> hub;       // caliper and hub of each wheel: they steer but do not spin
    int spokes{};                       // equal sectors of the rim
    MeshRange steeringWheel;
    Vec3 steeringPivot, steeringAxis{0, 0, 1};
    std::array<Vec3, 2> headlights, tailLights;
    Aabb bounds;                        // body in car axes
};

// Local plane of standing water: the raster mode renders a mirrored view for it.
struct WaterPlane {
    Vec4 plane;   // normal and offset
    Vec4 center;  // deepest point and radius of influence
};

struct WorldData {
    MeshData mesh;
    std::vector<DrawChunk> chunks;
    std::vector<PlantSpecies> species;
    std::vector<PlantCell> cells;
    std::vector<Instance> instances;
    std::vector<StaticLight> lights;
    std::array<CarModel, kCarCount> cars;

    TextureData foliageColor, foliageNormal, signs, font;
    TextureData roadMap;                 // dampness, rubber, dust, wear; along the track x across it
    TextureData water;                   // depth in m and dampness as half floats, one layer per wet zone
    std::vector<float> waterFrom;        // distance of every wet zone from the start line
    std::vector<Vec4> profile;           // three rows, one column per track section
    std::vector<float> heights;          // heights for the sea, 4096 m
    std::uint32_t profileWidth{}, heightSize{};
    float lapLength{};
    std::vector<WaterPlane> waterPlanes;
    Vec3 sunDirection;
};

Vec3 worldSunDirection();
WorldData buildWorld(const Track& track, const GroundMesh& ground, const WaterField& water, const Terrain& terrain);

}  // namespace kromka
