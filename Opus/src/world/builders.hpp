// Internal parts of the world builder. Each one adds its meshes and instances to WorldData.
#pragma once

#include "world/world.hpp"

namespace kromka {

struct WorldContext {
    const Track& track;
    const WaterField& water;
    const Terrain& terrain;
    WorldData& out;
    std::vector<Vec4>& reserved;  // circles under buildings (centre and radius): no trees grow there

    // Moves the mesh into the shared arrays and returns its index range.
    MeshRange add(const MeshData& mesh) const;
    // Adds a chunk with bounds and, when present, a simplified version.
    void addChunk(const MeshData& mesh, ChunkKind kind, float lodDistance = 1e9f, const MeshData* simple = nullptr, float maxDistance = 1e9f, bool shadow = true) const;
};

// Road frame for placing props: a point on the surface and horizontal axes.
struct RoadBasis {
    Vec3 origin, right, up, forward;
    Mat4 matrix() const { return Mat4::fromBasis(right, up, -forward, origin); }
};
RoadBasis roadBasis(const Track& track, double s, double lateral, bool upright = true);
float gallerySky(double s);  // visible sky fraction inside and at the gallery portals

void buildGround(const WorldContext& context, const GroundMesh& ground);
void buildRoadMaps(const WorldContext& context);
void buildWater(const WorldContext& context);
void buildBarriers(const WorldContext& context);
void buildCliffs(const WorldContext& context);
void buildGallery(const WorldContext& context);
void buildRoadside(const WorldContext& context);   // arch, signs, lamps, cables
void buildSettlement(const WorldContext& context); // houses, lighthouse, start area
void buildVegetation(const WorldContext& context);
void buildFoliageTextures(WorldData& out);
void buildSigns(WorldData& out);
void buildFont(WorldData& out);
void buildCars(const WorldContext& context);

}  // namespace kromka
