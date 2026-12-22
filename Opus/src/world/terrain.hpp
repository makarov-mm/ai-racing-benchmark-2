// Terrain: shore, slopes and mountains fitted to the road.
#pragma once

#include <vector>

#include "track/track.hpp"
#include "world/mesh.hpp"

namespace kromka {

struct TerrainChunk {
    std::uint32_t firstIndex[3]{};  // three levels of detail
    std::uint32_t indexCount[3]{};
    Aabb bounds;
};

struct RoadsideInfo {
    double s{};          // nearest axis point
    float lateral{};     // signed
    float distance{};    // to the outer verge edge, negative under the road
};

class Terrain {
public:
    explicit Terrain(const Track& track, const Vec3& sunDirection);

    float height(float x, float z) const;
    Vec3 normal(float x, float z, float step = 1.5f) const;
    float shoreDistance(float x, float z) const;  // plus means land
    float forestDensity(float x, float z) const;  // 0..1
    RoadsideInfo roadside(float x, float z) const;
    float skyVisibility(float x, float z) const;  // fraction of open sky above the point
    float sunVisibility(const Vec3& p) const;     // slope shading far from the cascades
    // Rock wall height next to the road; zero where there is none.
    static float cliffHeight(const Track& track, Side side, double s);
    static double outerEdge(const Track& track, Side side, double s);  // from the axis to the outer edge of the verge mesh

    void buildMesh(MeshData& mesh, std::vector<TerrainChunk>& chunks) const;
    // Heights of a 4096 m square centred at the origin for the sea shader.
    std::vector<float> heightMap(std::uint32_t size) const;

private:
    struct FineNode {
        float height{};
        float s{};
        float lateral{};
        float distance{1e6f};
    };
    float natural(float x, float z) const;
    float evaluate(float x, float z, FineNode* node) const;
    float sampleGrid(float x, float z) const;

    const Track& track_;
    Vec3 sun_;
    // Detailed mesh around the track and a coarse one for the whole world.
    static constexpr float kFineCell = 2.0f, kCoarseCell = 32.0f, kWorldHalf = 8192.0f;
    Vec2 fineOrigin_;
    int fineColumns_{}, fineRows_{};
    std::vector<FineNode> fine_;
    int coarseSize_{};
    std::vector<float> coarse_;
    // Road reference points every 2 m, sorted into 32 m cells.
    struct RoadPoint {
        DVec3 position, right;
        double s{};
        float left{}, rightEdge{};  // outer edges
    };
    std::vector<RoadPoint> road_;
    std::vector<std::vector<std::uint32_t>> roadCells_;
    Vec2 roadOrigin_;
    int roadColumns_{}, roadRows_{};
};

}  // namespace kromka
