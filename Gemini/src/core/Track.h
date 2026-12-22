#pragma once
// ============================================================================
// Passo del Mare — Closed Smooth Spline Coastal Mountain Circuit
// Single source of truth for:
// - Uniform arc-length resampled centerline, local basis, banking & elevation
// - Shared continuous Water-Depth Field (0..12 mm across 7 wet zones) used by
//   tire contact physics, AI path planning, wheel spray, and raster/RT shaders
// - Physics triangle surface queries & barrier collision segments (spatial grid)
// - Ordered 3D checkpoint gates, staggered 4-car starting grid & safe respawns
// - Sectioned LOD0/LOD1 visual meshes, terrain, sea, buildings & instanced flora
// ============================================================================

#include "core/Math.h"
#include "core/VehicleConfig.h"
#include "core/MeshData.h"
#include <vector>
#include <cstdint>

namespace cv {

struct TrackControlPoint {
    Vec3  pos;
    float bankDeg     = 0.0f;
    float roadWidthM  = 10.6f;
    float gallery     = 0.0f;  // 1 inside covered rock gallery
};

struct TrackSample {
    float s           = 0.0f;  // Arc length from start/finish [0, totalLength)
    Vec3  center;              // Road centerline 3D position
    Vec3  forward;             // Unit tangent along driving direction
    Vec3  right;               // Banked unit transverse right vector
    Vec3  up;                  // Banked unit road surface normal
    float bankRad     = 0.0f;
    float halfWidthM  = 5.3f;
    float curvature   = 0.0f;  // Signed horizontal curvature (1/m, + = right turn)
    float slope       = 0.0f;  // Longitudinal sin(pitch)
    float gallery     = 0.0f;  // [0..1] covered gallery roof factor
    float wetness     = 0.0f;  // [0..1] peak road wetness across cross-section at s
    float racingOffset= 0.0f;  // Dry geometric racing line lateral offset (-1..+1 of halfWidth)
};

struct WetZoneSpec {
    const char* name         = "";
    float       startS       = 0.0f;
    float       endS         = 0.0f;
    float       latCenterM   = 0.0f; // Lateral center of main depression (+right, -left)
    float       latHalfSpanM = 2.8f; // Lateral half-width of pool basin
    float       peakDepthMm  = 6.0f; // Maximum pool depth in millimeters (2..12 mm)
    float       dampMarginM  = 1.6f; // Surrounding damp film margin
};

struct CollisionTri {
    Vec3        v0, v1, v2;
    Vec3        normal;
    SurfaceType surface      = SurfaceType::DryAsphalt;
    float       waterDepthMm = 0.0f;
    float       wetness      = 0.0f;
    float       trackS       = 0.0f;
    AABB        bounds;
};

struct CollisionWall {
    Vec3  p0;
    Vec3  p1;
    Vec3  normal;       // Unit inward normal pointing toward drivable track
    float bottomY = 0.0f;
    float topY    = 1.5f;
    bool  isMetal = true;
    AABB  bounds;
};

struct SurfaceHit {
    bool        hit          = false;
    float       distance     = 0.0f;
    Vec3        point;
    Vec3        normal{0.0f, 1.0f, 0.0f};
    SurfaceType surface      = SurfaceType::Airborne;
    float       waterDepthMm = 0.0f; // Exact standing water depth at contact (0..12 mm)
    float       wetness      = 0.0f; // Surface dampness [0..1]
    float       trackS       = 0.0f;
};

struct CheckpointGate {
    uint32_t index = 0;
    float    trackS = 0.0f;
    Vec3     center;
    Vec3     forward;
    Vec3     right;
    Vec3     up;
    float    halfWidthM  = 9.5f;
    float    halfHeightM = 4.8f;
    Vec3     respawnPos;
    Quat     respawnRot;
};

struct WetPatchPlane {
    Vec3  center;
    Vec3  normal{0.0f, 1.0f, 0.0f};
    float radius = 38.0f;
};

struct PointLightData {
    Vec3  pos;
    float radius = 22.0f;
    Vec3  color;
    float intensity = 1.0f;
};

struct TrackSectionVisual {
    AABB     bounds;
    MeshData lod0;
    MeshData lod1;
};

enum class FoliageType : uint32_t {
    UmbrellaPine = 0,
    MountainPine = 1,
    Cypress      = 2,
    CoastalScrub = 3,
    Count        = 4
};

struct BrakingBoardInfo {
    int   distanceMeters = 150;
    float trackS         = 0.0f;
    Vec3  worldPos;
};

class Track {
public:
    static constexpr float kMaxWaterDepthMm = 12.0f;

    Track() = default;

    void generate(bool buildVisualMeshes = true, uint64_t seed = 20261221ULL);

    float totalLength() const { return totalLengthM_; }
    float minElevation() const { return minElevationM_; }
    float maxElevation() const { return maxElevationM_; }
    float longestStraightLength() const { return longestStraightM_; }
    float hairpinApexS() const { return hairpinApexS_; }

    const std::vector<TrackSample>& samples() const { return samples_; }
    const std::vector<WetZoneSpec>& wetZones() const { return wetZones_; }
    const std::vector<CheckpointGate>& gates() const { return gates_; }
    const std::vector<BrakingBoardInfo>& brakingBoards() const { return brakingBoards_; }
    const std::vector<WetPatchPlane>& wetPatches() const { return wetPatches_; }
    const std::vector<PointLightData>& trackLights() const { return trackLights_; }

    TrackSample sampleAtS(float s) const;
    float findNearestTrackS(const Vec3& worldPos, float* outLateralOffset = nullptr, float* outHeightDiff = nullptr) const;

    // Shared Water-Depth Field (returns standing water depth in millimeters [0..12] and optional dampness [0..1])
    float evaluateRoadWaterDepthMm(float trackS, float lateralOffsetM, const Vec3& worldPos,
                                   float surfaceNormalY = 1.0f, float* outDampness = nullptr) const;

    // Solo pole position (--time-trial) or staggered 2-column 4-car starting grid (gridIndex 0 = P1 .. 3 = P4)
    void getStartPose(Vec3& outPos, Quat& outRot) const;
    void getGridSlotPose(int gridIndex, int totalCars, Vec3& outPos, Quat& outRot) const;

    // Physics spatial queries
    bool raycastSurface(const Vec3& origin, const Vec3& dir, float maxDist, SurfaceHit& outHit) const;
    bool raycastObstacle(const Vec3& origin, const Vec3& target, float& outHitFraction) const;
    void queryNearbyWalls(const AABB& box, std::vector<const CollisionWall*>& outWalls) const;

    float evaluateTerrainHeight(float x, float z) const;

    // Visual geometry accessors
    const std::vector<TrackSectionVisual>& sections() const { return sections_; }
    const std::vector<TrackSectionVisual>& terrainChunks() const { return terrainChunks_; }
    const MeshData& startArchAndPropsMesh() const { return startArchMesh_; }
    const MeshData& seaMesh() const { return seaMesh_; }
    const MeshData& foliagePrototypeLod0(FoliageType t) const { return foliageLod0_[static_cast<size_t>(t)]; }
    const MeshData& foliagePrototypeLod1(FoliageType t) const { return foliageLod1_[static_cast<size_t>(t)]; }
    const std::vector<InstanceData>& foliageInstances(FoliageType t) const { return foliageInstances_[static_cast<size_t>(t)]; }

private:
    struct GridCell {
        std::vector<uint32_t> triIndices;
        std::vector<uint32_t> wallIndices;
    };

    void initWetZones();
    void buildSplineSamples();
    void buildCollisionAndGrid();
    void buildCheckpoints();
    void buildVisuals(uint64_t seed);
    void buildFoliagePrototypes();

    int gridCoordX(float x) const;
    int gridCoordZ(float z) const;
    void addTriToGrid(uint32_t triIdx);
    void addWallToGrid(uint32_t wallIdx);

    float totalLengthM_      = 0.0f;
    float minElevationM_     = 0.0f;
    float maxElevationM_     = 0.0f;
    float longestStraightM_  = 0.0f;
    float hairpinApexS_      = 0.0f;

    std::vector<TrackSample>      samples_;
    std::vector<WetZoneSpec>      wetZones_;
    std::vector<CollisionTri>     tris_;
    std::vector<CollisionWall>    walls_;
    std::vector<CheckpointGate>   gates_;
    std::vector<BrakingBoardInfo> brakingBoards_;
    std::vector<WetPatchPlane>    wetPatches_;
    std::vector<PointLightData>   trackLights_;

    float gridMinX_     = -700.0f;
    float gridMinZ_     = -500.0f;
    float gridCellSize_ = 14.0f;
    int   gridCols_     = 110;
    int   gridRows_     = 110;
    std::vector<GridCell> grid_;

    std::vector<TrackSectionVisual> sections_;
    std::vector<TrackSectionVisual> terrainChunks_;
    MeshData startArchMesh_;
    MeshData seaMesh_;
    MeshData foliageLod0_[static_cast<size_t>(FoliageType::Count)];
    MeshData foliageLod1_[static_cast<size_t>(FoliageType::Count)];
    std::vector<InstanceData> foliageInstances_[static_cast<size_t>(FoliageType::Count)];
};

} // namespace cv
