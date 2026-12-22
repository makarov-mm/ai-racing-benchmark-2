#pragma once
#include "core/Math.h"
#include "core/Types.h"
#include <vector>
#include <string>
#include <cstdint>

namespace sc {

struct TrackSample {
    float s = 0.0f;              // Arc length from start/finish (m)
    Vec3 pos;                    // Centerline position
    Vec3 tangent;                // Unit forward
    Vec3 right;                  // Unit driver-right (RH screen-right = cross(tangent, up)), includes banking
    Vec3 up;                     // Unit up, perpendicular to road surface
    float halfWidth = 5.5f;      // Half width of paved asphalt (total width 10-12m)
    float bankingRad = 0.0f;     // Banking roll angle
    float curvature = 0.0f;      // Signed horizontal curvature (rad/m; + = right turn, - = left turn)
    float slope = 0.0f;          // dy/ds
    bool isGallery = false;      // Inside cliffside covered gallery
    float galleryBlend = 0.0f;   // Smooth 0..1 gallery coverage
    float wetness = 0.0f;        // Peak wetness hint across station
    bool leftCurb = false;       // Red/white rumble curb on left edge
    bool rightCurb = false;      // Red/white rumble curb on right edge
    float raceLineOffset = 0.0f; // Lateral offset (-halfWidth..+halfWidth) for rubber darkening
};

struct CheckpointGate {
    int index = 0;
    float s = 0.0f;
    Vec3 center;
    Vec3 right;
    Vec3 up;
    Vec3 forward;
    float halfWidth = 10.0f;
    float minUp = -2.5f;
    float maxUp = 9.0f;
};

struct WetZone {
    std::string name;
    float sStart = 0.0f;
    float sEnd = 0.0f;
    float latCenter = 0.0f;     // Primary pool lateral center (m)
    float latHalfWidth = 3.2f;  // Primary pool lateral half-width (m)
    float peakDepthMm = 8.0f;   // Standing pool depth in mm (2..12 mm)
    bool hasSecondLobe = false; // For staggered uneven pairs
    float sStart2 = 0.0f;
    float sEnd2 = 0.0f;
    float latCenter2 = 0.0f;
    float latHalfWidth2 = 3.0f;
    float peakDepthMm2 = 8.0f;
    Vec3 planeOrigin;
    Vec3 planeNormal{0.0f, 1.0f, 0.0f};
    AABB bounds;
};

struct WaterSample {
    float depthMm = 0.0f;  // Standing water depth in millimeters [0..12]
    float dampMask = 0.0f; // Smooth dampness [0..1] including damp apron around pools
};

struct BrakingMarker {
    int meters = 100; // 150, 100, or 50
    float s = 0.0f;
    Vec3 pos;
    Vec3 right;
    Vec3 forward;
    Vec3 up;
    bool onRightSide = true;
};

struct CollisionTriangle {
    Vec3 v0, v1, v2;
    Vec3 normal;
    SurfaceType surface = SurfaceType::DryAsphalt;
};

struct BarrierSegment {
    Vec3 a, b;       // Bottom endpoints along barrier line
    Vec3 normal;     // Inward-facing horizontal normal pointing toward track
    float height = 1.25f;
    bool isWall = false; // Concrete/rock wall vs metal guardrail (sparks!)
    AABB bounds;
};

struct RayHit {
    bool hit = false;
    float distance = 1e30f;
    Vec3 point;
    Vec3 normal{0.0f, 1.0f, 0.0f};
    SurfaceType surface = SurfaceType::DryAsphalt;
    float waterDepthMm = 0.0f;
    float dampMask = 0.0f;
};

struct TrackProjection {
    int sampleIndex = 0;
    float s = 0.0f;
    float lateral = 0.0f;     // Signed lateral distance (+right, -left)
    float vertical = 0.0f;    // Height above road surface
    float distSq = 1e30f;
    TrackSample sample;
};

struct TrackDiagnostics {
    float totalLength = 0.0f;
    float minElevation = 0.0f;
    float maxElevation = 0.0f;
    float elevationSpan = 0.0f;
    float seamPosError = 0.0f;
    float seamTangentDot = 1.0f;
    float seamNormalDot = 1.0f;
    float minInnerEdgeFactor = 1.0f;
    bool hasSelfIntersection = false;
    float minNonAdjacentDist = 1e9f;
    int collisionTriCount = 0;
    int barrierSegCount = 0;
    int wetZoneCount = 0;
};

class Track {
public:
    Track() = default;

    // Generates the Costa Solare Circuit deterministically
    void build(uint64_t seed = 0xC057A501A2EULL);

    // Virtual flat straight test track (for exact physics calibration in headless tests)
    void buildFlatTestStrip(float lengthMeters = 3000.0f, float widthMeters = 24.0f,
                            SurfaceType surface = SurfaceType::DryAsphalt,
                            float uniformWaterDepthMm = 0.0f);

    // Virtual flat strip with a configurable wet puddle patch (for water, split-grip, and recovery tests)
    void buildWetPatchTestStrip(float lengthMeters, float wetStartZ, float wetEndZ,
                                float wetLatMin, float wetLatMax, float depthMm);

    // Wrap arc-length into [0, totalLength)
    float wrapS(float s) const;

    // Smooth interpolated sample at any arc length s
    TrackSample sampleAtS(float s) const;

    // Project any 3D world position onto the nearest centerline station
    TrackProjection projectPoint(const Vec3& p) const;

    // Exact raycast against unified road/curb/shoulder/terrain triangles (includes shared water depth!)
    RayHit raycastSurface(const Vec3& origin, const Vec3& dir, float maxDist) const;

    // Raycast against barriers and terrain (used by camera obstruction)
    bool raycastObstacle(const Vec3& origin, const Vec3& dir, float maxDist, float& outDist) const;

    // Query nearby barrier segments for chassis OBB collision
    void queryBarriers(const AABB& box, std::vector<int>& outIndices) const;

    // Procedural terrain height at world (x, z), seamlessly conforming to the road corridor
    float evalTerrainHeight(float x, float z, float* outRoadBlend = nullptr, float* outCliffFactor = nullptr) const;

    // ========================================================================
    // Shared Water-Depth Field (used identically by Rendering, Physics, AI, & Spray!)
    // ========================================================================
    WaterSample evalWaterAt(float s, float lat) const;
    WaterSample evalWaterAtWorld(const Vec3& worldPos) const;
    float evalWaterDepthMm(float s, float lat) const { return evalWaterAt(s, lat).depthMm; }
    float getWetnessAt(float s, float lat) const { return evalWaterAt(s, lat).dampMask; }

    // Bake the shared water-depth field into a 2D RGBA8 lookup table (width = arc length, height = lateral)
    // R = depthMm / 12.0, G = dampMask, B = micro-depression hint, A = 1.0
    void buildWaterLookupRGBA8(int width, int height, std::vector<uint8_t>& outRgba) const;

    bool isInsideGallery(float s) const;
    float getGalleryFactor(const Vec3& pos) const;

    // Accessors
    float totalLength() const { return totalLength_; }
    const std::vector<TrackSample>& samples() const { return samples_; }
    const std::vector<CheckpointGate>& checkpoints() const { return checkpoints_; }
    const std::vector<WetZone>& wetZones() const { return wetZones_; }
    const std::vector<BrakingMarker>& brakingMarkers() const { return brakingMarkers_; }
    const std::vector<CollisionTriangle>& collisionTriangles() const { return collisionTris_; }
    const std::vector<BarrierSegment>& barriers() const { return barriers_; }
    const TrackDiagnostics& diagnostics() const { return diag_; }
    bool isFlatTestStrip() const { return isFlatStrip_; }

    float hairpinApexS() const { return hairpinApexS_; }
    float galleryStartS() const { return galleryStartS_; }
    float galleryEndS() const { return galleryEndS_; }

private:
    struct ControlPoint {
        Vec3 pos;
        float halfWidth;
        float bankingDeg;
        bool gallery;
    };

    struct FlatWetPatch {
        bool active = false;
        float zStart = 0.0f, zEnd = 0.0f;
        float latMin = -20.0f, latMax = 20.0f;
        float depthMm = 0.0f;
    };

    void buildClosedSpline(const std::vector<ControlPoint>& cps);
    void buildSurfaceZonesAndFeatures();
    void buildCheckpoints();
    void buildCollisionGeometry();
    void buildSpatialGrids();
    void runSelfDiagnostics();

    float baseMountainHeight(float x, float z) const;

    struct SpatialGrid {
        float minX = 0.0f, minZ = 0.0f;
        float cellSize = 12.0f;
        int cols = 0, rows = 0;
        std::vector<std::vector<int>> cells;

        void init(float minX_, float minZ_, float maxX_, float maxZ_, float cellSz);
        void insert(const AABB& box, int idx);
        void query(const AABB& box, std::vector<int>& out, std::vector<uint32_t>& stampBuf, uint32_t stamp) const;
    };

    bool isFlatStrip_ = false;
    float flatUniformWaterMm_ = 0.0f;
    FlatWetPatch flatWetPatch_{};

    float totalLength_ = 0.0f;
    float hairpinApexS_ = 1680.0f;
    float galleryStartS_ = 1220.0f;
    float galleryEndS_ = 1380.0f;

    std::vector<TrackSample> samples_;
    std::vector<CheckpointGate> checkpoints_;
    std::vector<WetZone> wetZones_;
    std::vector<BrakingMarker> brakingMarkers_;
    std::vector<CollisionTriangle> collisionTris_;
    std::vector<BarrierSegment> barriers_;

    SpatialGrid triGrid_;
    SpatialGrid barrierGrid_;
    SpatialGrid sampleGrid_;
    TrackDiagnostics diag_;
};

} // namespace sc
