// Track: closed smooth spline -> arc-length samples -> frames, cross-section, drivable surface
// mesh (shared by rendering and physics), collision walls, checkpoint gates, respawn frames,
// the standing-water field and the mini-map polyline. No rendering or platform dependencies.
#pragma once
#include <cstdint>
#include <vector>

#include "math.h"
#include "water.h"

namespace hr {

enum class Surface : uint8_t { Asphalt = 0, WetAsphalt, Kerb, Gravel, Grass, Concrete, Count };
const char* surfaceName(Surface s);

enum class WallType : uint8_t { Guardrail = 0, Concrete, RockWall, GalleryWall, GalleryColumns, TyreWall, Count };

enum SampleFlags : uint8_t { kFlagGallery = 1, kFlagStartStraight = 2, kFlagHairpin = 4, kFlagRunoffL = 8, kFlagRunoffR = 16 };

struct TrackSample {
    Vec3 pos;                 // centreline point on the road surface
    Vec3 tangent;             // unit direction of travel
    Vec3 right;               // unit lateral axis (banked), to the right of travel
    Vec3 up;                  // unit surface normal
    float s = 0.0f;           // arc length from the start line, metres
    float halfWidth = 5.0f;   // asphalt half width
    float curvature = 0.0f;   // plan curvature, 1/m, > 0 = right-hand turn
    float bank = 0.0f;        // radians, > 0 = right edge lower
    float wallL = 8.0f, wallR = 8.0f;   // lateral distance of the collision walls from the centreline
    float kerbL = 0.0f, kerbR = 0.0f;   // kerb widths (0 = no kerb)
    float gravelL = 1.0f, gravelR = 1.0f;  // gravel shoulder widths
    float lineOffset = 0.0f;  // lateral offset of the driving line (for rubber build-up)
    float crossSlope = 0.0f;  // natural ground slope across the road (rise per metre to the right), scenery only
    WallType typeL = WallType::Guardrail, typeR = WallType::Guardrail;
    uint8_t flags = 0;
};

// Lateral stations of the cross-section (index into each sample's row of surface vertices).
constexpr int kInnerStations = 9;                      // across the asphalt, edge to edge
constexpr int kStations = kInnerStations + 6;          // + wall, gravel edge, kerb edge on both sides

struct SurfVertex {
    Vec3 pos;
    Vec3 normal;
    float s = 0.0f;   // arc length
    float d = 0.0f;   // lateral coordinate, + to the right
};
struct SurfTri {
    uint32_t a = 0, b = 0, c = 0;
    Surface type = Surface::Asphalt;
};

struct SurfaceHit {
    float t = 0.0f;
    Vec3 pos;
    Vec3 normal{0, 1, 0};
    Surface surface = Surface::Asphalt;
    float s = 0.0f, d = 0.0f;
    float wet = 0.0f;       // 0..1 dampness of the surface film
    float waterMm = 0.0f;   // depth of standing water under the contact, millimetres
    float bump = 0.0f;      // procedural micro height (kerb ribs), metres
};

struct WallHit {
    Vec3 normal;         // horizontal, pointing back into the track
    float depth = 0.0f;  // penetration, metres
    WallType type = WallType::Guardrail;
};

struct Gate {
    Vec3 center, forward, right, up;
    float halfWidth = 10.0f;
    float s = 0.0f;
    int sample = 0;
};

struct TrackReport {  // geometric self-check, used by the tests and logged at start-up
    float length = 0.0f, minWidth = 0.0f, maxWidth = 0.0f, elevationRange = 0.0f;
    float longestStraight = 0.0f, minRadius = 0.0f, maxGrade = 0.0f, maxBankDeg = 0.0f;
    float seamPosGap = 0.0f, seamTangentDot = 0.0f, seamCurvatureJump = 0.0f, seamSpacingError = 0.0f;
    float minInnerEdgeMargin = 0.0f;   // min (radius - inner wall offset), must stay > 0
    float minFrameDot = 0.0f;          // min dot of consecutive normals (twist check)
    float minLegSeparation = 0.0f;     // min distance between non-adjacent parts of the centreline
    int selfIntersections = 0;
    float galleryLength = 0.0f;
};

// What the vehicle physics needs from the world. Implemented by the real track and by the
// virtual flat test strip used for the performance measurements.
struct IGround {
    virtual ~IGround() = default;
    virtual bool raycast(Vec3 origin, Vec3 dir, float maxT, SurfaceHit& hit) const = 0;
    virtual bool collideWalls(Vec3 p, int hint, WallHit& out) const = 0;
    virtual int nearestSample(Vec3 p, int hint, int window) const = 0;
};

// Infinite flat plane y = 0 of one surface type, optional wall plane (normal pointing to -X).
// Test water: 'damp' film and 'waterMm' of standing water inside the box [waterMin, waterMax] (x, z).
struct FlatGround final : IGround {
    Surface surface = Surface::Asphalt;
    float damp = 0.0f, waterMm = 0.0f;
    Vec2 waterMin{-1e9f, -1e9f}, waterMax{1e9f, 1e9f};
    bool hasWall = false;
    Vec3 wallPoint{1e9f, 0, 0};
    Vec3 wallNormal{-1, 0, 0};   // points back towards the drivable side
    bool raycast(Vec3 origin, Vec3 dir, float maxT, SurfaceHit& hit) const override;
    bool collideWalls(Vec3 p, int hint, WallHit& out) const override;
    int nearestSample(Vec3, int, int) const override { return 0; }
};

class Track final : public IGround {
public:
    void build();   // deterministic, no inputs

    // --- sampled centreline
    int count() const { return static_cast<int>(samples_.size()); }
    const TrackSample& sample(int i) const { return samples_[static_cast<size_t>(wrap(i))]; }
    const std::vector<TrackSample>& samples() const { return samples_; }
    float totalLength() const { return length_; }
    float spacing() const { return ds_; }
    int wrap(int i) const { int n = count(); i %= n; return i < 0 ? i + n : i; }
    float wrapS(float s) const { s = std::fmod(s, length_); return s < 0.0f ? s + length_ : s; }
    // Signed shortest difference a-b along the loop, in (-L/2, L/2].
    float deltaS(float a, float b) const;
    TrackSample frameAt(float s) const;                 // interpolated frame
    Vec3 pointAt(float s, float d, float lift = 0.0f) const;   // point on the banked road plane
    int nearestSample(Vec3 p, int hint = -1, int window = 12) const override;
    void locate(Vec3 p, int hint, float& sOut, float& dOut) const;   // track coordinates of a point

    // --- drivable surface
    const std::vector<SurfVertex>& surfVertices() const { return surfVerts_; }
    const std::vector<SurfTri>& surfTris() const { return surfTris_; }
    bool raycast(Vec3 origin, Vec3 dir, float maxT, SurfaceHit& hit) const override;
    const WaterField& water() const { return water_; }
    // Lateral profile (height above the banked plane) used by both the mesh and the props.
    static float profileHeight(const TrackSample& smp, float d);

    // --- walls
    Vec3 wallPoint(int i, bool rightSide) const;
    // Deepest penetration of point p behind the left/right wall near sample 'hint'.
    bool collideWalls(Vec3 p, int hint, WallHit& out) const override;
    // Earliest wall intersection of the horizontal segment a->b (used by the camera). t in [0,1].
    bool segmentHitsWall(Vec3 a, Vec3 b, int hint, float& tOut) const;

    // --- gates
    const std::vector<Gate>& gates() const { return gates_; }
    // +1 forward crossing, -1 backward crossing, 0 no crossing of gate g by the segment p0->p1.
    // 'frac' receives the position of the crossing inside the segment (0..1).
    int crossGate(int g, Vec3 p0, Vec3 p1, float* frac = nullptr) const;

    // --- named locations (arc length)
    float galleryS0() const { return galleryS0_; }
    float galleryS1() const { return galleryS1_; }
    float hairpinS() const { return hairpinS_; }      // start of the hairpin arc
    float hairpin2S() const { return hairpin2S_; }
    // Arc length at which layout segment k starts (see kLayout in track.cpp); k may equal the segment count.
    float segmentStart(int k) const { return segS_[static_cast<size_t>(k)]; }
    int segmentCount() const { return static_cast<int>(segS_.size()) - 1; }
    float gridS() const { return length_ - 14.0f; }   // pole slot of the time trial (car centre)
    float gridD() const { return -1.75f; }
    // Race grid: slot 0 is pole (left column), every slot one row further back, columns alternate.
    float gridSlotS(int slot, float halfLength) const;   // arc length of the car centre (nose on the slot line)
    float gridSlotD(int slot) const;
    bool inGallery(float s) const;

    TrackReport report() const;
    Aabb bounds() const { return bounds_; }

private:
    void buildSamples();
    void buildSurface();
    void buildGrid();
    void buildGates();

    std::vector<TrackSample> samples_;
    float length_ = 0.0f, ds_ = 1.0f;
    std::vector<SurfVertex> surfVerts_;
    std::vector<SurfTri> surfTris_;
    std::vector<Gate> gates_;
    WaterField water_;
    Aabb bounds_;
    float galleryS0_ = 0, galleryS1_ = 0, hairpinS_ = 0, hairpin2S_ = 0;
    std::vector<float> segS_;

    // uniform XZ grid over the drivable triangles
    float gridX0_ = 0, gridZ0_ = 0, cell_ = 4.0f;
    int gridW_ = 0, gridH_ = 0;
    std::vector<uint32_t> cellStart_, cellTris_;
};

}  // namespace hr
