// Standing water on the road: ONE depth field shared by the renderer (as a texture), the tyre
// contact physics, the AI planner and the spray / ripple effects. The field is indexed by track
// coordinates (arc length s, lateral offset d) and generated deterministically from the track
// geometry: the water of every wet zone fills the low spots of a procedural micro-relief (wheel
// ruts on the driving line, cross-fall towards the low edge, multi-scale noise).
#pragma once
#include <cstdint>
#include <vector>

#include "math.h"

namespace hr {

class Track;

struct WetZone {
    const char* name = "";      // label used in the documentation, the log and the diagnostics
    const char* where = "";     // short description of the place
    float s0 = 0, s1 = 0;       // arc-length range, metres from the start line
    float d0 = 0, d1 = 0;       // lateral range, metres, + = right of the direction of travel
    float levelMm = 2.0f;       // water level above the nominal surface in the heart of the zone
    uint32_t seed = 0;
    // measured after generation
    float maxDepthMm = 0.0f, pooledArea = 0.0f;   // deepest point, area with standing water (m^2)
    float dryCorridor = 0.0f;                     // narrowest dry passage beside the pools (m)
    int group = 0;                                // reflection-plane group (see WetGroup)
};

// Zones that share one local road plane (used by the raster fallback for mirrored reflections).
struct WetGroup {
    Vec3 center, normal{0, 1, 0};
    float radius = 20.0f;
    float sMid = 0.0f;
};

class WaterField {
public:
    static constexpr int kNs = 8192, kNd = 64;                 // texels along / across the road
    static constexpr float kDMin = -6.4f, kDMax = 6.4f;        // lateral extent covered by the field
    static constexpr float kDampMm = 4.0f, kMaxMm = 12.0f;     // stored range: -4 mm (dry) .. +12 mm

    void build(const Track& track);
    bool valid() const { return !data_.empty(); }

    // Bilinear sample of the stored 8-bit field in millimetres: > 0 = standing water of that depth,
    // -kDampMm..0 = damp margin around a pool, -kDampMm = dry. Same filtering as the GPU sampler.
    float sampleMm(float s, float d) const;
    static float dampOf(float mm) { return smoothstep(-kDampMm, -0.4f, mm); }
    float depthMm(float s, float d) const { float v = sampleMm(s, d); return v > 0.0f ? v : 0.0f; }
    void query(float s, float d, float& depthMmOut, float& dampOut) const {
        float v = sampleMm(s, d);
        depthMmOut = v > 0.0f ? v : 0.0f;
        dampOut = dampOf(v);
    }

    const std::vector<uint8_t>& texels() const { return data_; }   // kNs x kNd, row = lateral index
    const std::vector<WetZone>& zones() const { return zones_; }
    const std::vector<WetGroup>& groups() const { return groups_; }
    float trackLength() const { return length_; }
    static float decode(uint8_t v) { return static_cast<float>(v) * ((kDampMm + kMaxMm) / 255.0f) - kDampMm; }

private:
    std::vector<uint8_t> data_;
    std::vector<WetZone> zones_;
    std::vector<WetGroup> groups_;
    float length_ = 1.0f;
};

}  // namespace hr
