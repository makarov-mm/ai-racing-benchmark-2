#pragma once
// ============================================================================
// Multi-Car Tire Skid Decals, Drying Wet Trails & Surface Particle System
// - Supports up to 4 active vehicles simultaneously with bounded ring buffers
// - Persistent rubber skid ribbons + temporary fading wet-tire dark tracks on
//   dry asphalt after exiting standing water
// - 3-layer translucent water spray (low lateral droplet fan, rearward sheet,
//   fine wake mist) with vehicle velocity inheritance, gravity, drag & ground
//   impact + road-plane water disturbance wake rings
// - Suppresses conflicting dry tire smoke at wet contacts; zero spray when
//   dry, stationary, or airborne
// ============================================================================

#include "core/Math.h"
#include "core/VehiclePhysics.h"
#include "core/Track.h"
#include <vector>
#include <cstdint>

namespace cv {

struct SkidDecalVertex {
    Vec3  pos;
    Vec3  normal;
    Vec2  uv;       // x = [0..1] across tire width, y = distance along ribbon
    float alpha = 0.0f;
    float shade = 0.1f;
};

enum class ParticleKind : uint32_t {
    TireSmoke     = 0,
    DirtDust      = 1,
    WaterSpray    = 2,
    GravelChip    = 3,
    MetalSpark    = 4,
    WaterWakeRing = 5  // Horizontal expanding ripple ring on standing-water surface
};

struct ParticleInstanceGPU {
    Vec3     pos;
    float    size     = 0.2f;
    Vec3     vel;
    float    alpha    = 1.0f;
    Vec4     color;
    uint32_t kind     = 0;
    float    rotation = 0.0f;
    float    stretch  = 1.0f;
    float    pad      = 0.0f;
};

class EffectsSystem {
public:
    static constexpr int      kMaxEffectCars = 4;
    static constexpr uint32_t kMaxDecalQuads = 16384;
    static constexpr uint32_t kMaxDecalVerts = kMaxDecalQuads * 4;
    static constexpr uint32_t kMaxParticles  = 6144;

    EffectsSystem();

    void clear();
    void breakAllRibbons();
    void breakCarRibbons(int carIndex);

    // Single-car convenience overload & 4-car race update
    void update(float dt, const VehicleState& car, const Track* track);
    void updateMultiCar(float dt, const VehicleState* cars, int carCount, const Track* track);

    // GPU upload & test telemetry accessors
    const std::vector<SkidDecalVertex>& decalVertices() const { return decalVerts_; }
    uint32_t activeDecalQuadCount() const { return usedDecalQuads_; }
    uint32_t decalCapacityQuads() const { return kMaxDecalQuads; }

    const std::vector<ParticleInstanceGPU>& activeParticlesGPU() const { return gpuParticles_; }
    uint32_t activeParticleCount() const { return static_cast<uint32_t>(gpuParticles_.size()); }
    uint32_t particleCapacity() const { return kMaxParticles; }
    uint32_t countActiveParticlesOfKind(ParticleKind kind) const;

private:
    struct WheelRibbonTracker {
        bool        active        = false;
        SurfaceType lastSurface   = SurfaceType::Airborne;
        Vec3        lastCenter;
        Vec3        lastLeft;
        Vec3        lastRight;
        Vec3        lastNormal{0.0f, 1.0f, 0.0f};
        float       lastAlpha     = 0.0f;
        float       distanceAlong = 0.0f;
    };

    struct CpuParticle {
        bool         alive      = false;
        ParticleKind kind       = ParticleKind::TireSmoke;
        Vec3         pos;
        Vec3         vel;
        Vec3         planeNormal{0.0f, 1.0f, 0.0f};
        Vec4         color;
        float        groundY    = -1000.0f;
        float        gravity    = 9.81f;
        float        drag       = 1.5f;
        float        age        = 0.0f;
        float        maxLife    = 1.0f;
        float        startSize  = 0.1f;
        float        endSize    = 0.4f;
        float        rotation   = 0.0f;
        float        rotSpeed   = 0.0f;
    };

    void appendRibbonSegment(
        WheelRibbonTracker& rb, const Vec3& contactPt, const Vec3& normal,
        SurfaceType surf, float intensity, float tireWidthM,
        float shadeValue, float fadeRatePerSec, const Track* track);
    void emitParticle(const CpuParticle& p);
    void processSingleCar(int carIdx, float dt, const VehicleState& car, const Track* track);

    // Visual-only RNG stream (strictly isolated from AI/physics simulation RNG!)
    DeterministicRng rng_{20260707ULL, 99ULL};

    WheelRibbonTracker skidRibbons_[kMaxEffectCars][4]{};
    WheelRibbonTracker wetTrailRibbons_[kMaxEffectCars][4]{};

    std::vector<SkidDecalVertex> decalVerts_;
    std::vector<float>           decalQuadFadeRate_;
    uint32_t                     writeQuadHead_  = 0;
    uint32_t                     usedDecalQuads_ = 0;

    std::vector<CpuParticle>         particles_;
    uint32_t                         particleWriteHead_ = 0;
    std::vector<ParticleInstanceGPU> gpuParticles_;

    float sprayAccum_[kMaxEffectCars][4]{};
    float wakeRingAccum_[kMaxEffectCars][4]{};
    float dryEmitAccum_[kMaxEffectCars][4]{};
};

} // namespace cv
