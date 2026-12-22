#pragma once
#include "core/Math.h"
#include "core/Types.h"
#include "track/Track.h"
#include "physics/VehiclePhysics.h"
#include <vector>
#include <array>

namespace sc {

// Dynamic GPU vertex for tire skidmark & wet-exit track decals
struct SkidVertex {
    float px, py, pz;
    float nx, ny, nz;
    float u, v;
    float intensity;   // 0..1 tire darkness
    float surfaceKind; // 0=asphalt rubber, 1=wet dark track, 2=gravel/dirt track
};

enum class ParticleKind : uint8_t {
    Smoke = 0,     // Wispy low-opacity tire rubber smoke (atlas quad 0,0)
    SprayFan,      // Layer 1: outward crisp droplet fan (atlas quad 1,0)
    SpraySheet,    // Layer 2: rearward breaking water sheet (atlas quad 1,0)
    SprayMist,     // Layer 3: fine lingering translucent wake mist (atlas quad 0,0)
    WaterWake,     // Ground-aligned expanding ripple wake ring on standing water (atlas quad 0,1)
    Dust,          // Gravel/grass dust (atlas quad 0,0)
    Pebble,        // Kicked gravel stones (atlas quad 1,1)
    Spark          // Emissive collision sparks (atlas quad 1,1)
};

// Dynamic GPU particle
struct Particle {
    Vec3 pos;
    Vec3 vel;
    Vec3 groundNormal{0.0f, 1.0f, 0.0f};
    Vec4 color;       // rgb + base alpha
    float size = 0.4f;
    float growRate = 0.6f;
    float age = 0.0f;
    float maxAge = 1.0f;
    float gravity = 0.0f;
    float drag = 1.5f;
    float emissive = 0.0f;
    float spinAngle = 0.0f;
    float spinVel = 0.0f;
    ParticleKind kind = ParticleKind::Smoke;
    bool flatOnGround = false;
    bool alive = false;
};

struct ParticleVertex {
    float px, py, pz;
    float u, v;
    float r, g, b, a;
    float emissive;
};

struct EffectsTelemetry {
    uint32_t activeParticles = 0;
    uint32_t activeSprayParticles = 0;
    uint32_t activeSmokeParticles = 0;
    uint32_t activeWakeParticles = 0;
    uint64_t totalSprayFanEmitted = 0;
    uint64_t totalSpraySheetEmitted = 0;
    uint64_t totalSprayMistEmitted = 0;
    uint64_t totalWakeEmitted = 0;
    uint64_t totalSmokeEmitted = 0;
    Vec3 lastSprayVelocity{0.0f};
};

class EffectsSystem {
public:
    static constexpr int MAX_CARS = 4;
    static constexpr uint32_t MAX_SKID_QUADS = 24576;
    static constexpr uint32_t MAX_PARTICLES  = 3600;

    EffectsSystem();

    // Clear all skidmarks & particles (called on Enter restart)
    void clearAll(uint64_t seed = 0x5EEDEFEC75ULL);

    // Break active tire ribbon strips (all cars or a single reset car)
    void breakAllStrips();
    void breakCarStrips(int carIndex);

    // Step emitter for one vehicle (call once per active car per frame/step, then call simulateParticles once!)
    void updateCar(const Track& track, int carIndex, const VehiclePhysics& car, float dt);

    // Advance all live particles (wind, drag, gravity, fade) once per step after updateCar() calls
    void simulateParticles(float dt);

    // Convenience single-car update (backwards compatible)
    void update(const Track& track, const VehiclePhysics& car, float dt) {
        updateCar(track, 0, car, dt);
        simulateParticles(dt);
    }

    // Build billboard + ground-wake particle vertex buffer for current frame
    void buildParticleVertices(const Vec3& camRight, const Vec3& camUp, std::vector<ParticleVertex>& outVerts) const;

    // Accessors for GPU upload, F3 diagnostics & headless tests
    const std::vector<SkidVertex>& skidVertices() const { return skidVerts_; }
    uint32_t activeSkidQuads() const { return activeSkidQuads_; }
    uint32_t activeParticles() const { return telemetry_.activeParticles; }
    const EffectsTelemetry& telemetry() const { return telemetry_; }
    bool hasNaN() const;
    bool consumeSkidDirty() {
        bool d = skidDirty_;
        skidDirty_ = false;
        return d;
    }

private:
    struct WheelStripState {
        bool active = false;
        Vec3 lastPos;
        Vec3 lastLeft;
        Vec3 lastRight;
        Vec3 lastNormal{0, 1, 0};
        float lastIntensity = 0.0f;
        float distV = 0.0f;
        SurfaceType lastSurface = SurfaceType::DryAsphalt;
        float lastKind = 0.0f;
    };

    void appendSkidQuad(const SkidVertex& v0, const SkidVertex& v1, const SkidVertex& v2, const SkidVertex& v3);
    void spawnParticle(const Particle& p);

    std::array<std::array<WheelStripState, 4>, MAX_CARS> wheelStrips_{};
    std::vector<SkidVertex> skidVerts_;
    uint32_t skidWriteHead_ = 0;
    uint32_t activeSkidQuads_ = 0;
    bool skidDirty_ = true;

    std::vector<Particle> particles_;
    uint32_t particleCursor_ = 0;
    std::array<std::array<float, 4>, MAX_CARS> emitAccum_{};
    std::array<std::array<float, 4>, MAX_CARS> sprayFanAccum_{};
    std::array<std::array<float, 4>, MAX_CARS> spraySheetAccum_{};
    std::array<std::array<float, 4>, MAX_CARS> sprayMistAccum_{};
    std::array<std::array<float, 4>, MAX_CARS> wakeAccum_{};
    EffectsTelemetry telemetry_{};

    // Independent visual RNG stream (never shared with physics or AI driving!)
    Rng rng_{0x5EEDEFEC75ULL};
};

} // namespace sc
