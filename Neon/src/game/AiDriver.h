#pragma once
#include "core/Math.h"
#include "core/Types.h"
#include "track/Track.h"
#include "physics/VehiclePhysics.h"
#include "game/AiConfig.h"
#include <vector>
#include <array>

namespace sc {

struct AiRacingNode {
    float s = 0.0f;
    float latOffset = 0.0f;   // Planned lateral offset on racing line (m, +right / -left)
    float safeLatMin = -3.8f; // Safe left pavement boundary (m)
    float safeLatMax =  3.8f; // Safe right pavement boundary (m)
    float curvature = 0.0f;   // Effective path curvature (rad/m)
    float targetSpeed = 30.0f;// Physics-derived corner + braking + acceleration target speed (m/s)
    float waterDepthMm = 0.0f;// Water depth along planned line
};

struct AiTrafficCar {
    int carIndex = -1;
    Vec3 position;
    Vec3 velocity;
    Vec3 forward;
    float s = 0.0f;
    float lateral = 0.0f;
    float forwardSpeed = 0.0f;
    float lateralSpeed = 0.0f;
    float width = 1.92f;
    float length = 4.50f;
};

struct AiStepDiagnostics {
    float targetSpeedMps = 0.0f;
    float targetLateralM = 0.0f;
    bool avoidingTraffic = false;
    bool emergencyAvoid = false;
    bool reversingRecovery = false;
    bool requestLegalReset = false;
};

class AiDriver {
public:
    AiDriver() = default;

    // Build distance-indexed racing line & speed profile for this driver's skill profile
    void init(const Track& track, CarArchetype archetype, uint64_t seed);
    void initWithProfile(const Track& track, const AiSkillProfile& profile, uint64_t seed);

    // Reset runtime driving state for a fresh race or post-reset recovery (deterministic with seed)
    void reset(uint64_t seed);

    // Compute physically valid analog ControlInput for this physics tick
    ControlInput computeInput(const Track& track,
                              const VehiclePhysics& selfCar,
                              int selfIndex,
                              const std::vector<AiTrafficCar>& allCars,
                              bool raceActive,
                              float dt,
                              AiStepDiagnostics* outDiag = nullptr);

    const AiSkillProfile& profile() const { return profile_; }
    const std::vector<AiRacingNode>& racingLine() const { return line_; }

private:
    void buildRacingLine(const Track& track);
    AiRacingNode sampleLineAtS(const Track& track, float s) const;

    struct DelayedCommand {
        float targetLat = 0.0f;
        float targetSpeed = 30.0f;
        bool passing = false;
    };

    AiSkillProfile profile_{};
    std::vector<AiRacingNode> line_;
    float trackLength_ = 0.0f;
    float nodeSpacing_ = 2.0f;

    // Separate deterministic driving RNG stream (never shared with visual particles!)
    Rng rng_{1ULL};

    // Slowly varying seeded line inaccuracy
    float wanderTarget_ = 0.0f;
    float wanderCurrent_ = 0.0f;
    float wanderTimer_ = 0.0f;

    // Smooth passing corridor offset & decision latency ring buffer
    float passOffsetCurrent_ = 0.0f;
    int passSideLock_ = 0; // -1 left, +1 right, 0 none
    float passLockTimer_ = 0.0f;

    static constexpr int MAX_DELAY_TICKS = 64;
    std::array<DelayedCommand, MAX_DELAY_TICKS> delayRing_{};
    int delayHead_ = 0;
    bool delayPrimed_ = false;

    // Bounded stuck recovery state
    float stuckTimer_ = 0.0f;
    float reverseTimer_ = 0.0f;
    float reverseSteerDir_ = 1.0f;
    float resetCooldown_ = 0.0f;
};

} // namespace sc
