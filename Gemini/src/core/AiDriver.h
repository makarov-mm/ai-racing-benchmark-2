#pragma once
// ============================================================================
// Physics-Driven AI Racing Line Planner & Opponent Controller — Costa Veloce
// - Precomputes distance-indexed closed-loop racing line accounting for road
//   width, curvature, grade, banking, and shared standing-water depth field
// - Propagates backward braking and forward acceleration constraints around
//   the closed circuit per documented AiSkillConfig (Blue, Green, Yellow)
// - Outputs pure VehicleControls (steering, throttle, brakes, reverse) into
//   the exact same 120 Hz VehiclePhysics simulation as the human player
// - Includes decision-latency buffer, seeded low-frequency wander, predictive
//   inside/outside overtaking, side-by-side corridor room, stalled-car
//   avoidance, and bounded reverse-first stuck recovery
// ============================================================================

#include "core/Math.h"
#include "core/Track.h"
#include "core/VehicleConfig.h"
#include "core/VehiclePhysics.h"
#include <vector>
#include <cstdint>

namespace cv {

struct TrafficCarObservation {
    int   carIndex       = 0;
    Vec3  position;
    Vec3  velocity;
    Vec3  forward;
    float trackS         = 0.0f;
    float lateralOffsetM = 0.0f; // +right of centerline
    float forwardSpeedMps= 0.0f;
    float halfWidthM     = 0.95f;
    float halfLengthM    = 2.25f;
    bool  finished       = false;
};

struct RacingLineNode {
    float s                  = 0.0f;
    Vec3  center;
    Vec3  forward;
    Vec3  right;
    Vec3  up;
    float halfWidthM         = 5.3f;
    float safeHalfSpanM      = 3.85f;
    float slope              = 0.0f;
    float bankRad            = 0.0f;
    float dryOffsetM         = 0.0f; // Geometric apex-to-exit lateral offset (m)
    float drierOffsetM       = 0.0f; // Lateral offset avoiding standing water pools (m)
    float pathCurvature      = 0.0f; // Signed curvature along geometric racing path (1/m)
    float waterOnDryLineMm   = 0.0f; // Water depth on dryOffsetM (mm)
    float waterOnDrierLineMm = 0.0f; // Water depth on drierOffsetM (mm)
};

class RacingLinePlanner {
public:
    RacingLinePlanner() = default;

    void build(const Track& track);
    bool isBuilt() const { return !nodes_.empty(); }
    float totalLength() const { return totalLengthM_; }
    float nodeSpacing() const { return stepM_; }
    const std::vector<RacingLineNode>& nodes() const { return nodes_; }

    // Build closed-loop target speed array (m/s) for a specific skill profile
    void buildSpeedProfile(const AiSkillConfig& skill, const VehicleConfig& vehCfg,
                           std::vector<float>& outTargetSpeedMps,
                           std::vector<float>& outPlannedOffsetM) const;

    RacingLineNode sampleNodeAtS(float s) const;
    float sampleProfileValue(const std::vector<float>& profile, float s) const;

private:
    float totalLengthM_ = 0.0f;
    float stepM_        = 2.0f;
    std::vector<RacingLineNode> nodes_;
};

class AiDriverController {
public:
    AiDriverController() = default;

    void initialize(int carIndex, AiSkillTier tier, const RacingLinePlanner* planner,
                    const VehicleConfig& vehCfg, uint64_t drivingSeed);

    void reset(uint64_t drivingSeed);

    const AiSkillConfig& skill() const { return skill_; }

    // Step one 120 Hz AI control decision tick.
    // Sets outRequestSafeReset = true ONLY after bounded reverse recovery is exhausted.
    VehicleControls computeControls(
        float dt,
        const Track& track,
        const VehicleState& egoState,
        float egoTrackS,
        float egoLateralM,
        const TrafficCarObservation* allCars,
        int carCount,
        bool raceActive,
        bool& outRequestSafeReset);

    bool isReversingRecovery() const { return reverseRecoveryActive_; }
    float currentTargetOffsetM() const { return smoothedLateralTargetM_; }

private:
    struct DelayedPlanSample {
        float strategicOffsetM = 0.0f;
        float strategicSpeedMps= 40.0f;
    };

    int                      carIndex_   = 0;
    AiSkillConfig            skill_{};
    const RacingLinePlanner* planner_    = nullptr;
    VehicleConfig            vehCfg_{};

    std::vector<float>       targetSpeedProfileMps_;
    std::vector<float>       baseOffsetProfileM_;

    // Separate deterministic RNG stream strictly for AI driving variation
    DeterministicRng         rng_{1ULL, 1ULL};
    float                    wanderPhaseA_          = 0.0f;
    float                    wanderPhaseB_          = 0.0f;
    float                    wanderFreqA_           = 0.048f;
    float                    wanderFreqB_           = 0.115f;
    float                    elapsedDriveTimeS_     = 0.0f;

    // Decision-latency ring buffer (up to 64 ticks = 0.53 s at 120 Hz)
    static constexpr int     kLatencyBufSize        = 64;
    DelayedPlanSample        latencyBuf_[kLatencyBufSize]{};
    int                      latencyWriteHead_      = 0;
    int                      latencyTicks_          = 12;
    bool                     latencyPrimed_         = false;

    // Traffic passing & corridor state
    float                    desiredPassShiftM_     = 0.0f;
    float                    smoothedLateralTargetM_= 0.0f;
    float                    overtakeHoldTimerS_    = 0.0f;

    // Bounded stuck detection & controlled reverse-first recovery
    float                    lowProgressTimerS_     = 0.0f;
    float                    reverseRecoveryTimerS_ = 0.0f;
    float                    postResetGraceTimerS_  = 0.0f;
    bool                     reverseRecoveryActive_ = false;
    float                    reverseSteerSign_      = 1.0f;
};

} // namespace cv
