#include "core/AiDriver.h"
#include <cmath>
#include <algorithm>

namespace cv {

void RacingLinePlanner::build(const Track& track) {
    totalLengthM_ = track.totalLength();
    if (totalLengthM_ <= 1.0f) {
        nodes_.clear();
        return;
    }

    const int n = std::max(64, static_cast<int>(std::round(totalLengthM_ / 2.0f)));
    stepM_ = totalLengthM_ / static_cast<float>(n);
    nodes_.resize(n);

    // 1. Sample track geometry, safe lateral bounds & dry racing line offsets
    for (int i = 0; i < n; ++i) {
        float s = static_cast<float>(i) * stepM_;
        TrackSample ts = track.sampleAtS(s);

        RacingLineNode& nd = nodes_[i];
        nd.s             = s;
        nd.center        = ts.center;
        nd.forward       = ts.forward;
        nd.right         = ts.right;
        nd.up            = ts.up;
        nd.halfWidthM    = ts.halfWidthM;
        // Keep ~1.52 m margin from road edge so 1.98 m wide car + mirrors stay cleanly off guardrails
        nd.safeHalfSpanM = std::max(1.8f, ts.halfWidthM - 1.52f);
        nd.slope         = ts.slope;
        nd.bankRad       = ts.bankRad;
        // Classic out-in-out racing line: apex moves toward inside of turn (+right for right turn, -left for left turn)
        // while approach/exit open the radius slightly via pre-smoothed ts.racingOffset
        nd.dryOffsetM    = clampf(ts.racingOffset * nd.safeHalfSpanM * 0.88f, -nd.safeHalfSpanM, nd.safeHalfSpanM);
    }

    // Smooth dryOffsetM around the closed loop to maximize corner radius (24 passes)
    // Pull toward inside apex at curvature peaks while relaxing outward on entries/exits
    std::vector<float> optOff(n);
    for (int i = 0; i < n; ++i) optOff[i] = nodes_[i].dryOffsetM;

    for (int iter = 0; iter < 28; ++iter) {
        std::vector<float> nextOff(n);
        for (int i = 0; i < n; ++i) {
            int iPrev = (i - 3 + n) % n;
            int iNext = (i + 3) % n;
            float avg = 0.28f * optOff[iPrev] + 0.44f * optOff[i] + 0.28f * optOff[iNext];
            // Bias toward inside apex proportional to local curvature
            TrackSample ts = track.sampleAtS(nodes_[i].s);
            float apexTarget = clampf(ts.curvature * 32.0f, -0.82f, 0.82f) * nodes_[i].safeHalfSpanM;
            float wApex = saturate(std::fabs(ts.curvature) * 24.0f) * 0.35f;
            nextOff[i] = clampf(lerpf(avg, apexTarget, wApex), -nodes_[i].safeHalfSpanM, nodes_[i].safeHalfSpanM);
        }
        optOff.swap(nextOff);
    }

    // 2. Evaluate shared water-depth field on dry line & search for drier bypass corridor around pools
    for (int i = 0; i < n; ++i) {
        RacingLineNode& nd = nodes_[i];
        nd.dryOffsetM = optOff[i];
        Vec3 dryWorld = nd.center + nd.right * nd.dryOffsetM;
        nd.waterOnDryLineMm = track.evaluateRoadWaterDepthMm(nd.s, nd.dryOffsetM, dryWorld, nd.up.y, nullptr);

        float bestOff   = nd.dryOffsetM;
        float bestCost  = nd.waterOnDryLineMm * 1.45f; // Cost in mm-equivalent
        for (int c = -6; c <= 6; ++c) {
            float candOff = (static_cast<float>(c) / 6.0f) * (nd.safeHalfSpanM * 0.92f);
            Vec3 candPos  = nd.center + nd.right * candOff;
            // Average water depth across left & right wheel tracks (+/- 0.82 m)
            Vec3 leftWheel  = candPos - nd.right * 0.80f;
            Vec3 rightWheel = candPos + nd.right * 0.80f;
            float dC = track.evaluateRoadWaterDepthMm(nd.s, candOff,         candPos,    nd.up.y, nullptr);
            float dL = track.evaluateRoadWaterDepthMm(nd.s, candOff - 0.80f, leftWheel,  nd.up.y, nullptr);
            float dR = track.evaluateRoadWaterDepthMm(nd.s, candOff + 0.80f, rightWheel, nd.up.y, nullptr);
            float effWater = std::max(dC, 0.5f * (dL + dR));
            float devPenalty = std::fabs(candOff - nd.dryOffsetM) * 0.68f;
            float cost = effWater * 1.45f + devPenalty;
            if (cost < bestCost) {
                bestCost = cost;
                bestOff  = candOff;
            }
        }
        nd.drierOffsetM = bestOff;
    }

    // Smooth drierOffsetM longitudinally so puddle avoidance transitions gradually without sudden swerves
    std::vector<float> dryAlt(n);
    for (int i = 0; i < n; ++i) dryAlt[i] = nodes_[i].drierOffsetM;
    for (int iter = 0; iter < 16; ++iter) {
        std::vector<float> tmp(n);
        for (int i = 0; i < n; ++i) {
            tmp[i] = 0.25f * dryAlt[(i - 2 + n) % n]
                   + 0.50f * dryAlt[i]
                   + 0.25f * dryAlt[(i + 2) % n];
            tmp[i] = clampf(tmp[i], -nodes_[i].safeHalfSpanM, nodes_[i].safeHalfSpanM);
        }
        dryAlt.swap(tmp);
    }
    for (int i = 0; i < n; ++i) {
        nodes_[i].drierOffsetM = dryAlt[i];
        Vec3 altPos = nodes_[i].center + nodes_[i].right * nodes_[i].drierOffsetM;
        nodes_[i].waterOnDrierLineMm = track.evaluateRoadWaterDepthMm(
            nodes_[i].s, nodes_[i].drierOffsetM, altPos, nodes_[i].up.y, nullptr);
    }

    // 3. Compute effective horizontal path curvature along the smoothed racing line using wide chord (+/- 8 m)
    for (int i = 0; i < n; ++i) {
        const RacingLineNode& p0 = nodes_[(i - 4 + n) % n];
        const RacingLineNode& p1 = nodes_[i];
        const RacingLineNode& p2 = nodes_[(i + 4) % n];

        Vec3 w0 = p0.center + p0.right * p0.dryOffsetM;
        Vec3 w1 = p1.center + p1.right * p1.dryOffsetM;
        Vec3 w2 = p2.center + p2.right * p2.dryOffsetM;

        Vec2 a(w1.x - w0.x, w1.z - w0.z);
        Vec2 b(w2.x - w1.x, w2.z - w1.z);
        Vec2 c(w2.x - w0.x, w2.z - w0.z);
        float la = a.length(), lb = b.length(), lc = c.length();
        float cross2D = a.x * b.y - a.y * b.x; // Note: in XZ with -Z/+X, sign only matters if needed; magnitude drives corner speed
        float denom = std::max(la * lb * lc, 1e-4f);
        float mengerK = (2.0f * std::fabs(cross2D)) / denom;
        float signK = (dot(w2 - w0, p1.right) >= 0.0f) ? 1.0f : -1.0f;
        nodes_[i].pathCurvature = mengerK * signK;
    }

    // Lightly filter curvature magnitudes so single-node peaks don't cause jagged speed targets
    std::vector<float> smoothK(n);
    for (int i = 0; i < n; ++i) {
        float kSum = 0.0f;
        float kMaxLocal = 0.0f;
        for (int d = -3; d <= 3; ++d) {
            float kv = std::fabs(nodes_[(i + d + n) % n].pathCurvature);
            kSum += kv;
            kMaxLocal = std::max(kMaxLocal, kv);
        }
        float mag = lerpf(kSum / 7.0f, kMaxLocal, 0.45f);
        smoothK[i] = mag * signf(nodes_[i].pathCurvature);
    }
    for (int i = 0; i < n; ++i) {
        nodes_[i].pathCurvature = smoothK[i];
    }
}

void RacingLinePlanner::buildSpeedProfile(
    const AiSkillConfig& skill, const VehicleConfig& vehCfg,
    std::vector<float>& outTargetSpeedMps,
    std::vector<float>& outPlannedOffsetM) const
{
    const int n = static_cast<int>(nodes_.size());
    outTargetSpeedMps.assign(n, 68.0f);
    outPlannedOffsetM.assign(n, 0.0f);
    if (n == 0) return;

    constexpr float kG = 9.81f;
    const float dryBaseMu = getSurfaceProperties(SurfaceType::DryAsphalt).frictionMu;

    // 1. Choose skill-blended lateral path (faster drivers actively take shallower puddle line
    //    on straights & braking zones while preserving geometric apex radius in tight turns!)
    for (int i = 0; i < n; ++i) {
        const RacingLineNode& nd = nodes_[i];
        float cornerAtten = 1.0f - 0.60f * smoothstepf(0.010f, 0.032f, std::fabs(nd.pathCurvature));
        float avoidW = saturate(skill.puddleAvoidanceWeight) * cornerAtten;
        outPlannedOffsetM[i] = lerpf(nd.dryOffsetM, nd.drierOffsetM, avoidW);
    }

    // Compute true Menger curvature along the driver's actual planned puddle-avoiding path!
    std::vector<float> actualCurv(n, 0.0f);
    for (int i = 0; i < n; ++i) {
        const RacingLineNode& p0 = nodes_[(i - 4 + n) % n];
        const RacingLineNode& p1 = nodes_[i];
        const RacingLineNode& p2 = nodes_[(i + 4) % n];
        Vec3 w0 = p0.center + p0.right * outPlannedOffsetM[(i - 4 + n) % n];
        Vec3 w1 = p1.center + p1.right * outPlannedOffsetM[i];
        Vec3 w2 = p2.center + p2.right * outPlannedOffsetM[(i + 4) % n];
        Vec2 a(w1.x - w0.x, w1.z - w0.z);
        Vec2 b(w2.x - w1.x, w2.z - w1.z);
        Vec2 c(w2.x - w0.x, w2.z - w0.z);
        float denom = std::max(a.length() * b.length() * c.length(), 1e-4f);
        float mk = (2.0f * std::fabs(a.x * b.y - a.y * b.x)) / denom;
        actualCurv[i] = std::max(std::fabs(p1.pathCurvature), mk);
    }

    // Propagate expected residual tire wetness downstream of wet zones (~45 m drying distance)
    // so corners immediately following a wet braking zone (e.g. Hairpin after Zone 5) account for damp tires!
    std::vector<float> residualWet(n, 0.0f);
    float carryWet = 0.0f;
    for (int pass = 0; pass < 2; ++pass) {
        for (int i = 0; i < n; ++i) {
            const RacingLineNode& nd = nodes_[i];
            float cornerAtten = 1.0f - 0.60f * smoothstepf(0.010f, 0.032f, std::fabs(nd.pathCurvature));
            float avoidW = saturate(skill.puddleAvoidanceWeight) * cornerAtten;
            float wMm = lerpf(nd.waterOnDryLineMm, nd.waterOnDrierLineMm, avoidW);
            float instWet = smoothstepf(0.08f, 1.4f, wMm);
            carryWet = std::max(instWet, carryWet - stepM_ * 0.020f);
            residualWet[i] = carryWet;
        }
    }

    // 2. Local safe cornering speed from curvature, banking, grade, standing water & residual wet tires
    for (int i = 0; i < n; ++i) {
        const RacingLineNode& nd = nodes_[i];
        float cornerAtten = 1.0f - 0.60f * smoothstepf(0.010f, 0.032f, std::fabs(nd.pathCurvature));
        float avoidW = saturate(skill.puddleAvoidanceWeight) * cornerAtten;
        float waterMm = lerpf(nd.waterOnDryLineMm, nd.waterOnDrierLineMm, avoidW);

        float localMu = lerpf(dryBaseMu, vehCfg.dampFilmGripMu, residualWet[i]);
        if (waterMm > 0.10f) {
            float pool = smoothstepf(0.8f, 9.0f, waterMm);
            localMu = lerpf(localMu, 0.50f, pool);
        }

        // Calibrated steady-state + transient lateral grip envelope (1.00 = true physical limit around Passo del Mare)
        float bankAssist = std::max(-0.04f, std::sin(std::fabs(nd.bankRad)) * 0.25f);
        float aLatSafe = (localMu * 0.695f + bankAssist) * kG;

        float absK = std::max(actualCurv[i], 1e-4f);
        float vSafe = std::sqrt(std::max(4.0f, aLatSafe / absK));
        // Apply documented skill corner-speed fraction (Blue=0.97, Green=0.91, Yellow=0.84)
        float vSkill = std::min(71.5f, vSafe * skill.cornerSpeedFraction);
        outTargetSpeedMps[i] = std::max(8.2f, vSkill);
    }

    // 3. Closed-loop Backward Braking Propagation (2 complete wrap-around passes)
    for (int pass = 0; pass < 2; ++pass) {
        for (int step = n - 1; step >= 0; --step) {
            int iNext = (step + 1) % n;
            int iCurr = step;
            const RacingLineNode& nd = nodes_[iCurr];

            float waterMm = lerpf(nd.waterOnDryLineMm, nd.waterOnDrierLineMm, saturate(skill.puddleAvoidanceWeight));
            float wetBrakeScale = 1.0f - 0.18f * residualWet[iCurr] - 0.28f * smoothstepf(0.2f, 8.5f, waterMm);

            // Calibrated combined trail-braking deceleration (m/s^2), accounting for reaction/actuator ramp & grade
            float baseBrakeDecel = 6.35f * wetBrakeScale + kG * nd.slope * 0.88f;
            baseBrakeDecel = clampf(baseBrakeDecel, 3.0f, 8.6f);

            float vNext = outTargetSpeedMps[iNext];
            float vMaxEntry = std::sqrt(vNext * vNext + 2.0f * baseBrakeDecel * stepM_);
            if (vMaxEntry < outTargetSpeedMps[iCurr]) {
                outTargetSpeedMps[iCurr] = vMaxEntry;
            }
        }
    }

    // 4. Closed-loop Forward Acceleration Propagation (2 complete wrap-around passes)
    for (int pass = 0; pass < 2; ++pass) {
        for (int i = 0; i < n; ++i) {
            int iNext = (i + 1) % n;
            const RacingLineNode& nd = nodes_[i];
            float vCurr = outTargetSpeedMps[i];
            // Speed-dependent RWD acceleration envelope minus uphill gravity & aero drag
            float speedRatio = saturate(vCurr / 68.0f);
            float aAccel = lerpf(5.8f, 0.85f, speedRatio * speedRatio) * skill.throttleExitAggression
                         - kG * nd.slope * 0.90f;
            aAccel = std::max(0.45f, aAccel);

            float vMaxExit = std::sqrt(vCurr * vCurr + 2.0f * aAccel * stepM_);
            if (vMaxExit < outTargetSpeedMps[iNext]) {
                outTargetSpeedMps[iNext] = vMaxExit;
            }
        }
    }
}

RacingLineNode RacingLinePlanner::sampleNodeAtS(float s) const {
    if (nodes_.empty()) return RacingLineNode{};
    const int n = static_cast<int>(nodes_.size());
    float sw = wrapPeriodic(s, totalLengthM_);
    float fIdx = sw / stepM_;
    int i0 = static_cast<int>(std::floor(fIdx)) % n;
    int i1 = (i0 + 1) % n;
    float t = fIdx - std::floor(fIdx);

    const RacingLineNode& a = nodes_[i0];
    const RacingLineNode& b = nodes_[i1];
    RacingLineNode out = a;
    out.s                  = sw;
    out.center             = lerp(a.center, b.center, t);
    out.forward            = lerp(a.forward, b.forward, t).normalized(a.forward);
    out.right              = lerp(a.right, b.right, t).normalized(a.right);
    out.up                 = cross(out.right, out.forward).normalized(a.up);
    out.halfWidthM         = lerpf(a.halfWidthM, b.halfWidthM, t);
    out.safeHalfSpanM      = lerpf(a.safeHalfSpanM, b.safeHalfSpanM, t);
    out.slope              = lerpf(a.slope, b.slope, t);
    out.bankRad            = lerpf(a.bankRad, b.bankRad, t);
    out.dryOffsetM         = lerpf(a.dryOffsetM, b.dryOffsetM, t);
    out.drierOffsetM       = lerpf(a.drierOffsetM, b.drierOffsetM, t);
    out.pathCurvature      = lerpf(a.pathCurvature, b.pathCurvature, t);
    out.waterOnDryLineMm   = lerpf(a.waterOnDryLineMm, b.waterOnDryLineMm, t);
    out.waterOnDrierLineMm = lerpf(a.waterOnDrierLineMm, b.waterOnDrierLineMm, t);
    return out;
}

float RacingLinePlanner::sampleProfileValue(const std::vector<float>& profile, float s) const {
    if (profile.empty() || totalLengthM_ <= 0.0f) return 0.0f;
    const int n = static_cast<int>(profile.size());
    float sw = wrapPeriodic(s, totalLengthM_);
    float fIdx = sw / stepM_;
    int i0 = static_cast<int>(std::floor(fIdx)) % n;
    int i1 = (i0 + 1) % n;
    float t = fIdx - std::floor(fIdx);
    return lerpf(profile[i0], profile[i1], t);
}

// ============================================================================
// AiDriverController Implementation
// ============================================================================

void AiDriverController::initialize(
    int carIndex, AiSkillTier tier, const RacingLinePlanner* planner,
    const VehicleConfig& vehCfg, uint64_t drivingSeed)
{
    carIndex_ = carIndex;
    skill_    = getAiSkillConfig(tier);
    planner_  = planner;
    vehCfg_   = vehCfg;

    if (planner_ && planner_->isBuilt()) {
        planner_->buildSpeedProfile(skill_, vehCfg_, targetSpeedProfileMps_, baseOffsetProfileM_);
    }

    latencyTicks_ = std::clamp(static_cast<int>(std::round(skill_.decisionLatencyS * 120.0f)), 1, kLatencyBufSize - 2);
    reset(drivingSeed);
}

void AiDriverController::reset(uint64_t drivingSeed) {
    uint64_t mixSeed = drivingSeed ^ (static_cast<uint64_t>(carIndex_ + 1) * 0x9E3779B97F4A7C15ULL);
    rng_ = DeterministicRng(mixSeed, static_cast<uint64_t>(carIndex_ * 17 + 5));

    wanderPhaseA_ = rng_.range(0.0f, kTwoPi);
    wanderPhaseB_ = rng_.range(0.0f, kTwoPi);
    wanderFreqA_  = rng_.range(0.042f, 0.064f);
    wanderFreqB_  = rng_.range(0.095f, 0.138f);
    elapsedDriveTimeS_ = 0.0f;

    latencyWriteHead_ = 0;
    latencyPrimed_    = false;
    for (int i = 0; i < kLatencyBufSize; ++i) {
        latencyBuf_[i] = {0.0f, 40.0f};
    }

    desiredPassShiftM_      = 0.0f;
    smoothedLateralTargetM_ = 0.0f;
    overtakeHoldTimerS_     = 0.0f;
    lowProgressTimerS_      = 0.0f;
    reverseRecoveryTimerS_  = 0.0f;
    postResetGraceTimerS_   = 1.8f;
    reverseRecoveryActive_  = false;
    reverseSteerSign_       = 1.0f;
}

VehicleControls AiDriverController::computeControls(
    float dt,
    const Track& track,
    const VehicleState& egoState,
    float egoTrackS,
    float egoLateralM,
    const TrafficCarObservation* allCars,
    int carCount,
    bool raceActive,
    bool& outRequestSafeReset)
{
    outRequestSafeReset = false;
    (void)track;
    VehicleControls ctrl{};
    ctrl.analogMode = true;

    if (!planner_ || !planner_->isBuilt()) {
        return ctrl;
    }

    if (!raceActive) {
        // Pre-GO grid countdown: hold brake, zero steer, subtle launch rev readiness
        smoothedLateralTargetM_ = egoLateralM;
        ctrl.throttleInput = 0.35f;
        ctrl.brakeInput    = 1.0f;
        ctrl.steerInput    = 0.0f;
        return ctrl;
    }

    elapsedDriveTimeS_ += dt;
    if (postResetGraceTimerS_ > 0.0f) {
        postResetGraceTimerS_ = std::max(0.0f, postResetGraceTimerS_ - dt);
    }

    const float trackLen   = planner_->totalLength();
    const float egoSpdMps  = egoState.speedMps();
    const float egoFwdSpd  = egoState.forwardSpeedMps();
    const RacingLineNode curNode = planner_->sampleNodeAtS(egoTrackS);
    const float headingCos = dot(egoState.forwardDir(), curNode.forward);
    const float headingSin = dot(egoState.forwardDir(), curNode.right);

    // ------------------------------------------------------------------------
    // 1. Bounded Stuck Detection & Controlled Reverse-First Recovery
    // ------------------------------------------------------------------------
    const float alongTrackSpd = dot(egoState.linearVel, curNode.forward);
    const bool  severelyMisaligned = (headingCos < -0.25f);
    const bool  makingNoProgress   = (alongTrackSpd < 1.15f && postResetGraceTimerS_ <= 0.0f);

    if (reverseRecoveryActive_) {
        reverseRecoveryTimerS_ += dt;
        lowProgressTimerS_     += dt;

        // Check if we backed far enough clear of the wall and rotated toward track forward
        bool clearOfWall = (std::fabs(egoLateralM) < curNode.safeHalfSpanM - 0.35f);
        bool reasonablyAligned = (headingCos > 0.62f);

        if ((clearOfWall && reasonablyAligned && reverseRecoveryTimerS_ > 0.65f) ||
            reverseRecoveryTimerS_ > 2.35f)
        {
            reverseRecoveryActive_ = false;
            reverseRecoveryTimerS_ = 0.0f;
            if (lowProgressTimerS_ > 4.20f) {
                // Controlled reverse could not free the car -> request penalized traffic-checked reset!
                lowProgressTimerS_    = 0.0f;
                postResetGraceTimerS_ = 2.0f;
                outRequestSafeReset   = true;
                return ctrl;
            }
        } else {
            // Execute controlled reverse maneuver away from obstacle/wall!
            ctrl.wantReverse   = true;
            ctrl.throttleInput = 0.62f;
            ctrl.brakeInput    = 0.0f;
            ctrl.steerInput    = clampf(reverseSteerSign_ * 0.85f, -1.0f, 1.0f);
            return ctrl;
        }
    } else if (makingNoProgress || severelyMisaligned) {
        lowProgressTimerS_ += dt;
        if (lowProgressTimerS_ > 1.45f) {
            // Initiate Stage 1: Controlled reversing before ever considering a reset!
            reverseRecoveryActive_ = true;
            reverseRecoveryTimerS_ = 0.0f;
            // If nose is near right wall (egoLateralM > 0), turn front wheels right (+1) while reversing
            // so the nose swings left back onto the centerline!
            if (std::fabs(egoLateralM) > 1.2f) {
                reverseSteerSign_ = (egoLateralM > 0.0f) ? 1.0f : -1.0f;
            } else {
                reverseSteerSign_ = (headingSin >= 0.0f) ? 1.0f : -1.0f;
            }
            ctrl.wantReverse   = true;
            ctrl.throttleInput = 0.60f;
            ctrl.steerInput    = reverseSteerSign_ * 0.85f;
            return ctrl;
        }
    } else if (alongTrackSpd > 3.2f && headingCos > 0.5f) {
        lowProgressTimerS_ = std::max(0.0f, lowProgressTimerS_ - dt * 2.0f);
    }

    // Also request immediate safe reset if car somehow fell far below road surface
    if ((egoState.position.y < curNode.center.y - 9.0f) || std::fabs(egoLateralM) > curNode.halfWidthM + 13.5f) {
        lowProgressTimerS_    = 0.0f;
        postResetGraceTimerS_ = 2.0f;
        outRequestSafeReset   = true;
        return ctrl;
    }

    // ------------------------------------------------------------------------
    // 2. Strategic Planned Speed & Slowly Varying Seeded Line Error (with Latency)
    // ------------------------------------------------------------------------
    // Speed- and curvature-adaptive lookahead distance (prevents chord-cutting across tight hairpin inside barriers!)
    const float localAbsK  = std::max(std::fabs(curNode.pathCurvature),
                                      std::fabs(planner_->sampleNodeAtS(egoTrackS + 12.0f).pathCurvature));
    const float lookaheadM = clampf((7.2f + 0.42f * std::max(0.0f, egoFwdSpd)) / (1.0f + 22.0f * localAbsK), 5.8f, 26.0f);
    const float targetS    = wrapPeriodic(egoTrackS + lookaheadM, trackLen);

    // Extra braking margin at 100 km/h (27.78 m/s): Blue=2m, Green=7m, Yellow=14m
    const float brakeShiftM = skill_.extraBrakeMarginAt100M * clampf(egoSpdMps / 27.78f, 0.15f, 1.50f);
    float rawPlanSpeed = planner_->sampleProfileValue(targetSpeedProfileMps_, egoTrackS);
    // Query minimum planned speed across the upcoming braking margin window
    for (float probeM : {0.35f * brakeShiftM, 0.75f * brakeShiftM, brakeShiftM + 3.5f, brakeShiftM + 10.0f}) {
        float probeSpd = planner_->sampleProfileValue(targetSpeedProfileMps_, egoTrackS + probeM);
        // Allow physical deceleration distance from current position to probeM
        float distAvail = std::max(0.0f, probeM - skill_.extraBrakeMarginAt100M * saturate(egoSpdMps / 27.78f));
        float allowedHere = std::sqrt(probeSpd * probeSpd + 2.0f * 7.6f * distAvail);
        rawPlanSpeed = std::min(rawPlanSpeed, allowedHere);
    }

    float baseTargetOffset = planner_->sampleProfileValue(baseOffsetProfileM_, targetS);

    // Slowly varying seeded wander (never frame-to-frame random steering noise!)
    float wanderWave = 0.65f * std::sin(elapsedDriveTimeS_ * kTwoPi * wanderFreqA_ + wanderPhaseA_)
                     + 0.35f * std::sin(elapsedDriveTimeS_ * kTwoPi * wanderFreqB_ + wanderPhaseB_);
    float wanderOffset = wanderWave * skill_.typicalLateralVariationM;
    float rawStrategicOffset = clampf(baseTargetOffset + wanderOffset,
                                      -curNode.safeHalfSpanM * 0.94f,
                                       curNode.safeHalfSpanM * 0.94f);

    // Push into decision-latency ring buffer & read delayed strategic plan
    if (!latencyPrimed_) {
        for (int i = 0; i < kLatencyBufSize; ++i) {
            latencyBuf_[i] = {rawStrategicOffset, rawPlanSpeed};
        }
        latencyPrimed_ = true;
    }
    latencyBuf_[latencyWriteHead_] = {rawStrategicOffset, rawPlanSpeed};
    int readIdx = (latencyWriteHead_ - latencyTicks_ + kLatencyBufSize) % kLatencyBufSize;
    latencyWriteHead_ = (latencyWriteHead_ + 1) % kLatencyBufSize;

    float plannedOffsetM  = latencyBuf_[readIdx].strategicOffsetM;
    float plannedSpeedMps = latencyBuf_[readIdx].strategicSpeedMps;

    // ------------------------------------------------------------------------
    // 3. Responsive Multi-Car Traffic Prediction, Overtaking & Collision Avoidance
    //    (Evaluated WITHOUT latency so emergency avoidance is responsive for every tier!)
    // ------------------------------------------------------------------------
    float minAllowedLat = -curNode.safeHalfSpanM;
    float maxAllowedLat =  curNode.safeHalfSpanM;
    float emergencySpeedCapMps = 999.0f;
    float emergencyBrakeReq    = 0.0f;

    bool rivalAheadFound = false;
    float closestAheadGapM = 999.0f;
    const TrafficCarObservation* leadThreat = nullptr;

    if (allCars && carCount > 1) {
        for (int i = 0; i < carCount; ++i) {
            const TrafficCarObservation& other = allCars[i];
            if (other.carIndex == carIndex_) continue;

            // Signed track distance from ego to other in [-trackLen/2, +trackLen/2]
            float ds = wrapPeriodic(other.trackS - egoTrackS + trackLen * 0.5f, trackLen) - trackLen * 0.5f;
            float dLat = other.lateralOffsetM - egoLateralM;

            // A. Side-by-side overlap protection: leave clean door-to-door racing room!
            if (ds > -5.4f && ds < 5.4f && std::fabs(dLat) < 3.6f) {
                const float kSideClearanceM = 2.38f;
                if (other.lateralOffsetM < egoLateralM) {
                    minAllowedLat = std::max(minAllowedLat, other.lateralOffsetM + kSideClearanceM);
                } else {
                    maxAllowedLat = std::min(maxAllowedLat, other.lateralOffsetM - kSideClearanceM);
                }
            }

            // B. Look ahead for slower / stalled cars within [3.5 m .. 58 m]
            if (ds >= 3.2f && ds < 58.0f) {
                float otherAlongSpd = dot(other.velocity, curNode.forward);
                float closingSpd = alongTrackSpd - otherAlongSpd;
                bool otherIsStalled = (otherAlongSpd < 7.0f);

                if ((closingSpd > 0.8f || otherIsStalled) && ds < closestAheadGapM) {
                    closestAheadGapM = ds;
                    leadThreat       = &other;
                    rivalAheadFound  = true;
                }
            }
        }
    }

    if (rivalAheadFound && leadThreat) {
        float otherAlongSpd = dot(leadThreat->velocity, curNode.forward);
        float closingSpd    = std::max(0.0f, alongTrackSpd - otherAlongSpd);
        bool  otherStalled  = (otherAlongSpd < 7.0f);
        float timeToGap     = (closingSpd > 0.25f) ? (closestAheadGapM / closingSpd) : 99.0f;

        // Evaluate Left vs Right passing corridor around leadThreat
        RacingLineNode aheadNode = planner_->sampleNodeAtS(leadThreat->trackS);
        float leftRoom  = leadThreat->lateralOffsetM - (-aheadNode.safeHalfSpanM);
        float rightRoom = aheadNode.safeHalfSpanM - leadThreat->lateralOffsetM;

        // Check if a third car blocks either corridor within +/- 12 m of leadThreat
        bool leftBlocked = (leftRoom < 2.35f);
        bool rightBlocked = (rightRoom < 2.35f);
        for (int i = 0; i < carCount; ++i) {
            const TrafficCarObservation& c3 = allCars[i];
            if (c3.carIndex == carIndex_ || c3.carIndex == leadThreat->carIndex) continue;
            float ds3 = wrapPeriodic(c3.trackS - leadThreat->trackS + trackLen * 0.5f, trackLen) - trackLen * 0.5f;
            if (std::fabs(ds3) < 11.0f) {
                if (c3.lateralOffsetM < leadThreat->lateralOffsetM - 1.1f) leftBlocked = true;
                if (c3.lateralOffsetM > leadThreat->lateralOffsetM + 1.1f) rightBlocked = true;
            }
        }

        float passTriggerHorizonS = 1.8f + 3.0f * skill_.overtakeConfidence;
        bool wantPass = otherStalled || (timeToGap < passTriggerHorizonS && closestAheadGapM < 36.0f);

        if (wantPass && (!leftBlocked || !rightBlocked)) {
            // Choose cleaner/wider side (preferring inside of upcoming turn & side closer to ego)
            float leftScore  = leftBlocked  ? -1e5f : (leftRoom  - 0.35f * std::fabs((leadThreat->lateralOffsetM - 2.45f) - egoLateralM) - aheadNode.pathCurvature * 14.0f);
            float rightScore = rightBlocked ? -1e5f : (rightRoom - 0.35f * std::fabs((leadThreat->lateralOffsetM + 2.45f) - egoLateralM) + aheadNode.pathCurvature * 14.0f);

            float passTargetLat = (rightScore >= leftScore)
                ? std::min(aheadNode.safeHalfSpanM,  leadThreat->lateralOffsetM + 2.50f)
                : std::max(-aheadNode.safeHalfSpanM, leadThreat->lateralOffsetM - 2.50f);

            desiredPassShiftM_  = passTargetLat - plannedOffsetM;
            overtakeHoldTimerS_ = 1.35f;

            // If still directly behind leadThreat's bumper before lateral move finishes, modulate speed safely!
            if (std::fabs(egoLateralM - leadThreat->lateralOffsetM) < 2.15f && closestAheadGapM < 20.0f) {
                float netBumperGap = std::max(0.5f, closestAheadGapM - 6.0f);
                float safeApproachSpd = std::max(otherAlongSpd - 0.4f, 0.0f) + std::sqrt(2.0f * 5.2f * netBumperGap);
                emergencySpeedCapMps = std::min(emergencySpeedCapMps, safeApproachSpd);
                if (closestAheadGapM < 9.5f && closingSpd > 0.8f) {
                    emergencyBrakeReq = saturate(closingSpd / 6.5f);
                }
            }
        } else {
            // No safe passing corridor available -> abandon pass and match lead car's pace cleanly!
            desiredPassShiftM_ = 0.0f;
            float netBumperGap = std::max(0.4f, closestAheadGapM - 6.2f);
            float followSpd = std::max(0.0f, otherAlongSpd) + std::sqrt(2.0f * 4.8f * netBumperGap) * 0.45f;
            if (closestAheadGapM < 18.0f) {
                emergencySpeedCapMps = std::min(emergencySpeedCapMps, followSpd);
            }
            if (closingSpd > 0.5f && closestAheadGapM < 14.0f) {
                float reqDecel = (closingSpd * closingSpd) / (2.0f * netBumperGap);
                emergencyBrakeReq = saturate(reqDecel / 8.5f);
            }
        }
    } else {
        if (overtakeHoldTimerS_ > 0.0f) {
            overtakeHoldTimerS_ = std::max(0.0f, overtakeHoldTimerS_ - dt);
        } else {
            desiredPassShiftM_ = lerpf(desiredPassShiftM_, 0.0f, saturate(dt * 1.6f));
        }
    }

    // Smoothly position laterally (gradual intent signaling, clamped strictly inside side-by-side & road bounds)
    if (minAllowedLat > maxAllowedLat) {
        float mid = 0.5f * (minAllowedLat + maxAllowedLat);
        minAllowedLat = mid;
        maxAllowedLat = mid;
    }
    float combinedDesiredLat = clampf(plannedOffsetM + desiredPassShiftM_, minAllowedLat, maxAllowedLat);
    float maxLatShiftRate = 2.6f; // m/s smooth lateral target slew
    smoothedLateralTargetM_ += clampf(combinedDesiredLat - smoothedLateralTargetM_, -maxLatShiftRate * dt, maxLatShiftRate * dt);
    smoothedLateralTargetM_ = clampf(smoothedLateralTargetM_, minAllowedLat, maxAllowedLat);

    // ------------------------------------------------------------------------
    // 4. Oscillation-Free Pure-Pursuit + Slip Damping Steering Controller
    // ------------------------------------------------------------------------
    const RacingLineNode aimNode = planner_->sampleNodeAtS(targetS);
    Vec3 aimWorld = aimNode.center + aimNode.right * clampf(smoothedLateralTargetM_, -aimNode.safeHalfSpanM, aimNode.safeHalfSpanM);

    Vec3 toAim = aimWorld - egoState.position;
    Vec3 egoFwd = egoState.forwardDir();
    Vec3 egoRgt = egoState.rightDir();
    float localFwd = std::max(1.5f, dot(toAim, egoFwd));
    float localRgt = dot(toAim, egoRgt);
    float distAim  = std::hypot(localFwd, localRgt);

    // Geometric pure-pursuit wheel angle: delta = atan(2 * L * sin(alpha) / Ld)
    float sinAlpha = localRgt / std::max(distAim, 1.0f);
    float ppSteerRad = std::atan2(2.0f * vehCfg_.wheelbaseM * sinAlpha, distAim);

    // Add gentle yaw-rate damping & rear-axle wet oversteer counter-steering
    float desiredYawRate = (egoFwdSpd / std::max(distAim, 3.0f)) * sinAlpha * 1.8f;
    // Note: in our right-handed frame (+Y up, -Z fwd, +X right), turning right (+steerAngleRad) rotates from -Z toward +X -> negative omega.y!
    float actualRightTurnRate = -dot(egoState.angularVel, egoState.upDir());
    float yawRateDamp = -0.075f * (actualRightTurnRate - desiredYawRate);

    float rearSlipCorrection = 0.0f;
    if (egoFwdSpd > 4.0f && egoState.wheels[2].inContact && egoState.wheels[3].inContact) {
        Vec3 hVel(egoState.linearVel.x, 0.0f, egoState.linearVel.z);
        float hLen = hVel.length();
        if (hLen > 3.5f) {
            Vec3 vDir = hVel * (1.0f / hLen);
            float bodySlipRad = std::atan2(dot(vDir, egoRgt), std::max(0.1f, dot(vDir, egoFwd)));
            if (std::fabs(bodySlipRad) > 0.045f) {
                rearSlipCorrection = bodySlipRad * 0.58f; // Smooth counter-steer into rear slide!
            }
        }
    }

    float desiredWheelAngleRad = ppSteerRad + yawRateDamp + rearSlipCorrection;

    // Normalize by VehiclePhysics's exact speed-sensitive maxSteer curve so desired angle maps 1:1!
    float spdRatio = std::fabs(egoFwdSpd) / vehCfg_.steerSpeedRefMps;
    float currentMaxSteerRad = vehCfg_.maxSteerHighSpeedRad
        + (vehCfg_.maxSteerLowSpeedRad - vehCfg_.maxSteerHighSpeedRad) / (1.0f + std::pow(spdRatio, 1.45f));
    ctrl.steerInput = clampf(desiredWheelAngleRad / std::max(currentMaxSteerRad, 0.05f), -1.0f, 1.0f);

    // ------------------------------------------------------------------------
    // 5. Longitudinal Speed, Wet Braking & Traction Modulation
    // ------------------------------------------------------------------------
    float finalTargetSpeedMps = std::min(plannedSpeedMps, emergencySpeedCapMps);

    // Reduce target throttle/speed slightly if tires are currently hydroplaning or sliding wide
    float maxWheelWaterMm = 0.0f;
    for (int w = 0; w < 4; ++w) {
        maxWheelWaterMm = std::max(maxWheelWaterMm, egoState.wheels[w].waterDepthMm);
    }
    float rearCombinedSlip = 0.5f * (egoState.wheels[2].combinedSlip + egoState.wheels[3].combinedSlip);

    float speedErr = finalTargetSpeedMps - egoFwdSpd;
    if (speedErr >= -0.4f && emergencyBrakeReq < 0.05f) {
        float rawThrottle = saturate(0.28f + speedErr * 0.24f) * skill_.throttleExitAggression + (speedErr > 3.0f ? 0.22f : 0.0f);
        // Smooth throttle trim under heavy steering angle or deep standing water to prevent wet spinouts
        float steerTrim = 1.0f - 0.32f * smoothstepf(0.45f, 0.95f, std::fabs(ctrl.steerInput));
        float wetTrim   = 1.0f - 0.26f * smoothstepf(2.0f, 9.0f, maxWheelWaterMm) * smoothstepf(0.20f, 0.75f, std::fabs(ctrl.steerInput));
        float slipTrim  = 1.0f - 0.55f * smoothstepf(0.30f, 0.95f, rearCombinedSlip);
        ctrl.throttleInput = saturate(rawThrottle * steerTrim * wetTrim * slipTrim);
        ctrl.brakeInput    = 0.0f;
    } else {
        float overSpeed = std::max(0.0f, -speedErr);
        float planBrake = saturate(overSpeed * 0.26f);
        ctrl.brakeInput    = std::max(planBrake, emergencyBrakeReq);
        ctrl.throttleInput = 0.0f;
    }

    return ctrl;
}

} // namespace cv
