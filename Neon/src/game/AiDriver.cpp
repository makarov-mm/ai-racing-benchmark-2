#include "game/AiDriver.h"
#include <cmath>
#include <algorithm>

namespace sc {

void AiDriver::init(const Track& track, CarArchetype archetype, uint64_t seed) {
    initWithProfile(track, aiProfileForArchetype(archetype), seed);
}

void AiDriver::initWithProfile(const Track& track, const AiSkillProfile& profile, uint64_t seed) {
    profile_ = profile;
    buildRacingLine(track);
    reset(seed);
}

void AiDriver::reset(uint64_t seed) {
    rng_ = Rng(seed ? seed : 0xA1B2C3D4E5F6ULL);
    wanderTarget_ = 0.0f;
    wanderCurrent_ = 0.0f;
    wanderTimer_ = 1.2f + rng_.nextFloat() * 1.4f;
    passOffsetCurrent_ = 0.0f;
    passSideLock_ = 0;
    passLockTimer_ = 0.0f;
    delayHead_ = 0;
    delayPrimed_ = false;
    stuckTimer_ = 0.0f;
    reverseTimer_ = 0.0f;
    reverseSteerDir_ = 1.0f;
    resetCooldown_ = 0.0f;
}

void AiDriver::buildRacingLine(const Track& track) {
    line_.clear();
    const auto& samples = track.samples();
    const int n = static_cast<int>(samples.size());
    if (n < 4) return;

    trackLength_ = track.totalLength();
    nodeSpacing_ = trackLength_ / static_cast<float>(n);
    line_.resize(static_cast<size_t>(n));

    // Step 1: Safe lateral corridor & Smooth Outside-Apex-Outside Racing Line
    // Using a Mexican-hat (DoG) curvature kernel: swings OUTSIDE before turn-in,
    // kisses the INSIDE apex at peak curvature, and tracks OUTSIDE on corner exit,
    // genuinely increasing corner radius without creating C0 wall-clamping kinks!
    std::vector<float> lat(static_cast<size_t>(n), 0.0f);
    std::vector<float> smoothC(static_cast<size_t>(n), 0.0f);
    for (int i = 0; i < n; ++i) {
        const TrackSample& s = samples[static_cast<size_t>(i)];
        float margin = 1.55f;
        float lim = std::max(1.2f, s.halfWidth - margin);
        line_[static_cast<size_t>(i)].s = s.s;
        line_[static_cast<size_t>(i)].safeLatMin = -lim;
        line_[static_cast<size_t>(i)].safeLatMax =  lim;

        float acc = 0.0f;
        for (int k = -6; k <= 6; ++k) acc += samples[static_cast<size_t>((i + k + n) % n)].curvature;
        smoothC[static_cast<size_t>(i)] = acc / 13.0f;
    }

    if (!track.isFlatTestStrip()) {
        const int shoulderShift = std::max(12, static_cast<int>(std::round(42.0f / std::max(nodeSpacing_, 0.5f))));
        for (int i = 0; i < n; ++i) {
            float cHere = smoothC[static_cast<size_t>(i)];
            float cPrev = smoothC[static_cast<size_t>((i - shoulderShift + n) % n)];
            float cNext = smoothC[static_cast<size_t>((i + shoulderShift) % n)];
            // Positive at apex (+inside), negative before & after corner (-outside)!
            float dog = cHere - 0.58f * (cPrev + cNext);
            float useLim = line_[static_cast<size_t>(i)].safeLatMax * clampf(profile_.apexCommitment, 0.15f, 0.92f);
            lat[static_cast<size_t>(i)] = clampf(dog * 260.0f * profile_.apexCommitment, -useLim, useLim);
        }
    }

    // Step 2: Puddle avoidance bias (higher skill profiles actively seek the dry line around deep pools!)
    if (!track.isFlatTestStrip() && profile_.puddleAvoidBias > 0.05f) {
        for (int i = 0; i < n; ++i) {
            const TrackSample& s = samples[static_cast<size_t>(i)];
            float limMin = line_[static_cast<size_t>(i)].safeLatMin;
            float limMax = line_[static_cast<size_t>(i)].safeLatMax;
            float curLat = lat[static_cast<size_t>(i)];
            float curDepth = track.evalWaterDepthMm(s.s, curLat);
            if (curDepth > 1.8f) {
                // Probe 7 candidate lateral positions for a noticeably drier line
                float bestLat = curLat;
                float bestCost = curDepth + std::fabs(curLat) * 0.05f;
                for (int c = 0; c <= 8; ++c) {
                    float f = static_cast<float>(c) / 8.0f;
                    float candLat = lerpf(limMin * 0.85f, limMax * 0.85f, f);
                    float d = track.evalWaterDepthMm(s.s, candLat);
                    float shiftPenalty = std::fabs(candLat - curLat) * 0.65f;
                    float cost = d + shiftPenalty;
                    if (cost < bestCost) {
                        bestCost = cost;
                        bestLat = candLat;
                    }
                }
                lat[static_cast<size_t>(i)] = lerpf(curLat, bestLat, profile_.puddleAvoidBias);
            }
        }
    }

    // Step 3: Smooth lateral profile (periodic Laplacian smoothing) so path is C2 smooth with zero kinks
    std::vector<float> tmp(static_cast<size_t>(n), 0.0f);
    for (int iter = 0; iter < 24; ++iter) {
        for (int i = 0; i < n; ++i) {
            float lPrev = lat[static_cast<size_t>((i - 1 + n) % n)];
            float lCurr = lat[static_cast<size_t>(i)];
            float lNext = lat[static_cast<size_t>((i + 1) % n)];
            float smoothed = 0.25f * lPrev + 0.50f * lCurr + 0.25f * lNext;
            tmp[static_cast<size_t>(i)] = clampf(smoothed,
                line_[static_cast<size_t>(i)].safeLatMin,
                line_[static_cast<size_t>(i)].safeLatMax);
        }
        lat.swap(tmp);
    }

    // Step 4: Compute true 3D geometric curvature along the planned racing line
    std::vector<Vec3> pathPts(static_cast<size_t>(n));
    for (int i = 0; i < n; ++i) {
        const TrackSample& s = samples[static_cast<size_t>(i)];
        line_[static_cast<size_t>(i)].latOffset = lat[static_cast<size_t>(i)];
        line_[static_cast<size_t>(i)].waterDepthMm = track.evalWaterDepthMm(s.s, lat[static_cast<size_t>(i)]);
        pathPts[static_cast<size_t>(i)] = s.pos + s.right * lat[static_cast<size_t>(i)];
    }

    auto computeCurvAt = [&](int i, int span) -> float {
        const Vec3& a = pathPts[static_cast<size_t>((i - span + n) % n)];
        const Vec3& b = pathPts[static_cast<size_t>(i)];
        const Vec3& c = pathPts[static_cast<size_t>((i + span) % n)];
        Vec2 v1(b.x - a.x, b.z - a.z);
        Vec2 v2(c.x - b.x, c.z - b.z);
        float l1 = length(v1);
        float l2 = length(v2);
        Vec2 v3(c.x - a.x, c.z - a.z);
        float l3 = length(v3);
        if (l1 < 0.1f || l2 < 0.1f || l3 < 0.1f) return 0.0f;
        float cross2D = std::fabs(v1.x * v2.y - v1.y * v2.x);
        // Menger curvature = 2 * |v1 x v2| / (|v1| * |v2| * |v3|)
        return (2.0f * cross2D) / (l1 * l2 * l3);
    };

    // Step 5: Physics-based speed limit at each node (curvature + banking + shared water depth)
    constexpr float GRAVITY = 9.81f;
    // Clean tire lateral sweet spot (~0.92g dry) matching our real sports coupe's ~1.12 peak mu
    // minus longitudinal/load-transfer headroom so Expert (0.97) drives on the clean edge of grip!
    constexpr float BASE_CORNER_MU = 0.92f;
    constexpr float MAX_STRAIGHT_SPEED = 66.0f; // ~238 km/h

    for (int i = 0; i < n; ++i) {
        const TrackSample& s = samples[static_cast<size_t>(i)];
        float kMed  = computeCurvAt(i, 6);
        float kWide = computeCurvAt(i, 10);
        // Smooth geometric path curvature (outside-apex-outside line legitimately reduces curvature!)
        float kEff  = std::max(kMed, kWide * 0.95f);
        line_[static_cast<size_t>(i)].curvature = kEff;

        WaterSample ws = track.evalWaterAt(s.s, lat[static_cast<size_t>(i)]);
        float depthNorm = saturate(ws.depthMm / 12.0f);
        float wetScale = clampf(1.0f - 0.14f * ws.dampMask - 0.28f * depthNorm, 0.45f, 1.0f);
        if (ws.dampMask > 0.15f || ws.depthMm > 0.5f) {
            wetScale *= profile_.wetSpeedCaution;
        }

        // Banking aids cornering when banked into the turn
        float bankAssist = std::fabs(std::sin(s.bankingRad)) * 0.65f;
        float maxLatAccel = (BASE_CORNER_MU * wetScale + bankAssist) * GRAVITY;
        if (s.slope < -0.02f) {
            maxLatAccel *= clampf(1.0f + s.slope * 1.3f, 0.84f, 1.0f);
        }

        float vCorner = MAX_STRAIGHT_SPEED;
        if (kEff > 1e-4f) {
            vCorner = std::sqrt(maxLatAccel / kEff) * profile_.cornerSpeedFraction;
        }
        if (ws.depthMm > 4.0f) {
            float hydroCap = lerpf(56.0f, 38.0f, saturate((ws.depthMm - 4.0f) / 8.0f)) * profile_.wetSpeedCaution;
            vCorner = std::min(vCorner, hydroCap);
        }

        line_[static_cast<size_t>(i)].targetSpeed = clampf(vCorner, 9.5f, MAX_STRAIGHT_SPEED);
    }

    // Step 6: Backward Braking Propagation (2 full periodic loops around closed track!)
    // Car stops from 100 km/h in ~42m (~9.1 m/s^2); scale safely by skill's extraBrakeMarginAt100M
    float marginFactor = 1.0f + (profile_.extraBrakeMarginAt100M / 28.0f);
    for (int pass = 0; pass < 2; ++pass) {
        for (int i = n - 1; i >= 0; --i) {
            int nextIdx = (i + 1) % n;
            const TrackSample& s = samples[static_cast<size_t>(i)];
            WaterSample ws = track.evalWaterAt(s.s, lat[static_cast<size_t>(i)]);
            float wetScale = clampf(1.0f - 0.14f * ws.dampMask - 0.30f * saturate(ws.depthMm / 12.0f), 0.48f, 1.0f);

            float baseBrakeA = (8.8f * wetScale) / marginFactor;
            float netBrakeA = std::max(2.8f, baseBrakeA + GRAVITY * s.slope);

            float vNext = line_[static_cast<size_t>(nextIdx)].targetSpeed;
            float vMaxHere = std::sqrt(vNext * vNext + 2.0f * netBrakeA * nodeSpacing_);
            if (vMaxHere < line_[static_cast<size_t>(i)].targetSpeed) {
                line_[static_cast<size_t>(i)].targetSpeed = vMaxHere;
            }
        }
    }

    // Step 7: Forward Acceleration Propagation (2 periodic loops) so target speeds match real car accel
    for (int pass = 0; pass < 2; ++pass) {
        for (int i = 0; i < n; ++i) {
            int prevIdx = (i - 1 + n) % n;
            const TrackSample& s = samples[static_cast<size_t>(i)];
            float vPrev = line_[static_cast<size_t>(prevIdx)].targetSpeed;
            float accelA = std::max(1.8f, (5.4f - 0.045f * vPrev) * profile_.maxThrottleFrac - GRAVITY * s.slope);
            float vReachable = std::sqrt(vPrev * vPrev + 2.0f * accelA * nodeSpacing_);
            line_[static_cast<size_t>(i)].targetSpeed = std::min(line_[static_cast<size_t>(i)].targetSpeed, vReachable);
        }
    }
}

AiRacingNode AiDriver::sampleLineAtS(const Track& track, float s) const {
    if (line_.empty()) return {};
    float sw = track.wrapS(s);
    int n = static_cast<int>(line_.size());
    float fIdx = (sw / trackLength_) * static_cast<float>(n);
    int i0 = static_cast<int>(std::floor(fIdx)) % n;
    if (i0 < 0) i0 += n;
    int i1 = (i0 + 1) % n;
    float a = fIdx - std::floor(fIdx);

    const AiRacingNode& n0 = line_[static_cast<size_t>(i0)];
    const AiRacingNode& n1 = line_[static_cast<size_t>(i1)];
    AiRacingNode out;
    out.s = sw;
    out.latOffset = lerpf(n0.latOffset, n1.latOffset, a);
    out.safeLatMin = lerpf(n0.safeLatMin, n1.safeLatMin, a);
    out.safeLatMax = lerpf(n0.safeLatMax, n1.safeLatMax, a);
    out.curvature = lerpf(n0.curvature, n1.curvature, a);
    out.targetSpeed = lerpf(n0.targetSpeed, n1.targetSpeed, a);
    out.waterDepthMm = lerpf(n0.waterDepthMm, n1.waterDepthMm, a);
    return out;
}

ControlInput AiDriver::computeInput(const Track& track,
                                    const VehiclePhysics& selfCar,
                                    int selfIndex,
                                    const std::vector<AiTrafficCar>& allCars,
                                    bool raceActive,
                                    float dt,
                                    AiStepDiagnostics* outDiag)
{
    ControlInput out{};
    out.useAnalog = true;

    if (outDiag) *outDiag = {};
    if (!raceActive || line_.empty()) {
        // On grid countdown: lightly blip throttle for presence, held firmly by RaceManager
        out.throttleAxis = 0.25f;
        return out;
    }

    if (resetCooldown_ > 0.0f) resetCooldown_ = std::max(0.0f, resetCooldown_ - dt);

    TrackProjection proj = track.projectPoint(selfCar.position());
    float myS = proj.s;
    float myLat = proj.lateral;
    float fwdSpd = selfCar.forwardSpeedMps();
    float spd = selfCar.speedMps();

    // Update slowly varying seeded line error (smooth wandering within lateralVariationM)
    wanderTimer_ -= dt;
    if (wanderTimer_ <= 0.0f) {
        wanderTarget_ = rng_.range(-profile_.lateralVariationM, profile_.lateralVariationM);
        wanderTimer_ = rng_.range(1.8f, 3.4f);
    }
    wanderCurrent_ = lerpf(wanderCurrent_, wanderTarget_, 1.0f - std::exp(-1.1f * dt));

    // Helper for signed wrapped forward distance along closed track: (-L/2 .. +L/2]
    auto signedDeltaS = [&](float fromS, float toS) -> float {
        float d = toS - fromS;
        if (d > trackLength_ * 0.5f) d -= trackLength_;
        if (d < -trackLength_ * 0.5f) d += trackLength_;
        return d;
    };

    // ------------------------------------------------------------------------
    // 1. Bounded Stuck Detection & Recovery (Reverse First, Then Legal Reset)
    // ------------------------------------------------------------------------
    float progressSpeed = dot(selfCar.linearVelocity(), proj.sample.tangent);
    bool blockedBySlowTraffic = false;
    for (const auto& other : allCars) {
        if (other.carIndex == selfIndex) continue;
        float ds = signedDeltaS(myS, other.s);
        if (ds > 2.5f && ds < 10.5f && std::fabs(other.lateral - myLat) < 2.3f && other.forwardSpeed < 4.0f) {
            blockedBySlowTraffic = true;
            break;
        }
    }

    bool overturned = selfCar.orientation().up().y < 0.45f;
    bool offRoadHard = std::fabs(myLat) > proj.sample.halfWidth + 2.8f;

    if (reverseTimer_ > 0.0f) {
        reverseTimer_ -= dt;
        // Actively reverse & steer away from barrier/edge
        out.brakeAxis = 1.0f; // Holds brake -> engages reverse -> accelerates backward
        out.throttleAxis = 0.0f;
        out.steerAxis = reverseSteerDir_;
        if (outDiag) outDiag->reversingRecovery = true;

        // If we are still trapped after reversing, allow escalation to legal reset
        if (progressSpeed > -0.6f && spd < 1.2f) {
            stuckTimer_ += dt;
        }
        if ((stuckTimer_ > 5.2f || overturned) && resetCooldown_ <= 0.0f) {
            if (outDiag) outDiag->requestLegalReset = true;
            stuckTimer_ = 0.0f;
            reverseTimer_ = 0.0f;
            resetCooldown_ = 4.0f;
        }
        return out;
    }

    if (overturned && resetCooldown_ <= 0.0f) {
        if (outDiag) outDiag->requestLegalReset = true;
        stuckTimer_ = 0.0f;
        resetCooldown_ = 4.0f;
        return out;
    }

    if (progressSpeed < 1.3f && !blockedBySlowTraffic) {
        stuckTimer_ += dt;
    } else if (progressSpeed > 3.5f && !offRoadHard) {
        stuckTimer_ = std::max(0.0f, stuckTimer_ - dt * 2.5f);
    }

    if (stuckTimer_ > 1.55f && stuckTimer_ < 4.4f) {
        // Phase 1 recovery: controlled reverse away from the nearest barrier side!
        reverseTimer_ = 1.35f;
        reverseSteerDir_ = (myLat >= 0.0f) ? 0.85f : -0.85f; // Backing up with wheel turned toward wall swings nose toward track center!
        out.brakeAxis = 1.0f;
        out.steerAxis = reverseSteerDir_;
        if (outDiag) outDiag->reversingRecovery = true;
        return out;
    }

    if (stuckTimer_ >= 4.4f && resetCooldown_ <= 0.0f) {
        // Phase 2 recovery: request legal reset behind last valid progress (+3.0s penalty)
        if (outDiag) outDiag->requestLegalReset = true;
        stuckTimer_ = 0.0f;
        resetCooldown_ = 4.5f;
        return out;
    }

    // ------------------------------------------------------------------------
    // 2. Base Planned Line + Speed Lookahead
    // ------------------------------------------------------------------------
    AiRacingNode nodeHere = sampleLineAtS(track, myS);
    float lookSpeedDist = clampf(6.0f + spd * 0.25f, 6.0f, 22.0f);
    AiRacingNode nodeSpeed = sampleLineAtS(track, myS + lookSpeedDist);
    AiRacingNode nodeCorner = sampleLineAtS(track, myS + lookSpeedDist * 1.9f);

    float baseLat = clampf(nodeHere.latOffset + wanderCurrent_, nodeHere.safeLatMin, nodeHere.safeLatMax);
    float baseTargetSpeed = std::min(nodeHere.targetSpeed, nodeSpeed.targetSpeed);

    // ------------------------------------------------------------------------
    // 3. Traffic Prediction, Passing Corridors, Side-by-Side & Emergency Avoidance
    // ------------------------------------------------------------------------
    float desiredPassOffset = 0.0f;
    float trafficSpeedCap = 100.0f;
    bool avoidingTraffic = false;
    bool emergencyAvoid = false;
    bool sideLeftBlocked = false;
    bool sideRightBlocked = false;
    float sideMinLat = nodeHere.safeLatMin;
    float sideMaxLat = nodeHere.safeLatMax;

    if (passLockTimer_ > 0.0f) {
        passLockTimer_ = std::max(0.0f, passLockTimer_ - dt);
        if (passLockTimer_ <= 0.0f) passSideLock_ = 0;
    }

    const float myHalfW = selfCar.params().width * 0.5f;

    // 3a. Side-by-side spatial awareness (never crowd or drift into a car alongside!)
    for (const auto& other : allCars) {
        if (other.carIndex == selfIndex) continue;
        float ds = signedDeltaS(myS, other.s);
        if (ds >= -5.6f && ds <= 5.8f) {
            float minSep = myHalfW + other.width * 0.5f + 0.72f;
            float dLat = other.lateral - myLat;
            if (dLat > 0.0f && dLat < minSep + 1.4f) {
                // Car on our RIGHT -> clamp our right boundary to stay clear
                sideRightBlocked = true;
                sideMaxLat = std::min(sideMaxLat, other.lateral - minSep);
                avoidingTraffic = true;
            } else if (dLat <= 0.0f && -dLat < minSep + 1.4f) {
                // Car on our LEFT -> clamp our left boundary to stay clear
                sideLeftBlocked = true;
                sideMinLat = std::max(sideMinLat, other.lateral + minSep);
                avoidingTraffic = true;
            }
        }
    }
    if (sideMinLat > sideMaxLat) {
        float mid = 0.5f * (sideMinLat + sideMaxLat);
        sideMinLat = sideMaxLat = clampf(mid, nodeHere.safeLatMin, nodeHere.safeLatMax);
    }

    // 3b. Evaluate closest threatening car ahead within [4m .. 58m]
    const AiTrafficCar* threat = nullptr;
    float threatDs = 1e9f;
    float threatClosing = 0.0f;
    float threatTtc = 1e9f;

    for (const auto& other : allCars) {
        if (other.carIndex == selfIndex) continue;
        float ds = signedDeltaS(myS, other.s);
        if (ds <= 3.8f || ds > 58.0f) continue;

        float closing = fwdSpd - other.forwardSpeed;
        float predT = clampf(ds / std::max(spd, 8.0f), 0.25f, 1.8f);
        float predOtherLat = clampf(other.lateral + other.lateralSpeed * predT * 0.45f,
                                    nodeHere.safeLatMin - 1.5f, nodeHere.safeLatMax + 1.5f);
        float latDiff = std::fabs(predOtherLat - (baseLat + passOffsetCurrent_));
        float safeLat = myHalfW + other.width * 0.5f + 0.85f;

        bool stalledAhead = (other.forwardSpeed < 4.5f && fwdSpd > 6.0f && ds < 48.0f);
        bool closingThreat = (closing > 0.6f && ds < 46.0f);
        bool closeTail = (ds < 14.0f && fwdSpd > 4.0f);

        if ((latDiff < safeLat + 0.7f) && (stalledAhead || closingThreat || closeTail)) {
            float ttc = (ds - 4.8f) / std::max(closing, 0.25f);
            if (ds < threatDs) {
                threat = &other;
                threatDs = ds;
                threatClosing = closing;
                threatTtc = ttc;
            }
        }
    }

    if (threat) {
        avoidingTraffic = true;
        float safeLat = myHalfW + threat->width * 0.5f + 0.92f;
        float stalled = (threat->forwardSpeed < 5.5f) ? 1.0f : 0.0f;

        // Evaluate left vs right passing corridor around the car ahead
        float leftCand  = threat->lateral - safeLat;
        float rightCand = threat->lateral + safeLat;
        bool leftFits   = (leftCand >= sideMinLat - 0.15f) && !sideLeftBlocked;
        bool rightFits  = (rightCand <= sideMaxLat + 0.15f) && !sideRightBlocked;

        // Check if a 3rd car occupies either corridor within [-6m, +22m] of the threat
        for (const auto& third : allCars) {
            if (third.carIndex == selfIndex || third.carIndex == threat->carIndex) continue;
            float dsThird = signedDeltaS(myS, third.s);
            if (dsThird > -4.0f && dsThird < threatDs + 18.0f) {
                if (std::fabs(third.lateral - leftCand) < safeLat) leftFits = false;
                if (std::fabs(third.lateral - rightCand) < safeLat) rightFits = false;
            }
        }

        // Emergency avoidance (stalled car or imminent contact!) operates immediately for ALL skills
        bool isEmergency = (stalled > 0.5f && threatDs < 42.0f) || (threatTtc < 1.35f && threatDs < 26.0f) || (threatDs < 10.0f && threatClosing > 3.5f);
        if (isEmergency) {
            emergencyAvoid = true;
        }

        // Check if corner ahead is too tight for a safe non-emergency pass
        bool tightCornerAhead = (std::max(nodeHere.curvature, nodeCorner.curvature) > 0.0155f);
        bool canAttemptPass = (leftFits || rightFits) && (isEmergency || (!tightCornerAhead && (profile_.passCommitment > 0.35f || threatClosing > 2.5f)));

        if (canAttemptPass) {
            int chosenSide = 0;
            if (leftFits && rightFits) {
                if (passSideLock_ != 0) {
                    chosenSide = passSideLock_;
                } else {
                    // Score both sides: prefer wider room, less standing water, closer to current side
                    float leftRoom  = leftCand - sideMinLat;
                    float rightRoom = sideMaxLat - rightCand;
                    float leftWater  = track.evalWaterDepthMm(myS + threatDs, leftCand);
                    float rightWater = track.evalWaterDepthMm(myS + threatDs, rightCand);
                    float scoreL = leftRoom * 1.4f - leftWater * 0.25f - std::fabs(leftCand - myLat) * 0.5f;
                    float scoreR = rightRoom * 1.4f - rightWater * 0.25f - std::fabs(rightCand - myLat) * 0.5f;
                    chosenSide = (scoreL >= scoreR) ? -1 : 1;
                }
            } else if (leftFits) {
                chosenSide = -1;
            } else {
                chosenSide = 1;
            }

            passSideLock_ = chosenSide;
            passLockTimer_ = isEmergency ? 1.6f : 1.1f;

            float passTargetLat = clampf((chosenSide < 0) ? leftCand : rightCand, sideMinLat, sideMaxLat);
            desiredPassOffset = passTargetLat - baseLat;

            // If we haven't cleared laterally yet and are closing rapidly on a stalled car, scrub speed cleanly!
            float currLatGap = std::fabs(myLat - threat->lateral);
            if (isEmergency && currLatGap < safeLat * 0.85f && threatDs < 24.0f) {
                float safeV = std::max(threat->forwardSpeed, std::sqrt(std::max(0.0f, (threatDs - 6.5f) * 11.0f)));
                trafficSpeedCap = std::min(trafficSpeedCap, safeV);
            }
        } else {
            // Abort pass: tuck cleanly behind & match safe following speed
            float followDist = std::max(7.5f, 5.5f + fwdSpd * 0.35f);
            float distErr = threatDs - followDist;
            float safeV = std::max(0.0f, threat->forwardSpeed + distErr * 0.85f);
            trafficSpeedCap = std::min(trafficSpeedCap, safeV);
            if (threatDs < 12.0f && threatClosing > 1.5f) {
                emergencyAvoid = true;
            }
        }
    }

    // Smoothly ramp pass lateral offset (never snap sideways abruptly, except slightly faster in emergency)
    float maxLatShiftRate = emergencyAvoid ? 4.8f : 2.3f;
    float latStep = clampf(desiredPassOffset - passOffsetCurrent_, -maxLatShiftRate * dt, maxLatShiftRate * dt);
    passOffsetCurrent_ += latStep;

    float plannedLat = clampf(baseLat + passOffsetCurrent_, sideMinLat, sideMaxLat);
    float plannedSpeed = std::min(baseTargetSpeed, trafficSpeedCap);

    // ------------------------------------------------------------------------
    // 4. Decision Latency Buffer (Emergency avoidance bypasses strategic delay!)
    // ------------------------------------------------------------------------
    DelayedCommand freshCmd{plannedLat, plannedSpeed, avoidingTraffic};
    if (!delayPrimed_) {
        delayRing_.fill(freshCmd);
        delayPrimed_ = true;
    }
    delayRing_[static_cast<size_t>(delayHead_)] = freshCmd;

    int delayTicks = std::clamp(static_cast<int>(std::round(profile_.decisionLatencySec / std::max(dt, 0.001f))),
                                0, MAX_DELAY_TICKS - 1);
    int readIdx = (delayHead_ - delayTicks + MAX_DELAY_TICKS) % MAX_DELAY_TICKS;
    delayHead_ = (delayHead_ + 1) % MAX_DELAY_TICKS;

    DelayedCommand execCmd = delayRing_[static_cast<size_t>(readIdx)];
    if (emergencyAvoid || sideLeftBlocked || sideRightBlocked) {
        // Immediate hazard response for all skill levels
        execCmd.targetLat = plannedLat;
        execCmd.targetSpeed = std::min(execCmd.targetSpeed, plannedSpeed);
    }
    execCmd.targetLat = clampf(execCmd.targetLat, sideMinLat, sideMaxLat);

    // ------------------------------------------------------------------------
    // 5. Smooth Pure-Pursuit + Heading/Yaw-Rate Stabilized Steering
    // ------------------------------------------------------------------------
    float lookDist = clampf(7.5f + spd * 0.34f, 7.5f, 26.0f);
    if (emergencyAvoid) lookDist = std::min(lookDist, 11.5f);

    float aimS = track.wrapS(myS + lookDist);
    TrackSample aimTrack = track.sampleAtS(aimS);
    AiRacingNode aimNode = sampleLineAtS(track, aimS);
    // Blend current target offset toward aim node offset so corners flow smoothly
    float aimLat = clampf(lerpf(execCmd.targetLat, aimNode.latOffset + passOffsetCurrent_ + wanderCurrent_, 0.55f),
                          aimNode.safeLatMin, aimNode.safeLatMax);
    if (sideLeftBlocked || sideRightBlocked || emergencyAvoid) {
        aimLat = execCmd.targetLat;
    }

    Vec3 aimPoint = aimTrack.pos + aimTrack.right * aimLat;
    Vec3 toAim = aimPoint - selfCar.position();

    Vec3 carFwd = selfCar.orientation().forward();
    Vec3 carRight = selfCar.driverRight();
    float localFwd = dot(toAim, carFwd);
    float localRight = dot(toAim, carRight);

    float angleToAim = std::atan2(localRight, std::max(localFwd, 2.0f));

    // Speed-dependent current max steer angle (mirrors VehiclePhysics)
    float speedFactor = saturate((spd - 8.0f) / 58.0f);
    float maxSteer = lerpf(selfCar.params().maxSteerLowSpeedRad, selfCar.params().maxSteerHighSpeedRad,
                           std::pow(speedFactor, 0.72f));

    // Yaw rate & side-slip damping (stabilizes oversteer on wet asphalt naturally through front wheels!)
    float yawRateRight = -selfCar.angularVelocity().y; // + when turning right
    float slipAngle = (fwdSpd > 4.0f) ? std::atan2(selfCar.lateralSpeedMps(), fwdSpd) : 0.0f;

    float desiredWheelAngle = angleToAim * 1.18f - yawRateRight * 0.14f + slipAngle * 0.35f;
    float steerNorm = clampf(desiredWheelAngle / std::max(maxSteer, 0.12f), -1.0f, 1.0f);

    // Extra off-track pull back onto asphalt if pushed onto grass/gravel
    if (std::fabs(myLat) > proj.sample.halfWidth - 0.5f) {
        execCmd.targetSpeed = std::min(execCmd.targetSpeed, 22.0f);
    }

    out.steerAxis = steerNorm;

    // ------------------------------------------------------------------------
    // 6. Smooth Throttle / Brake Control (Wet-Aware Traction Management)
    // ------------------------------------------------------------------------
    float speedErr = execCmd.targetSpeed - fwdSpd;

    // Reduce throttle demand proportionally to severe rear slip (realistic driver throttle modulation!)
    float rearSlip = 0.5f * (std::fabs(selfCar.wheels()[2].slipRatio) + std::fabs(selfCar.wheels()[3].slipRatio));
    float slipBackoff = 1.0f - smoothstep(0.18f, 0.55f, rearSlip) * 0.55f;
    // Also ease throttle if heavily steering at high slip angle
    float driftBackoff = 1.0f - smoothstep(0.16f, 0.42f, std::fabs(slipAngle)) * 0.48f;

    if (speedErr >= -0.35f) {
        float rawTh = saturate((speedErr + 1.1f) / 3.8f) * profile_.maxThrottleFrac;
        out.throttleAxis = clampf(rawTh * slipBackoff * driftBackoff, 0.0f, 1.0f);
        out.brakeAxis = 0.0f;
    } else {
        // Progressive braking — NEVER hold brake when already nearly stopped (avoids accidental Reverse engagement!)
        float overSpeed = -speedErr;
        out.throttleAxis = 0.0f;
        if (fwdSpd > 1.2f) {
            out.brakeAxis = clampf((overSpeed - 0.25f) / 3.0f, 0.0f, 1.0f);
            if (emergencyAvoid && overSpeed > 1.2f) {
                out.brakeAxis = std::max(out.brakeAxis, 0.90f);
            }
        } else {
            out.brakeAxis = 0.0f;
        }
    }

    if (outDiag) {
        outDiag->targetSpeedMps = execCmd.targetSpeed;
        outDiag->targetLateralM = execCmd.targetLat;
        outDiag->avoidingTraffic = avoidingTraffic;
        outDiag->emergencyAvoid = emergencyAvoid;
    }

    return out;
}

} // namespace sc
