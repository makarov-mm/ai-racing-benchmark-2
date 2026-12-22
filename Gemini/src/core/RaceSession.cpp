#include "core/RaceSession.h"
#include <fstream>
#include <cmath>
#include <cstdio>
#include <algorithm>

namespace cv {

void RaceSession::initialize(const Track* track, const std::wstring& recordsFilePath) {
    initializeSession(track, SessionMode::TimeTrialSolo, recordsFilePath, 42ULL);
}

void RaceSession::initializeSession(
    const Track* track, SessionMode mode,
    const std::wstring& recordsFilePath, uint64_t drivingSeed)
{
    track_          = track;
    mode_           = mode;
    activeCarCount_ = (mode == SessionMode::Race4Car) ? 4 : 1;
    drivingSeed_    = drivingSeed;
    recordsPath_    = recordsFilePath;
    sessionHasBestLap_ = false;
    sessionBestLapS_   = 0.0f;

    if (track_) {
        planner_.build(*track_);
    }

    loadRecords();
    restartRace();
}

void RaceSession::setPlayerAiOverride(bool enabled, AiSkillTier tier) {
    playerAiOverride_ = enabled;
    playerAiTier_     = tier;
    if (enabled && track_ && planner_.isBuilt()) {
        cars_[0].aiController.initialize(0, tier, &planner_, cars_[0].physics.config(), drivingSeed_ ^ 0xA55A5AA5ULL);
    }
}

void RaceSession::restartRace() {
    phase_              = RacePhase::Countdown;
    paused_             = false;
    countdownTimerS_    = 3.0f;
    goBannerTimerS_     = 0.0f;
    raceClockS_         = 0.0f;
    postFinishGraceS_   = kPostFinishGraceWindowS;
    allCarsConcluded_   = false;

    accumulatorS_       = 0.0f;
    interpAlpha_        = 1.0f;
    lastSubsteps_       = 0;
    executedTicksTotal_ = 0;

    warningText_.clear();
    warningTimerS_      = 0.0f;
    rankChangeText_.clear();
    rankChangeTimerS_   = 0.0f;
    eventLog_.clear();
    newLapRecordSet_    = false;
    newRaceRecordSet_   = false;

    // Grid order in 4-car race (Section 4):
    //   Slot 0 (P1): Yellow / Rookie       (carIndex = 3)
    //   Slot 1 (P2): Green  / Intermediate (carIndex = 2)
    //   Slot 2 (P3): Blue   / Expert       (carIndex = 1)
    //   Slot 3 (P4): Player / Red Coupe    (carIndex = 0)
    const CarArchetype kArchs[4] = {
        CarArchetype::PlayerRedCoupe,
        CarArchetype::BlueMidEngine,
        CarArchetype::GreenFastbackGT,
        CarArchetype::YellowHotHatch
    };
    const AiSkillTier kTiers[4] = {
        playerAiTier_,
        AiSkillTier::ExpertBlue,
        AiSkillTier::IntermediateGreen,
        AiSkillTier::RookieYellow
    };
    const int kGridSlots[4] = {
        (mode_ == SessionMode::Race4Car) ? 3 : 0, // Player = P4 in race, P1 solo
        2,                                         // Blue   = P3
        1,                                         // Green  = P2
        0                                          // Yellow = P1
    };

    for (int c = 0; c < activeCarCount_; ++c) {
        CarRaceEntry& e = cars_[c];
        VehicleConfig cfg{};
        cfg.applyArchetypeGeometry(kArchs[c]);

        e = CarRaceEntry{};
        e.carIndex  = c;
        e.gridSlot  = kGridSlots[c];
        e.archetype = kArchs[c];
        e.isAi      = (c > 0) || playerAiOverride_;
        e.aiTier    = kTiers[c];
        e.physics.setConfig(cfg);
        e.liveRank  = e.gridSlot + 1;
        e.prevRank  = e.liveRank;

        Vec3 spawnPos(0.0f, 0.56f, 0.0f);
        Quat spawnRot = Quat::identity();
        if (track_) {
            if (mode_ == SessionMode::Race4Car) {
                track_->getGridSlotPose(e.gridSlot, 4, spawnPos, spawnRot);
            } else {
                track_->getStartPose(spawnPos, spawnRot);
            }
        }
        e.physics.reset(spawnPos, spawnRot);
        if (track_) {
            // Settle suspension springs onto local banked asphalt before the countdown!
            e.physics.settleOnTrack(track_, 72);
            e.trackS = track_->findNearestTrackS(e.physics.state().position, &e.lateralOffsetM, nullptr);
            e.lastValidTrackS = e.trackS;
        }
        e.teleportedFlag = true;

        if (e.isAi && planner_.isBuilt()) {
            e.aiController.initialize(c, e.aiTier, &planner_, cfg, drivingSeed_);
        }
    }

    updateContinuousProgressAndStandings(false);
    for (int c = 0; c < activeCarCount_; ++c) {
        cars_[c].prevRank = cars_[c].liveRank;
    }
}

void RaceSession::setPaused(bool paused) {
    paused_ = paused;
}

bool RaceSession::consumeTeleportFlag() {
    return consumeCarTeleportFlag(0);
}

bool RaceSession::consumeCarTeleportFlag(int idx) {
    if (idx < 0 || idx >= activeCarCount_) return false;
    bool v = cars_[idx].teleportedFlag;
    cars_[idx].teleportedFlag = false;
    return v;
}

void RaceSession::setWarning(const std::string& msg, float durationS) {
    warningText_   = msg;
    warningTimerS_ = durationS;
}

void RaceSession::setRankExplanation(const std::string& msg, float durationS) {
    rankChangeText_  = msg;
    rankChangeTimerS_= durationS;
}

void RaceSession::logEvent(const std::string& msg) {
    char prefix[48];
    std::snprintf(prefix, sizeof(prefix), "[t=%.2fs] ", raceClockS_);
    eventLog_.push_back(std::string(prefix) + msg);
}

const char* RaceSession::lapStatusDiagnostic() const {
    const CarRaceEntry& p = cars_[0];
    if (phase_ == RacePhase::Countdown) return "Grid countdown (restrained)";
    if (p.finished)                     return "Finished (2 valid laps)";
    if (p.missedGateViolation)          return "Invalid: skipped gate (press R to recover)";
    if (p.wrongWayActive)               return "Wrong way!";
    if (p.currentLapPenaltyS > 0.0f)    return "Valid lap (with time penalty)";
    return "Clean valid lap";
}

void RaceSession::respawnToSafeTrack() {
    resetCarToSafeTrack(0, "player pressed R");
}

void RaceSession::resetCarToSafeTrack(int carIndex, const char* reasonLabel) {
    if (!track_ || track_->gates().empty()) return;
    if (carIndex < 0 || carIndex >= activeCarCount_) return;
    CarRaceEntry& e = cars_[carIndex];
    if (e.finished || e.dnf) return;

    const auto& gates = track_->gates();
    const float trackLen = track_->totalLength();
    Vec3 spawnPos;
    Quat spawnRot;

    if (e.completedLaps == 0 && e.gatesPassedThisLap == 0 && e.nextGateIdx == 0) {
        if (mode_ == SessionMode::Race4Car) {
            track_->getGridSlotPose(e.gridSlot, 4, spawnPos, spawnRot);
        } else {
            track_->getStartPose(spawnPos, spawnRot);
        }
    } else {
        // Select a clear position BEHIND the last validated progress point (never silently advancing!)
        uint32_t safeIdx = e.lastPassedGateIdx % static_cast<uint32_t>(gates.size());
        float baseS = wrapPeriodic(gates[safeIdx].trackS + 2.2f, trackLen);

        // Traffic check across candidate longitudinal & lateral slots so we never drop on top of an approaching rival!
        const float backOffsets[3] = {0.0f, -5.5f, -11.0f};
        const float latCandidates[3] = {0.0f, -2.35f, 2.35f};
        bool foundClear = false;
        Vec3 bestPos;
        Quat bestRot = Quat::identity();
        float bestMinClearance = -1.0f;

        for (float bOff : backOffsets) {
            float candS = wrapPeriodic(baseS + bOff, trackLen);
            // Keep ahead of gate plane by at least 1.5 m when bOff == 0 so gate isn't double-triggered,
            // or if shifted behind the gate plane, roll gate state consistently? Even cleaner: keep candS >= gates[safeIdx].trackS + 1.5f
            // OR between gates[safeIdx].trackS + 1.5f and lastValidTrackS - 3.5f!
            float validLead = wrapPeriodic(e.lastValidTrackS - gates[safeIdx].trackS, trackLen);
            if (validLead > 6.0f && validLead < 180.0f) {
                candS = wrapPeriodic(e.lastValidTrackS - 4.0f + bOff * 0.6f, trackLen);
                // Ensure candS stays strictly past gates[safeIdx].trackS + 1.6f
                float sinceGate = wrapPeriodic(candS - gates[safeIdx].trackS, trackLen);
                if (sinceGate > 200.0f || sinceGate < 1.6f) {
                    candS = wrapPeriodic(gates[safeIdx].trackS + 2.0f, trackLen);
                }
            } else {
                candS = wrapPeriodic(gates[safeIdx].trackS + 2.0f, trackLen);
            }

            TrackSample gs = track_->sampleAtS(candS);
            for (float latOff : latCandidates) {
                Vec3 candPos = gs.center + gs.right * latOff + gs.up * 0.54f;
                Quat candRot = Quat::fromBasis(gs.right, gs.up, -gs.forward);

                float minDist = 1e9f;
                for (int other = 0; other < activeCarCount_; ++other) {
                    if (other == carIndex) continue;
                    const VehicleState& os = cars_[other].physics.state();
                    // Account for approaching rival's 0.6s predicted position
                    Vec3 predOther = os.position + os.linearVel * 0.55f;
                    float d0 = (os.position - candPos).length();
                    float d1 = (predOther   - candPos).length();
                    minDist = std::min(minDist, std::min(d0, d1));
                }

                if (minDist > bestMinClearance) {
                    bestMinClearance = minDist;
                    bestPos = candPos;
                    bestRot = candRot;
                }
                if (minDist >= 8.5f) {
                    foundClear = true;
                    break;
                }
            }
            if (foundClear) break;
        }

        spawnPos = bestPos;
        spawnRot = bestRot;
    }

    e.physics.reset(spawnPos, spawnRot);
    if (track_) {
        e.physics.settleOnTrack(track_, 24);
        e.trackS = track_->findNearestTrackS(e.physics.state().position, &e.lateralOffsetM, nullptr);
        e.lastValidTrackS = e.trackS;
    }
    e.teleportedFlag = true;
    ++e.resetsUsed;

    if (phase_ == RacePhase::Racing || phase_ == RacePhase::Finished) {
        e.currentLapPenaltyS += 3.0f;
        e.totalPenaltyS      += 3.0f;
    }
    e.missedGateViolation = false;
    e.wrongWayActive      = false;
    e.wrongWayAccumS      = 0.0f;

    CarArchetypeSpec spec = getCarArchetypeSpec(e.archetype);
    char logBuf[192];
    std::snprintf(logBuf, sizeof(logBuf), "%s (%s) reset to safe track (%s): +3.0s penalty",
                  spec.driverLabel, spec.carModelName, reasonLabel ? reasonLabel : "recovery");
    logEvent(logBuf);

    if (carIndex == 0) {
        setWarning("TRACK RECOVERY: +3.0s penalty added to current lap", 3.0f);
    } else if (mode_ == SessionMode::Race4Car) {
        char toast[160];
        std::snprintf(toast, sizeof(toast), "%s recovered to track (+3.0s penalty)", spec.driverLabel);
        setRankExplanation(toast, 2.8f);
    }
}

void RaceSession::updateFrame(float frameDtSeconds, const VehicleControls& playerControls) {
    updateFrameWithTickSchedule(frameDtSeconds, [&](uint64_t) { return playerControls; });
}

void RaceSession::updateFrameWithTickSchedule(
    float frameDtSeconds,
    const std::function<VehicleControls(uint64_t)>& scheduleFn)
{
    if (paused_ || frameDtSeconds <= 0.0f) {
        lastSubsteps_ = 0;
        return;
    }

    constexpr float kDt = VehicleConfig::kFixedDt;
    constexpr float kMaxFrameAccum = kDt * static_cast<float>(VehicleConfig::kMaxSubstepsPerFrame);

    accumulatorS_ += frameDtSeconds;
    if (accumulatorS_ > kMaxFrameAccum) {
        float excess = accumulatorS_ - kMaxFrameAccum;
        uint64_t dropped = static_cast<uint64_t>(std::ceil(excess / kDt));
        droppedStepsTotal_ += dropped;
        accumulatorS_ = kMaxFrameAccum;
    }

    int steps = 0;
    while (accumulatorS_ >= kDt) {
        VehicleControls tickControls = scheduleFn(executedTicksTotal_);
        stepFixedTick(tickControls);
        ++executedTicksTotal_;
        accumulatorS_ -= kDt;
        ++steps;
    }
    lastSubsteps_ = steps;
    interpAlpha_  = saturate(accumulatorS_ / kDt);
}

void RaceSession::stepFixedTick(const VehicleControls& playerControls) {
    if (paused_) return;
    constexpr float dt = VehicleConfig::kFixedDt;

    if (warningTimerS_ > 0.0f) {
        warningTimerS_ = std::max(0.0f, warningTimerS_ - dt);
        if (warningTimerS_ <= 0.0f && !cars_[0].missedGateViolation && !cars_[0].wrongWayActive) {
            warningText_.clear();
        }
    }
    if (rankChangeTimerS_ > 0.0f) {
        rankChangeTimerS_ = std::max(0.0f, rankChangeTimerS_ - dt);
        if (rankChangeTimerS_ <= 0.0f) rankChangeText_.clear();
    }
    if (goBannerTimerS_ > 0.0f) {
        goBannerTimerS_ = std::max(0.0f, goBannerTimerS_ - dt);
    }

    // 1. Pre-start 3 - 2 - 1 Countdown (every car strictly restrained until GO!)
    if (phase_ == RacePhase::Countdown) {
        countdownTimerS_ -= dt;
        for (int c = 0; c < activeCarCount_; ++c) {
            VehicleControls ctrl = (c == 0 && !playerAiOverride_) ? playerControls : VehicleControls{};
            if (c > 0 || playerAiOverride_) {
                ctrl.analogMode    = true;
                ctrl.throttleInput = 0.35f;
                ctrl.brakeInput    = 1.0f;
            }
            cars_[c].physics.step(dt, ctrl, track_, true);
        }
        if (countdownTimerS_ <= 0.0f) {
            countdownTimerS_ = 0.0f;
            phase_           = RacePhase::Racing;
            goBannerTimerS_  = 1.15f;
            raceClockS_      = 0.0f;
            logEvent("RACE START (GO)");
        }
        return;
    }

    // 2. Post-Player-Finish 30 s Grace Window check
    if (phase_ == RacePhase::Finished && !allCarsConcluded_) {
        postFinishGraceS_ = std::max(0.0f, postFinishGraceS_ - dt);
        bool anyStillRunning = false;
        for (int c = 0; c < activeCarCount_; ++c) {
            if (!cars_[c].finished && !cars_[c].dnf) {
                if (postFinishGraceS_ <= 0.0f) {
                    cars_[c].dnf = true;
                    CarArchetypeSpec sp = getCarArchetypeSpec(cars_[c].archetype);
                    logEvent(std::string(sp.driverLabel) + " marked DNF (30s post-finish limit)");
                } else {
                    anyStillRunning = true;
                }
            }
        }
        if (!anyStillRunning) {
            allCarsConcluded_ = true;
        }
    }

    const float clockBefore = raceClockS_;
    raceClockS_ += dt;

    // 3. Build Traffic Snapshot for AI perception
    TrafficCarObservation obs[kMaxCars]{};
    for (int c = 0; c < activeCarCount_; ++c) {
        const VehicleState& st = cars_[c].physics.state();
        if (track_) {
            cars_[c].trackS = track_->findNearestTrackS(st.position, &cars_[c].lateralOffsetM, nullptr);
        }
        obs[c].carIndex        = c;
        obs[c].position        = st.position;
        obs[c].velocity        = st.linearVel;
        obs[c].forward         = st.forwardDir();
        obs[c].trackS          = cars_[c].trackS;
        obs[c].lateralOffsetM  = cars_[c].lateralOffsetM;
        obs[c].forwardSpeedMps = st.forwardSpeedMps();
        obs[c].halfWidthM      = cars_[c].physics.config().hullHalfWidth;
        obs[c].halfLengthM     = cars_[c].physics.config().hullHalfLength;
        obs[c].finished        = cars_[c].finished;
    }

    // 4. Compute controls & step 120 Hz VehiclePhysics for every car
    Vec3 prevPositions[kMaxCars];
    bool pendingAiReset[kMaxCars] = {false, false, false, false};

    for (int c = 0; c < activeCarCount_; ++c) {
        CarRaceEntry& e = cars_[c];
        prevPositions[c] = e.physics.state().position;

        VehicleControls ctrl{};
        if (e.finished || e.dnf) {
            // Cooldown after finishing: steer safely along current lane & brake gently once well past finish line
            ctrl.analogMode = true;
            if (track_ && planner_.isBuilt()) {
                bool dummyReset = false;
                // Keep driving smoothly at reduced cooldown speed for first 35 m past finish line so rivals behind aren't blocked!
                float sinceLine = e.trackS;
                if (sinceLine < 42.0f && e.physics.state().speedMps() > 8.0f) {
                    RacingLineNode aim = planner_.sampleNodeAtS(e.trackS + 12.0f);
                    Vec3 aimPt = aim.center + aim.right * clampf(e.lateralOffsetM, -aim.safeHalfSpanM, aim.safeHalfSpanM);
                    Vec3 toAim = aimPt - e.physics.state().position;
                    float lFwd = std::max(2.0f, dot(toAim, e.physics.state().forwardDir()));
                    float lRgt = dot(toAim, e.physics.state().rightDir());
                    ctrl.steerInput    = clampf(std::atan2(2.0f * 2.65f * lRgt, lFwd * lFwd + lRgt * lRgt) * 3.0f, -1.0f, 1.0f);
                    ctrl.throttleInput = 0.0f;
                    ctrl.brakeInput    = 0.28f;
                } else {
                    ctrl.brakeInput = (e.physics.state().speedMps() > 0.4f) ? 0.65f : 1.0f;
                }
                (void)dummyReset;
            } else {
                ctrl.keyS = (e.physics.state().speedMps() > 0.4f);
            }
        } else if (c == 0 && !playerAiOverride_) {
            ctrl = playerControls;
        } else if (track_) {
            ctrl = e.aiController.computeControls(
                dt, *track_, e.physics.state(), e.trackS, e.lateralOffsetM,
                obs, activeCarCount_, true, pendingAiReset[c]);
        }

        e.physics.step(dt, ctrl, track_, false);

        if (!e.finished && !e.dnf && e.physics.state().lastCollision.occurred && !e.physics.state().lastCollision.isCarToCar) {
            if (e.physics.state().lastCollision.normalImpactMps > 1.2f) {
                ++e.wallContacts;
            }
        }
    }

    // 5. Oriented 3D Car-to-Car Rigid-Body Contact Solver across all active cars
    if (activeCarCount_ > 1) {
        // Pack contiguous pointer array or step directly — let's resolve via temporary array or pointer helper!
        // Note: VehiclePhysics is self-contained value type, so we can copy/sync or even cleaner:
        VehiclePhysics tempPhys[kMaxCars] = {
            cars_[0].physics,
            cars_[1].physics,
            cars_[2].physics,
            cars_[3].physics
        };
        int contacts = VehiclePhysics::resolveCarToCarCollisions(tempPhys, activeCarCount_, track_);
        if (contacts > 0) {
            for (int c = 0; c < activeCarCount_; ++c) {
                bool hadCarHit = (!cars_[c].physics.state().lastCollision.isCarToCar &&
                                  tempPhys[c].state().lastCollision.occurred &&
                                  tempPhys[c].state().lastCollision.isCarToCar &&
                                  tempPhys[c].state().lastCollision.normalImpactMps > 0.8f);
                cars_[c].physics = tempPhys[c];
                if (hadCarHit && !cars_[c].finished && !cars_[c].dnf) {
                    ++cars_[c].carContacts;
                }
            }
        }
    }

    // 6. Execute any AI penalized safe resets requested after bounded reverse recovery
    for (int c = 0; c < activeCarCount_; ++c) {
        if (pendingAiReset[c] && !cars_[c].finished && !cars_[c].dnf) {
            resetCarToSafeTrack(c, "AI stuck recovery");
            prevPositions[c] = cars_[c].physics.state().position;
        }
    }

    // 7. Update Lap Timers, Sub-Step Checkpoints, Off-Track Telemetry & Live Standings
    if (track_) {
        for (int c = 0; c < activeCarCount_; ++c) {
            CarRaceEntry& e = cars_[c];
            if (e.finished || e.dnf) continue;

            Vec3 currPos = e.physics.state().position;
            e.currentLapRawS = std::max(0.0f, raceClockS_ - e.lapStartClockS);

            evaluateCarCheckpoints(c, prevPositions[c], currPos, clockBefore, dt);

            float latOff = 0.0f, hDiff = 0.0f;
            float sNear = track_->findNearestTrackS(currPos, &latOff, &hDiff);
            e.trackS         = sNear;
            e.lateralOffsetM = latOff;
            TrackSample ns   = track_->sampleAtS(sNear);

            if (!e.missedGateViolation && !e.wrongWayActive && std::fabs(latOff) <= ns.halfWidthM + 1.5f) {
                e.lastValidTrackS = sNear;
            }

            // Off-track incident telemetry (debounced with 2.0 s cooldown)
            if (e.offTrackCooldownS > 0.0f) {
                e.offTrackCooldownS = std::max(0.0f, e.offTrackCooldownS - dt);
            }
            bool wheelsOffAsphalt = true;
            for (int w = 0; w < 4; ++w) {
                SurfaceType ws = e.physics.state().wheels[w].surface;
                if (ws == SurfaceType::DryAsphalt || ws == SurfaceType::WetAsphalt || ws == SurfaceType::Curb) {
                    wheelsOffAsphalt = false;
                    break;
                }
            }
            if (wheelsOffAsphalt && e.offTrackCooldownS <= 0.0f) {
                ++e.offTrackIncidents;
                e.offTrackCooldownS = 2.0f;
            }

            // Wrong-way & off-track warnings for human player
            float alongTrackVel = dot(e.physics.state().linearVel, ns.forward);
            if (alongTrackVel < -2.6f) {
                e.wrongWayAccumS += dt;
                if (e.wrongWayAccumS > 0.75f) {
                    e.wrongWayActive = true;
                    if (c == 0 && !playerAiOverride_) {
                        setWarning("WRONG WAY! Turn around along the arrows or press R (+3.0s)", 1.5f);
                    }
                }
            } else if (alongTrackVel > 1.5f) {
                e.wrongWayAccumS = 0.0f;
                e.wrongWayActive = false;
            }

            if (c == 0 && !playerAiOverride_ && (hDiff < -10.0f || std::fabs(latOff) > ns.halfWidthM + 14.0f)) {
                setWarning("OFF TRACK! Return to the road or press R (+3.0s)", 2.0f);
            }
        }

        updateContinuousProgressAndStandings(true);
    }
}

void RaceSession::evaluateCarCheckpoints(
    int carIdx, const Vec3& prevPos, const Vec3& currPos,
    float clockBefore, float dt)
{
    const auto& gates = track_->gates();
    if (gates.empty()) return;
    const uint32_t numGates = static_cast<uint32_t>(gates.size());
    CarRaceEntry& e = cars_[carIdx];

    Vec3 moveSeg = currPos - prevPos;
    if (moveSeg.lengthSq() < 1e-10f) return;

    for (uint32_t i = 0; i < numGates; ++i) {
        const CheckpointGate& g = gates[i];
        float dPrev = dot(prevPos - g.center, g.forward);
        float dCurr = dot(currPos - g.center, g.forward);

        bool crossedForward  = (dPrev < 0.0f && dCurr >= 0.0f);
        bool crossedBackward = (dPrev >= 0.0f && dCurr < 0.0f);
        if (!crossedForward && !crossedBackward) continue;

        float denom = dCurr - dPrev;
        float tSub  = (std::fabs(denom) > 1e-7f) ? saturate(-dPrev / denom) : 0.5f;
        Vec3 hitPt  = lerp(prevPos, currPos, tSub);
        Vec3 rel    = hitPt - g.center;

        if (std::fabs(dot(rel, g.right)) > g.halfWidthM ||
            std::fabs(dot(rel, g.up))    > g.halfHeightM)
        {
            continue;
        }

        // Exact sub-step interpolated crossing timestamp!
        const float exactCrossClockS = clockBefore + tSub * dt;

        if (crossedBackward) {
            e.wrongWayActive = true;
            if (i == e.lastPassedGateIdx && e.gatesPassedThisLap > 0) {
                e.nextGateIdx = i;
                --e.gatesPassedThisLap;
                e.lastPassedGateIdx = (i + numGates - 1) % numGates;
            }
            if (carIdx == 0 && !playerAiOverride_) {
                setWarning("REVERSED THROUGH GATE! Lap invalid — turn around or press R (+3.0s)", 3.5f);
            }
            continue;
        }

        if (dot(moveSeg, g.forward) <= 0.0f) continue;

        if (i == e.nextGateIdx) {
            e.lastPassedGateIdx   = i;
            e.missedGateViolation = false;
            e.wrongWayActive      = false;

            // First crossing of Gate 0 after the starting grid begins Lap 1!
            if (i == 0 && e.currentLap == 1 && e.gatesPassedThisLap == 0) {
                e.nextGateIdx        = 1 % numGates;
                e.gatesPassedThisLap = 1;
                e.startedLap1AtLine  = true;
                e.lapStartClockS     = exactCrossClockS;
                e.currentLapRawS     = std::max(0.0f, (clockBefore + dt) - exactCrossClockS);
                continue;
            }

            ++e.gatesPassedThisLap;
            e.nextGateIdx = (i + 1) % numGates;

            if (i == 0 && e.gatesPassedThisLap >= numGates) {
                float rawLapS = std::max(0.01f, exactCrossClockS - e.lapStartClockS);
                float completedLapTime = rawLapS + e.currentLapPenaltyS;
                if (e.currentLap >= 1 && e.currentLap <= kTotalLaps) {
                    e.lapTimesS[e.currentLap - 1] = completedLapTime;
                }

                if (!e.hasBestLap || completedLapTime < e.bestLapS) {
                    e.hasBestLap = true;
                    e.bestLapS   = completedLapTime;
                }

                // Player session & persistent record tracking
                if (carIdx == 0) {
                    if (!sessionHasBestLap_ || completedLapTime < sessionBestLapS_) {
                        sessionHasBestLap_ = true;
                        sessionBestLapS_   = completedLapTime;
                    }
                    if (!records_.hasBestLap || completedLapTime < records_.bestLapS) {
                        records_.hasBestLap = true;
                        records_.bestLapS   = completedLapTime;
                        newLapRecordSet_    = true;
                        saveRecords();
                    }
                }

                e.completedLaps = e.currentLap;
                CarArchetypeSpec spec = getCarArchetypeSpec(e.archetype);

                if (e.currentLap >= kTotalLaps) {
                    e.finished     = true;
                    e.finishClockS = exactCrossClockS;
                    if (mode_ == SessionMode::Race4Car) {
                        // Race classification uses total elapsed time from GO + total penalties!
                        e.classifiedTotalTimeS = e.finishClockS + e.totalPenaltyS;
                    } else {
                        e.classifiedTotalTimeS = 0.0f;
                        for (int l = 0; l < kTotalLaps; ++l) e.classifiedTotalTimeS += e.lapTimesS[l];
                    }

                    char fmsg[192];
                    std::snprintf(fmsg, sizeof(fmsg), "%s finished 2 laps: total=%.3fs (penalties=+%.1fs, bestLap=%.3fs)",
                                  spec.driverLabel, e.classifiedTotalTimeS, e.totalPenaltyS, e.bestLapS);
                    logEvent(fmsg);

                    if (carIdx == 0) {
                        if (!records_.hasBestRace || e.classifiedTotalTimeS < records_.bestRaceS) {
                            records_.hasBestRace = true;
                            records_.bestRaceS   = e.classifiedTotalTimeS;
                            newRaceRecordSet_    = true;
                            saveRecords();
                        }
                        phase_            = RacePhase::Finished;
                        postFinishGraceS_ = kPostFinishGraceWindowS;
                        warningText_.clear();
                        warningTimerS_    = 0.0f;

                        // Check if all rivals already finished too
                        bool allDone = true;
                        for (int k = 0; k < activeCarCount_; ++k) {
                            if (!cars_[k].finished && !cars_[k].dnf) allDone = false;
                        }
                        allCarsConcluded_ = allDone;
                    }
                } else {
                    ++e.currentLap;
                    e.lapStartClockS     = exactCrossClockS;
                    e.currentLapRawS     = std::max(0.0f, (clockBefore + dt) - exactCrossClockS);
                    e.currentLapPenaltyS = 0.0f;
                    e.gatesPassedThisLap = 1;
                    e.nextGateIdx        = 1 % numGates;
                }
            }
        } else {
            if (i != e.lastPassedGateIdx) {
                e.missedGateViolation = true;
                if (carIdx == 0 && !playerAiOverride_) {
                    char buf[192];
                    std::snprintf(buf, sizeof(buf),
                                  "SKIPPED GATE #%u (SHORTCUT)! Lap invalid — return or press R (+3.0s)",
                                  e.nextGateIdx + 1);
                    setWarning(buf, 4.5f);
                }
            }
        }
    }
}

void RaceSession::updateContinuousProgressAndStandings(bool emitExplanations) {
    if (!track_ || track_->gates().empty()) return;
    const auto& gates = track_->gates();
    const uint32_t numGates = static_cast<uint32_t>(gates.size());
    const float trackLen = track_->totalLength();

    // 1. Compute validated continuous race distance for every car (seam-safe & stacked-section-safe!)
    for (int c = 0; c < activeCarCount_; ++c) {
        CarRaceEntry& e = cars_[c];
        if (e.finished) {
            e.continuousProgressM = static_cast<float>(kTotalLaps) * trackLen + 1000.0f - e.classifiedTotalTimeS;
            continue;
        }

        if (e.completedLaps == 0 && e.gatesPassedThisLap == 0) {
            // Still between starting grid and start line (Gate 0): negative distance to Gate 0
            const CheckpointGate& g0 = gates[0];
            float signedToLine = dot(e.physics.state().position - g0.center, g0.forward);
            e.continuousProgressM = clampf(signedToLine, -60.0f, 0.0f);
        } else {
            // Validated laps + validated segment [lastPassedGateIdx -> nextGateIdx]
            const CheckpointGate& gPrev = gates[e.lastPassedGateIdx % numGates];
            const CheckpointGate& gNext = gates[e.nextGateIdx % numGates];
            float segStartS = gPrev.trackS;
            float segLenM   = wrapPeriodic(gNext.trackS - segStartS, trackLen);
            if (segLenM < 1.0f) segLenM = trackLen / static_cast<float>(numGates);

            // Project current trackS relative to segStartS along the active validated segment
            float alongSegM = wrapPeriodic(e.trackS - segStartS, trackLen);
            if (alongSegM > trackLen * 0.75f) {
                alongSegM = 0.0f; // Slightly behind gPrev plane
            } else {
                alongSegM = std::min(alongSegM, segLenM);
            }

            e.continuousProgressM = static_cast<float>(e.completedLaps) * trackLen + segStartS + alongSegM;
        }
    }

    // 2. Sort cars into live standings:
    //    - Finished cars first, sorted by classifiedTotalTimeS (elapsed + penalties)
    //    - Active cars next, sorted by (completedLaps, gatesPassedThisLap, continuousProgressM)
    //    - DNF cars last, sorted by continuousProgressM
    for (int i = 0; i < activeCarCount_; ++i) standingsOrder_[i] = i;

    std::sort(standingsOrder_, standingsOrder_ + activeCarCount_, [&](int a, int b) {
        const CarRaceEntry& ca = cars_[a];
        const CarRaceEntry& cb = cars_[b];
        if (ca.finished != cb.finished) return ca.finished > cb.finished;
        if (ca.finished && cb.finished) {
            return ca.classifiedTotalTimeS < cb.classifiedTotalTimeS;
        }
        if (ca.dnf != cb.dnf) return ca.dnf < cb.dnf;
        if (ca.completedLaps != cb.completedLaps) return ca.completedLaps > cb.completedLaps;
        if (ca.gatesPassedThisLap != cb.gatesPassedThisLap) return ca.gatesPassedThisLap > cb.gatesPassedThisLap;
        return ca.continuousProgressM > cb.continuousProgressM;
    });

    for (int r = 0; r < activeCarCount_; ++r) {
        int cIdx = standingsOrder_[r];
        cars_[cIdx].liveRank = r + 1;
    }

    // 3. Detect & Explain Ranking Changes + Count Overtakes
    if (emitExplanations && activeCarCount_ > 1 && raceClockS_ > 0.25f) {
        for (int c = 0; c < activeCarCount_; ++c) {
            if (cars_[c].liveRank < cars_[c].prevRank) {
                cars_[c].overtakesMade += static_cast<uint32_t>(cars_[c].prevRank - cars_[c].liveRank);
            }
        }

        CarRaceEntry& player = cars_[0];
        if (player.liveRank != player.prevRank) {
            char msg[192];
            if (player.liveRank < player.prevRank) {
                // Find the car directly behind player now (who we just moved ahead of)
                int passedIdx = standingsOrder_[player.liveRank]; // 0-based index of rank+1
                CarArchetypeSpec sp = getCarArchetypeSpec(cars_[passedIdx].archetype);
                if (player.finished && cars_[passedIdx].finished && cars_[passedIdx].totalPenaltyS > player.totalPenaltyS) {
                    std::snprintf(msg, sizeof(msg), "Promoted to P%d — ahead of %s on penalties (+%.1fs)",
                                  player.liveRank, sp.driverLabel, cars_[passedIdx].totalPenaltyS);
                } else {
                    std::snprintf(msg, sizeof(msg), "Moved up to P%d — passed %s",
                                  player.liveRank, sp.driverLabel);
                }
            } else {
                int aheadIdx = standingsOrder_[player.liveRank - 2];
                CarArchetypeSpec sp = getCarArchetypeSpec(cars_[aheadIdx].archetype);
                if (player.finished && cars_[aheadIdx].finished && player.totalPenaltyS > cars_[aheadIdx].totalPenaltyS) {
                    std::snprintf(msg, sizeof(msg), "Classified P%d — behind %s after +%.1fs penalty",
                                  player.liveRank, sp.driverLabel, player.totalPenaltyS);
                } else {
                    std::snprintf(msg, sizeof(msg), "Dropped to P%d — overtaken by %s",
                                  player.liveRank, sp.driverLabel);
                }
            }
            setRankExplanation(msg, 3.2f);
            logEvent(msg);
        }

        for (int c = 0; c < activeCarCount_; ++c) {
            cars_[c].prevRank = cars_[c].liveRank;
        }
    }
}

bool RaceSession::hasCarAheadGap(float& outGapSeconds, const char*& outDriverName) const {
    if (activeCarCount_ <= 1) return false;
    int pRank = cars_[0].liveRank; // 1..4
    if (pRank <= 1) return false;

    int aheadIdx = standingsOrder_[pRank - 2];
    const CarRaceEntry& ahead = cars_[aheadIdx];
    const CarRaceEntry& play  = cars_[0];
    outDriverName = getCarArchetypeSpec(ahead.archetype).driverLabel;

    if (play.finished && ahead.finished) {
        outGapSeconds = -(play.classifiedTotalTimeS - ahead.classifiedTotalTimeS);
    } else {
        float distM = std::max(0.0f, ahead.continuousProgressM - play.continuousProgressM);
        float refSpd = std::max(14.0f, 0.5f * (ahead.physics.state().speedMps() + play.physics.state().speedMps()));
        outGapSeconds = -(distM / refSpd);
    }
    return true;
}

bool RaceSession::hasCarBehindGap(float& outGapSeconds, const char*& outDriverName) const {
    if (activeCarCount_ <= 1) return false;
    int pRank = cars_[0].liveRank;
    if (pRank >= activeCarCount_) return false;

    int behindIdx = standingsOrder_[pRank];
    const CarRaceEntry& behind = cars_[behindIdx];
    const CarRaceEntry& play   = cars_[0];
    outDriverName = getCarArchetypeSpec(behind.archetype).driverLabel;

    if (play.finished && behind.finished) {
        outGapSeconds = (behind.classifiedTotalTimeS - play.classifiedTotalTimeS);
    } else {
        float distM = std::max(0.0f, play.continuousProgressM - behind.continuousProgressM);
        float refSpd = std::max(14.0f, 0.5f * (behind.physics.state().speedMps() + play.physics.state().speedMps()));
        outGapSeconds = (distM / refSpd);
    }
    return true;
}

void RaceSession::buildClassificationTable(std::vector<FinishTableRow>& outRows) const {
    outRows.clear();
    outRows.reserve(activeCarCount_);

    float winnerTimeS = 0.0f;
    bool  hasWinnerTime = false;

    for (int r = 0; r < activeCarCount_; ++r) {
        int cIdx = standingsOrder_[r];
        const CarRaceEntry& e = cars_[cIdx];
        CarArchetypeSpec sp = getCarArchetypeSpec(e.archetype);

        if (r == 0 && e.finished) {
            winnerTimeS   = e.classifiedTotalTimeS;
            hasWinnerTime = true;
        }

        FinishTableRow row{};
        row.place        = r + 1;
        row.carIndex     = cIdx;
        row.archetype    = e.archetype;
        row.driverName   = sp.driverLabel;
        row.carName      = sp.carModelName;
        row.isPlayer     = (cIdx == 0);
        row.finished     = e.finished;
        row.dnf          = e.dnf;
        row.hasBestLap   = e.hasBestLap;
        row.bestLapS     = e.bestLapS;
        row.totalTimeS   = e.finished ? e.classifiedTotalTimeS : (raceClockS_ + e.totalPenaltyS);
        row.penaltiesS   = e.totalPenaltyS;
        row.gapToWinnerS = (e.finished && hasWinnerTime && r > 0)
                         ? std::max(0.0f, e.classifiedTotalTimeS - winnerTimeS)
                         : 0.0f;
        outRows.push_back(row);
    }
}

void RaceSession::loadRecords() {
    records_ = PersistentRecords{};
    if (recordsPath_.empty()) return;
    std::ifstream in(recordsPath_, std::ios::binary);
    if (!in.is_open()) return;
    uint32_t magic = 0;
    in.read(reinterpret_cast<char*>(&magic), sizeof(magic));
    if (magic != 0x43565231u) return; // "CVR1" — preserves saved data compatibility!
    in.read(reinterpret_cast<char*>(&records_), sizeof(records_));
    if (!std::isfinite(records_.bestLapS) || records_.bestLapS <= 1.0f) records_.hasBestLap = false;
    if (!std::isfinite(records_.bestRaceS) || records_.bestRaceS <= 2.0f) records_.hasBestRace = false;
}

void RaceSession::saveRecords() const {
    if (recordsPath_.empty()) return;
    std::ofstream out(recordsPath_, std::ios::binary | std::ios::trunc);
    if (!out.is_open()) return;
    uint32_t magic = 0x43565231u;
    out.write(reinterpret_cast<const char*>(&magic), sizeof(magic));
    out.write(reinterpret_cast<const char*>(&records_), sizeof(records_));
}

} // namespace cv
