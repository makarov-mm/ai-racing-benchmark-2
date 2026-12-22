#include "game/RaceManager.h"
#include "core/PathUtil.h"
#include <sstream>
#include <algorithm>
#include <cmath>
#include <iomanip>

namespace sc {

void RaceManager::init(const Track& track,
                       const std::string& raceRecordPath,
                       const std::string& timeTrialRecordPath)
{
    raceRecordPath_ = raceRecordPath;
    timeTrialRecordPath_ = timeTrialRecordPath.empty() ? raceRecordPath : timeTrialRecordPath;
    totalGates_ = static_cast<int>(track.checkpoints().size());
    loadRecords();
}

void RaceManager::loadSingleRecord(const std::string& path, RaceRecord& rec) {
    rec = {};
    if (path.empty()) return;
    std::string txt;
    if (!readTextFile(path, txt)) return;
    std::istringstream iss(txt);
    std::string key;
    while (iss >> key) {
        if (key == "BEST_RACE") {
            double v = 0.0;
            if (iss >> v && v > 1.0 && v < 36000.0) {
                rec.hasBestRace = true;
                rec.bestRaceTime = v;
            }
        } else if (key == "BEST_LAP") {
            double v = 0.0;
            if (iss >> v && v > 1.0 && v < 36000.0) {
                rec.hasBestLap = true;
                rec.bestLapTime = v;
            }
        }
    }
}

void RaceManager::saveSingleRecord(const std::string& path, const RaceRecord& rec) const {
    if (path.empty()) return;
    std::ostringstream oss;
    oss.precision(6);
    oss << std::fixed;
    if (rec.hasBestRace) oss << "BEST_RACE " << rec.bestRaceTime << "\n";
    if (rec.hasBestLap)  oss << "BEST_LAP "  << rec.bestLapTime  << "\n";
    writeTextFile(path, oss.str());
}

void RaceManager::loadRecords() {
    loadSingleRecord(raceRecordPath_, raceRecord_);
    if (timeTrialRecordPath_ != raceRecordPath_) {
        loadSingleRecord(timeTrialRecordPath_, timeTrialRecord_);
    } else {
        timeTrialRecord_ = raceRecord_;
    }
}

void RaceManager::saveRecords() const {
    if (mode_ == GameMode::Race) {
        saveSingleRecord(raceRecordPath_, raceRecord_);
    } else {
        saveSingleRecord(timeTrialRecordPath_, timeTrialRecord_);
    }
}

void RaceManager::setPlayerAutopilot(bool enabled, const Track* track,
                                     const AiSkillProfile* customProfile, uint64_t seed)
{
    playerAutopilot_ = enabled;
    if (enabled && track) {
        AiSkillProfile prof = customProfile ? *customProfile : aiProfileForArchetype(CarArchetype::PlayerRed);
        aiDrivers_[0].initWithProfile(*track, prof, seed ^ 0x51A7E2026ULL);
    }
}

void RaceManager::startNewRace(const Track& track, GameMode mode, uint64_t seed) {
    mode_ = mode;
    seed_ = seed;
    activeCarCount_ = (mode == GameMode::Race) ? 4 : 1;
    totalGates_ = static_cast<int>(track.checkpoints().size());

    state_ = RaceState::Countdown;
    prePauseState_ = RaceState::Countdown;

    countdownTimer_ = COUNTDOWN_DURATION;
    goBannerTimer_ = 0.0f;
    totalRaceTime_ = 0.0;
    postFinishTimer_ = 0.0;
    newRaceRecord_ = false;
    newLapRecord_ = false;

    noticeReason_ = LapInvalidReason::None;
    noticeTimer_ = 0.0f;
    wrongWayAccum_ = 0.0f;
    accumulator_ = 0.0;
    telemetry_ = {};
    eventLog_.clear();
    lastTickContacts_.clear();

    // Car index mapping (0 is always PlayerRed):
    // Race grid: P1 Yellow (idx 3), P2 Green (idx 2), P3 Blue (idx 1), P4 Player (idx 0)
    const CarArchetype archetypes[MAX_CARS] = {
        CarArchetype::PlayerRed,
        CarArchetype::BlueExpert,
        CarArchetype::GreenIntermediate,
        CarArchetype::YellowRookie
    };
    const int gridSlots[MAX_CARS] = {4, 3, 2, 1};
    // Staggered two-column grid behind start/finish line (s = 0), well inside 11.5m paved straight
    const float gridBehindStart[MAX_CARS] = {30.0f, 23.0f, 16.0f, 9.0f};
    const float gridLatOffset[MAX_CARS]   = {+2.35f, -2.35f, +2.35f, -2.35f};

    standingsOrder_.clear();
    for (int i = 0; i < activeCarCount_; ++i) {
        auto& car = cars_[static_cast<size_t>(i)];
        auto& r = racers_[static_cast<size_t>(i)];

        car.init(VehicleParams::forArchetype(archetypes[i]));

        float startS = 0.0f;
        float startLat = 0.0f;
        if (track.isFlatTestStrip()) {
            startS = (mode == GameMode::Race) ? (12.0f + static_cast<float>(4 - gridSlots[i]) * 7.0f) : 10.0f;
            startLat = (mode == GameMode::Race) ? gridLatOffset[i] : 0.0f;
        } else if (mode == GameMode::Race) {
            startS = track.wrapS(track.totalLength() - gridBehindStart[i]);
            startLat = gridLatOffset[i];
        } else {
            // Preserved Time Trial solo grid position (14 m behind start arch)
            startS = track.wrapS(track.totalLength() - 14.0f);
            startLat = 0.0f;
        }

        TrackSample ts = track.sampleAtS(startS);
        Vec3 gridPos = ts.pos + ts.right * startLat;
        // Project exact surface point vertically to match local banking/crown precisely
        RayHit groundHit = track.raycastSurface(gridPos + ts.up * 2.0f, -ts.up, 5.0f);
        if (groundHit.hit) {
            gridPos = groundHit.point;
        }
        car.reset(gridPos, ts.tangent, ts.up);

        // Initialize AI drivers deterministically (independent seed stream per car)
        uint64_t carSeed = (seed * 6364136223846793005ULL + 1442695040888963407ULL) ^ (static_cast<uint64_t>(i + 1) * 0x9E3779B97F4A7C15ULL);
        if (i > 0) {
            aiDrivers_[static_cast<size_t>(i)].init(track, archetypes[i], carSeed);
        } else if (playerAutopilot_) {
            aiDrivers_[0].reset(carSeed);
        }

        r = {};
        r.carIndex = i;
        r.archetype = archetypes[i];
        r.isPlayer = (i == 0);
        r.gridSlot = (mode == GameMode::Race) ? gridSlots[i] : 1;
        r.currentLap = 1;
        r.nextGate = (totalGates_ > 1) ? 1 : 0;
        r.gatesPassed = 0;
        r.lastSafeGate = 0;
        r.hasCrossedStartLine = track.isFlatTestStrip();
        r.currentLapValid = true;
        r.rank = r.gridSlot;
        r.prevRankForPasses = r.gridSlot;
        r.rawFinishRank = r.gridSlot;

        carTeleported_[static_cast<size_t>(i)] = true;
        standingsOrder_.push_back(i);
    }

    // Settle all suspensions cleanly before countdown frame 0
    ControlInput holdInput{};
    for (int settle = 0; settle < 4; ++settle) {
        for (int i = 0; i < activeCarCount_; ++i) {
            cars_[static_cast<size_t>(i)].step(track, holdInput, true, VehiclePhysics::FIXED_DT);
        }
    }

    updateStandings(track);
}

void RaceManager::setPaused(bool paused) {
    if (paused) {
        if (state_ != RaceState::Paused && state_ != RaceState::Finished) {
            prePauseState_ = state_;
            state_ = RaceState::Paused;
        }
    } else {
        if (state_ == RaceState::Paused) {
            state_ = prePauseState_;
            accumulator_ = 0.0;
        }
    }
}

void RaceManager::triggerResetToTrack(const Track& track) {
    if (state_ != RaceState::Racing) return;
    triggerResetForCar(track, 0, "Player manual reset (R)");
    noticeReason_ = LapInvalidReason::None;
    noticeTimer_ = 0.0f;
    wrongWayAccum_ = 0.0f;
}

void RaceManager::triggerResetForCar(const Track& track, int carIndex, const char* reason) {
    if (carIndex < 0 || carIndex >= activeCarCount_) return;
    if (state_ != RaceState::Racing && !(state_ == RaceState::Finished && carIndex > 0)) return;

    auto& car = cars_[static_cast<size_t>(carIndex)];
    auto& r = racers_[static_cast<size_t>(carIndex)];
    if (r.finished || r.dnf) return;

    const auto& gates = track.checkpoints();
    float targetS = 0.0f;
    if (!gates.empty() && r.lastSafeGate >= 0 && r.lastSafeGate < static_cast<int>(gates.size())) {
        // Place behind last valid progress (just past last safe gate, never skipping ahead)
        targetS = track.wrapS(gates[static_cast<size_t>(r.lastSafeGate)].s + 2.5f);
    }

    // Check approaching traffic and choose a clear lateral lane (or shift slightly back if blocked)
    float chosenLat = 0.0f;
    if (activeCarCount_ > 1) {
        const float L = track.totalLength();
        auto wrappedDiff = [&](float a, float b) {
            float d = b - a;
            if (d > L * 0.5f) d -= L;
            if (d < -L * 0.5f) d += L;
            return d;
        };

        auto isSlotClear = [&](float sTest, float latTest) {
            for (int j = 0; j < activeCarCount_; ++j) {
                if (j == carIndex) continue;
                float ds = wrappedDiff(sTest, racers_[static_cast<size_t>(j)].trackS);
                float dl = std::fabs(latTest - racers_[static_cast<size_t>(j)].trackLat);
                if (ds > -26.0f && ds < 14.0f && dl < 3.0f) return false;
            }
            return true;
        };

        const float latCands[5] = {0.0f, -2.5f, 2.5f, -3.2f, 3.2f};
        bool found = false;
        for (int shift = 0; shift < 4 && !found; ++shift) {
            float candS = track.wrapS(targetS - static_cast<float>(shift) * 6.5f);
            for (float lc : latCands) {
                if (isSlotClear(candS, lc)) {
                    targetS = candS;
                    chosenLat = lc;
                    found = true;
                    break;
                }
            }
        }
    }

    TrackSample ts = track.sampleAtS(targetS);
    Vec3 spawnPos = ts.pos + ts.right * chosenLat;
    RayHit hit = track.raycastSurface(spawnPos + ts.up * 2.0f, -ts.up, 5.0f);
    if (hit.hit) spawnPos = hit.point;

    car.reset(spawnPos, ts.tangent, ts.up);

    // Apply standard +3.0s reset penalty to current lap & total classification time
    r.currentLapPenalty += RESET_PENALTY_SECONDS;
    r.totalPenalty += RESET_PENALTY_SECONDS;
    r.currentLapTime += RESET_PENALTY_SECONDS;
    ++r.resetCount;
    if (!r.isPlayer) ++telemetry_.totalAiResets;

    carTeleported_[static_cast<size_t>(carIndex)] = true;

    std::ostringstream oss;
    oss << "[t=" << std::fixed << std::setprecision(2) << totalRaceTime_ << "s] "
        << driverDisplayName(r.archetype) << ": " << (reason ? reason : "Reset")
        << " (+3.0s penalty, gate " << r.lastSafeGate << ")";
    eventLog_.push_back(oss.str());
}

float RaceManager::updateFrame(const Track& track, const ControlInput& playerInput, double frameDtSeconds) {
    if (state_ == RaceState::Paused) {
        telemetry_.physicsStepsLastFrame = 0;
        return static_cast<float>(accumulator_ / VehiclePhysics::FIXED_DT);
    }

    constexpr double MAX_FRAME_DT = 0.10;
    constexpr int MAX_SUBSTEPS = 12;

    if (frameDtSeconds > MAX_FRAME_DT) {
        int lost = static_cast<int>(std::floor((frameDtSeconds - MAX_FRAME_DT) / VehiclePhysics::FIXED_DT));
        telemetry_.droppedStepsTotal += std::max(0, lost);
        frameDtSeconds = MAX_FRAME_DT;
    }
    if (frameDtSeconds < 0.0) frameDtSeconds = 0.0;

    accumulator_ += frameDtSeconds;
    int steps = 0;
    while (accumulator_ >= static_cast<double>(VehiclePhysics::FIXED_DT) && steps < MAX_SUBSTEPS) {
        stepFixed(track, playerInput, VehiclePhysics::FIXED_DT);
        accumulator_ -= static_cast<double>(VehiclePhysics::FIXED_DT);
        ++steps;
    }
    if (steps == MAX_SUBSTEPS && accumulator_ >= static_cast<double>(VehiclePhysics::FIXED_DT)) {
        int lost = static_cast<int>(std::floor(accumulator_ / VehiclePhysics::FIXED_DT));
        telemetry_.droppedStepsTotal += std::max(0, lost);
        accumulator_ = std::fmod(accumulator_, static_cast<double>(VehiclePhysics::FIXED_DT));
    }

    telemetry_.physicsStepsLastFrame = steps;
    return static_cast<float>(accumulator_ / VehiclePhysics::FIXED_DT);
}

bool RaceManager::allCarsSettled() const {
    for (int i = 0; i < activeCarCount_; ++i) {
        if (!racers_[static_cast<size_t>(i)].finished && !racers_[static_cast<size_t>(i)].dnf) {
            return false;
        }
    }
    return true;
}

void RaceManager::stepFixed(const Track& track, const ControlInput& playerInput, float dt) {
    if (state_ == RaceState::Paused) return;
    lastTickContacts_.clear();

    if (noticeTimer_ > 0.0f) {
        noticeTimer_ = std::max(0.0f, noticeTimer_ - dt);
        if (noticeTimer_ <= 0.0f) {
            noticeReason_ = LapInvalidReason::None;
        }
    }
    if (goBannerTimer_ > 0.0f) {
        goBannerTimer_ = std::max(0.0f, goBannerTimer_ - dt);
    }

    // ------------------------------------------------------------------------
    // Countdown: restrain ALL cars firmly on grid until GO!
    // ------------------------------------------------------------------------
    if (state_ == RaceState::Countdown) {
        for (int i = 0; i < activeCarCount_; ++i) {
            ControlInput in{};
            if (i == 0) in = playerInput;
            else { in.useAnalog = true; in.throttleAxis = 0.25f; }
            cars_[static_cast<size_t>(i)].step(track, in, true /* holdAtStart */, dt);
        }
        countdownTimer_ -= dt;
        if (countdownTimer_ <= 0.0f) {
            countdownTimer_ = 0.0f;
            state_ = RaceState::Racing;
            goBannerTimer_ = 1.25f;
        }
        return;
    }

    // ------------------------------------------------------------------------
    // Racing or Post-Player-Finish Window (remaining AI finish within 30s)
    // ------------------------------------------------------------------------
    double prevRaceTime = totalRaceTime_;
    totalRaceTime_ += static_cast<double>(dt);

    if (state_ == RaceState::Finished) {
        postFinishTimer_ += static_cast<double>(dt);
        if (postFinishTimer_ >= FINISH_WAIT_WINDOW) {
            for (int i = 0; i < activeCarCount_; ++i) {
                auto& r = racers_[static_cast<size_t>(i)];
                if (!r.finished && !r.dnf) {
                    r.dnf = true;
                }
            }
        }
    }

    // Build shared traffic snapshot for AI perception
    trafficScratch_.clear();
    trafficScratch_.reserve(static_cast<size_t>(activeCarCount_));
    for (int i = 0; i < activeCarCount_; ++i) {
        const auto& c = cars_[static_cast<size_t>(i)];
        TrackProjection pr = track.projectPoint(c.position());
        racers_[static_cast<size_t>(i)].trackS = pr.s;
        racers_[static_cast<size_t>(i)].trackLat = pr.lateral;

        AiTrafficCar tc;
        tc.carIndex = i;
        tc.position = c.position();
        tc.velocity = c.linearVelocity();
        tc.forward = c.orientation().forward();
        tc.s = pr.s;
        tc.lateral = pr.lateral;
        tc.forwardSpeed = dot(c.linearVelocity(), pr.sample.tangent);
        tc.lateralSpeed = dot(c.linearVelocity(), pr.sample.right);
        tc.width = c.params().width;
        tc.length = c.params().length;
        trafficScratch_.push_back(tc);
    }

    // Save previous positions & compute control inputs for every car
    std::array<Vec3, MAX_CARS> prevPositions{};
    std::array<bool, MAX_CARS> pendingAiResets{false, false, false, false};

    for (int i = 0; i < activeCarCount_; ++i) {
        auto& c = cars_[static_cast<size_t>(i)];
        auto& r = racers_[static_cast<size_t>(i)];
        prevPositions[static_cast<size_t>(i)] = c.position();

        ControlInput input{};
        if (r.finished || r.dnf) {
            // Finished / DNF car coasts gently to a controlled halt
            input.useAnalog = true;
            input.brakeAxis = (c.forwardSpeedMps() > 1.2f) ? 0.55f : 0.0f;
        } else if (i == 0 && !playerAutopilot_) {
            input = playerInput;
        } else {
            AiStepDiagnostics diag{};
            input = aiDrivers_[static_cast<size_t>(i)].computeInput(
                track, c, i, trafficScratch_, true, dt, &diag);
            if (diag.requestLegalReset) {
                pendingAiResets[static_cast<size_t>(i)] = true;
            }
        }

        c.step(track, input, false, dt);

        if (!r.finished && !r.dnf) {
            r.currentLapTime = (totalRaceTime_ - r.lapStartRawTime) + r.currentLapPenalty;
            if (!track.isFlatTestStrip()) {
                TrackProjection prNow = track.projectPoint(c.position());
                if (std::fabs(prNow.lateral) > prNow.sample.halfWidth + 0.6f) {
                    ++r.offTrackTicks;
                }
            }
        }
    }

    // Solve oriented car-to-car rigid-body contacts across all active cars
    if (activeCarCount_ > 1) {
        std::vector<VehiclePhysics*> ptrs;
        ptrs.reserve(static_cast<size_t>(activeCarCount_));
        for (int i = 0; i < activeCarCount_; ++i) {
            ptrs.push_back(&cars_[static_cast<size_t>(i)]);
        }
        VehiclePhysics::solveVehicleCollisions(ptrs, track, dt, &lastTickContacts_);
        for (const auto& rec : lastTickContacts_) {
            if (rec.impactSpeed > 1.0f) {
                ++telemetry_.totalCarContacts;
                if (rec.carA >= 0 && rec.carA < activeCarCount_) ++racers_[static_cast<size_t>(rec.carA)].contactCount;
                if (rec.carB >= 0 && rec.carB < activeCarCount_) ++racers_[static_cast<size_t>(rec.carB)].contactCount;
            }
        }
    }

    // Apply any bounded AI stuck resets after physics & contacts
    for (int i = 0; i < activeCarCount_; ++i) {
        if (pendingAiResets[static_cast<size_t>(i)]) {
            triggerResetForCar(track, i, "AI stuck recovery reset");
            prevPositions[static_cast<size_t>(i)] = cars_[static_cast<size_t>(i)].position();
        }
    }

    // Per-car ordered gate validation (with sub-tick crossing interpolation)
    for (int i = 0; i < activeCarCount_; ++i) {
        if (!racers_[static_cast<size_t>(i)].finished && !racers_[static_cast<size_t>(i)].dnf) {
            checkCheckpointsForCar(track, i, prevPositions[static_cast<size_t>(i)],
                                   cars_[static_cast<size_t>(i)].position(), prevRaceTime, dt);
        }
    }

    if (state_ == RaceState::Racing) {
        checkWrongWayPlayer(track, dt);
    }

    updateStandings(track);
}

void RaceManager::checkCheckpointsForCar(const Track& track, int carIdx,
                                         const Vec3& prevPos, const Vec3& currPos,
                                         double prevRaceTime, float dt)
{
    const auto& gates = track.checkpoints();
    if (gates.empty()) return;
    const int n = static_cast<int>(gates.size());
    auto& r = racers_[static_cast<size_t>(carIdx)];

    for (int i = 0; i < n; ++i) {
        const CheckpointGate& g = gates[static_cast<size_t>(i)];
        float tCross = 0.0f;
        int dir = intersectSegmentGate(prevPos, currPos, g.center, g.right, g.up, g.forward,
                                       g.halfWidth, g.minUp, g.maxUp, &tCross);
        if (dir == 0) continue;

        if (dir < 0) {
            if (r.isPlayer) {
                if (i == 0) {
                    noticeReason_ = LapInvalidReason::ReverseStartFinish;
                    noticeTimer_ = 4.5f;
                } else {
                    noticeReason_ = LapInvalidReason::WrongWay;
                    noticeTimer_ = 3.5f;
                }
            }
            continue;
        }

        // Crossed gate i in FORWARD direction
        double exactCrossTime = prevRaceTime + static_cast<double>(tCross) * static_cast<double>(dt);

        if (i == 0 && !r.hasCrossedStartLine && r.gatesPassed == 0) {
            // Normal initial crossing of start line right after launch from staggered grid
            r.hasCrossedStartLine = true;
            r.lastSafeGate = 0;
            if (r.isPlayer) telemetry_.lastSafeGate = 0;
            continue;
        }

        if (i == r.nextGate) {
            if (i == 0) {
                if (r.gatesPassed >= n - 1) {
                    completeLapForCar(carIdx, exactCrossTime);
                    r.lastSafeGate = 0;
                    if (r.isPlayer) telemetry_.lastSafeGate = 0;
                } else if (r.isPlayer) {
                    noticeReason_ = LapInvalidReason::IncompleteLapAtFinish;
                    noticeTimer_ = 5.0f;
                }
            } else {
                r.hasCrossedStartLine = true;
                ++r.gatesPassed;
                r.lastSafeGate = i;
                if (r.isPlayer) telemetry_.lastSafeGate = i;
                r.nextGate = (i + 1) % n;
                if (r.isPlayer && (noticeReason_ == LapInvalidReason::SkippedGate ||
                                   noticeReason_ == LapInvalidReason::WrongWay)) {
                    noticeReason_ = LapInvalidReason::None;
                    noticeTimer_ = 0.0f;
                }
            }
        } else if (i == 0) {
            if (r.gatesPassed == 0 && totalRaceTime_ < 8.0) {
                r.hasCrossedStartLine = true;
                r.lastSafeGate = 0;
                if (r.isPlayer) telemetry_.lastSafeGate = 0;
            } else if (r.isPlayer) {
                noticeReason_ = LapInvalidReason::IncompleteLapAtFinish;
                noticeTimer_ = 5.5f;
            }
        } else {
            int aheadDist = (i - r.nextGate + n) % n;
            if (aheadDist > 0 && aheadDist < n / 2) {
                r.currentLapValid = false;
                if (r.isPlayer) {
                    noticeReason_ = LapInvalidReason::SkippedGate;
                    noticeTimer_ = 5.5f;
                }
            }
        }
    }
}

void RaceManager::checkWrongWayPlayer(const Track& track, float dt) {
    if (track.isFlatTestStrip()) return;
    const auto& car = cars_[0];
    TrackProjection pr = track.projectPoint(car.position());
    float moveAlong = dot(car.linearVelocity(), pr.sample.tangent);
    float faceAlong = dot(car.orientation().forward(), pr.sample.tangent);

    if (moveAlong < -3.0f || (faceAlong < -0.55f && car.speedMps() > 1.5f)) {
        wrongWayAccum_ += dt;
        if (wrongWayAccum_ > 0.75f &&
            noticeReason_ != LapInvalidReason::SkippedGate &&
            noticeReason_ != LapInvalidReason::IncompleteLapAtFinish &&
            noticeReason_ != LapInvalidReason::ReverseStartFinish) {
            noticeReason_ = LapInvalidReason::WrongWay;
            noticeTimer_ = 2.0f;
        }
    } else {
        wrongWayAccum_ = std::max(0.0f, wrongWayAccum_ - dt * 2.0f);
    }
}

void RaceManager::completeLapForCar(int carIdx, double exactCrossRaceTime) {
    auto& r = racers_[static_cast<size_t>(carIdx)];
    int idx = std::clamp(r.currentLap - 1, 0, TOTAL_LAPS - 1);
    double lapDuration = (exactCrossRaceTime - r.lapStartRawTime) + r.currentLapPenalty;
    r.lapTimes[static_cast<size_t>(idx)] = lapDuration;

    bool validForRecord = r.currentLapValid && (r.currentLapPenalty <= 0.001);
    if (validForRecord) {
        if (!r.hasBestValidLap || lapDuration < r.bestValidLap) {
            r.hasBestValidLap = true;
            r.bestValidLap = lapDuration;
        }
        if (r.isPlayer) {
            RaceRecord& activeRec = (mode_ == GameMode::Race) ? raceRecord_ : timeTrialRecord_;
            if (!activeRec.hasBestLap || lapDuration < activeRec.bestLapTime) {
                activeRec.hasBestLap = true;
                activeRec.bestLapTime = lapDuration;
                newLapRecord_ = true;
                saveRecords();
            }
        }
    }

    if (r.currentLap >= TOTAL_LAPS) {
        r.finished = true;
        r.finishElapsedTime = exactCrossRaceTime;
        r.classifiedTotalTime = exactCrossRaceTime + r.totalPenalty;

        if (r.isPlayer) {
            state_ = RaceState::Finished;
            postFinishTimer_ = 0.0;
            if (r.currentLapValid && r.totalPenalty <= 0.001) {
                RaceRecord& activeRec = (mode_ == GameMode::Race) ? raceRecord_ : timeTrialRecord_;
                if (!activeRec.hasBestRace || r.classifiedTotalTime < activeRec.bestRaceTime) {
                    activeRec.hasBestRace = true;
                    activeRec.bestRaceTime = r.classifiedTotalTime;
                    newRaceRecord_ = true;
                    saveRecords();
                }
            }
        }
    } else {
        ++r.currentLap;
        r.lapStartRawTime = exactCrossRaceTime;
        r.currentLapTime = std::max(0.0, totalRaceTime_ - exactCrossRaceTime);
        r.currentLapPenalty = 0.0;
        r.currentLapValid = true;
        r.gatesPassed = 0;
        r.nextGate = (totalGates_ > 1) ? 1 : 0;
    }
}

void RaceManager::updateStandings(const Track& track) {
    const float L = std::max(track.totalLength(), 1.0f);
    for (int i = 0; i < activeCarCount_; ++i) {
        auto& r = racers_[static_cast<size_t>(i)];
        TrackProjection pr = track.projectPoint(cars_[static_cast<size_t>(i)].position());
        r.trackS = pr.s;
        r.trackLat = pr.lateral;

        if (r.finished) {
            r.continuousProgressM = static_cast<float>(TOTAL_LAPS) * L + 100.0f;
        } else if (!r.hasCrossedStartLine && pr.s > L * 0.5f && !track.isFlatTestStrip()) {
            // Still behind start line on grid launch -> negative distance in [-40..0]
            r.continuousProgressM = pr.s - L;
        } else {
            float lapS = pr.s;
            // Eliminate wraparound seam flicker using ordered gate progress
            if (r.gatesPassed == 0 && lapS > L * 0.75f && !track.isFlatTestStrip()) {
                lapS -= L;
            } else if (totalGates_ > 2 && r.gatesPassed >= totalGates_ - 2 && lapS < L * 0.25f) {
                lapS += L;
            }
            r.continuousProgressM = static_cast<float>(r.currentLap - 1) * L + lapS;
        }
    }

    standingsOrder_.resize(static_cast<size_t>(activeCarCount_));
    for (int i = 0; i < activeCarCount_; ++i) standingsOrder_[static_cast<size_t>(i)] = i;

    std::sort(standingsOrder_.begin(), standingsOrder_.end(), [&](int a, int b) {
        const auto& ra = racers_[static_cast<size_t>(a)];
        const auto& rb = racers_[static_cast<size_t>(b)];
        if (ra.finished != rb.finished) return ra.finished;
        if (ra.finished && rb.finished) {
            if (std::fabs(ra.classifiedTotalTime - rb.classifiedTotalTime) > 1e-6) {
                return ra.classifiedTotalTime < rb.classifiedTotalTime;
            }
            return ra.finishElapsedTime < rb.finishElapsedTime;
        }
        if (ra.dnf != rb.dnf) return !ra.dnf;
        return ra.continuousProgressM > rb.continuousProgressM;
    });

    // Also compute raw finish order (ignoring penalties) to flag penalty-induced rank changes!
    std::vector<int> rawOrder = standingsOrder_;
    std::sort(rawOrder.begin(), rawOrder.end(), [&](int a, int b) {
        const auto& ra = racers_[static_cast<size_t>(a)];
        const auto& rb = racers_[static_cast<size_t>(b)];
        if (ra.finished != rb.finished) return ra.finished;
        if (ra.finished && rb.finished) return ra.finishElapsedTime < rb.finishElapsedTime;
        if (ra.dnf != rb.dnf) return !ra.dnf;
        return ra.continuousProgressM > rb.continuousProgressM;
    });
    for (int pos = 0; pos < activeCarCount_; ++pos) {
        racers_[static_cast<size_t>(rawOrder[static_cast<size_t>(pos)])].rawFinishRank = pos + 1;
    }

    int leaderIdx = standingsOrder_.empty() ? 0 : standingsOrder_[0];
    const auto& leader = racers_[static_cast<size_t>(leaderIdx)];

    for (int pos = 0; pos < activeCarCount_; ++pos) {
        int idx = standingsOrder_[static_cast<size_t>(pos)];
        auto& r = racers_[static_cast<size_t>(idx)];
        int newRank = pos + 1;
        if (state_ == RaceState::Racing && totalRaceTime_ > 2.0 && newRank < r.prevRankForPasses) {
            r.passCount += (r.prevRankForPasses - newRank);
        }
        r.prevRankForPasses = newRank;
        r.rank = newRank;
        r.penaltyChangedRank = r.finished && (r.rank != r.rawFinishRank);

        if (pos == 0) {
            r.gapToLeaderSec = 0.0f;
        } else if (r.finished && leader.finished) {
            r.gapToLeaderSec = static_cast<float>(r.classifiedTotalTime - leader.classifiedTotalTime);
        } else {
            float distGap = std::max(0.0f, leader.continuousProgressM - r.continuousProgressM);
            float refSpeed = std::max(14.0f, cars_[static_cast<size_t>(idx)].speedMps());
            r.gapToLeaderSec = distGap / refSpeed;
        }
    }
}

std::string RaceManager::noticeText() const {
    switch (noticeReason_) {
        case LapInvalidReason::WrongWay:
            return "WRONG WAY";
        case LapInvalidReason::ReverseStartFinish:
            return "CROSSED FINISH IN REVERSE - LAP NOT COUNTED";
        case LapInvalidReason::SkippedGate:
            return "TRACK CUT DETECTED: CHECKPOINT SKIPPED";
        case LapInvalidReason::IncompleteLapAtFinish:
            return "LAP NOT COUNTED: MISSED TRACK SECTION";
        default:
            return "";
    }
}

std::string RaceManager::noticeHint() const {
    switch (noticeReason_) {
        case LapInvalidReason::WrongWay:
            return "TURN AROUND ALONG THE TRACK OR PRESS R (+3.0S PENALTY)";
        case LapInvalidReason::ReverseStartFinish:
            return "CONTINUE FORWARD ON TRACK OR PRESS R (+3.0S PENALTY)";
        case LapInvalidReason::SkippedGate:
        case LapInvalidReason::IncompleteLapAtFinish:
            return "RETURN TO THE MISSED CHECKPOINT OR PRESS R (+3.0S PENALTY)";
        default:
            return "";
    }
}

} // namespace sc
