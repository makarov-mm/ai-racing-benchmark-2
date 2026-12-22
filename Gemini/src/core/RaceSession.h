#pragma once
// ============================================================================
// Multi-Car Race & Solo Time-Trial Session Manager — Costa Veloce
// - Default mode: 4-Car, 2-Lap Race from staggered 2-column grid
//   (P1 Yellow, P2 Green, P3 Blue, P4 Player), pre-settled suspension,
//   all 4 cars restrained until GO, physics-driven AI & car-to-car solver
// - Optional --time-trial mode: solo 2-lap time trial with separate records
// - Ordered 3D gates per car, sub-step crossing time interpolation, live road
//   position & gaps, ranking-change explanations, 30 s post-finish window
// ============================================================================

#include "core/Track.h"
#include "core/VehiclePhysics.h"
#include "core/AiDriver.h"
#include <string>
#include <vector>
#include <functional>
#include <cstdint>

namespace cv {

enum class SessionMode : uint8_t {
    Race4Car      = 0,
    TimeTrialSolo = 1
};

enum class RacePhase : uint8_t {
    Countdown = 0, // 3 - 2 - 1 before GO
    Racing    = 1, // Active 2-lap race / time trial
    Finished  = 2  // Player finished 2 laps; live classification table (+ up to 30 s grace for AI)
};

struct PersistentRecords {
    bool  hasBestLap  = false;
    float bestLapS    = 0.0f;
    bool  hasBestRace = false;
    float bestRaceS   = 0.0f;
};

struct CarRaceEntry {
    int                carIndex             = 0;
    int                gridSlot             = 0; // 0 = P1 .. 3 = P4
    CarArchetype       archetype            = CarArchetype::PlayerRedCoupe;
    bool               isAi                 = false;
    AiSkillTier        aiTier               = AiSkillTier::ExpertBlue;
    VehiclePhysics     physics{};
    AiDriverController aiController{};

    int                currentLap           = 1; // 1..kTotalLaps
    int                completedLaps        = 0; // 0..kTotalLaps
    uint32_t           nextGateIdx          = 0;
    uint32_t           lastPassedGateIdx    = 0;
    uint32_t           gatesPassedThisLap   = 0;
    bool               startedLap1AtLine    = false;

    float              lapStartClockS       = 0.0f;
    float              currentLapRawS       = 0.0f;
    float              currentLapPenaltyS   = 0.0f;
    float              totalPenaltyS        = 0.0f;
    float              lapTimesS[2]         = {0.0f, 0.0f};
    bool               hasBestLap           = false;
    float              bestLapS             = 0.0f;

    bool               finished             = false;
    bool               dnf                  = false;
    float              finishClockS         = 0.0f;
    float              classifiedTotalTimeS = 0.0f;

    float              trackS               = 0.0f;
    float              lateralOffsetM       = 0.0f;
    float              lastValidTrackS      = 0.0f;
    float              continuousProgressM  = 0.0f;
    int                liveRank             = 1; // 1..carCount
    int                prevRank             = 1;

    bool               missedGateViolation  = false;
    bool               wrongWayActive       = false;
    float              wrongWayAccumS       = 0.0f;
    float              offTrackCooldownS    = 0.0f;
    bool               teleportedFlag       = true;

    // Telemetry counters for automated race verification
    uint32_t           overtakesMade        = 0;
    uint32_t           carContacts          = 0;
    uint32_t           wallContacts         = 0;
    uint32_t           offTrackIncidents    = 0;
    uint32_t           resetsUsed           = 0;
};

struct FinishTableRow {
    int          place       = 1;
    int          carIndex    = 0;
    CarArchetype archetype   = CarArchetype::PlayerRedCoupe;
    const char*  driverName  = "Player";
    const char*  carName     = "Aurelia V6RS";
    bool         isPlayer    = false;
    bool         finished    = false;
    bool         dnf         = false;
    bool         hasBestLap  = false;
    float        bestLapS    = 0.0f;
    float        totalTimeS  = 0.0f;
    float        penaltiesS  = 0.0f;
    float        gapToWinnerS= 0.0f;
};

class RaceSession {
public:
    static constexpr int   kTotalLaps             = 2;
    static constexpr int   kMaxCars               = 4;
    static constexpr float kPostFinishGraceWindowS= 30.0f;

    RaceSession() = default;

    // Backward-compatible solo initializer (used by existing Round 1 tests)
    void initialize(const Track* track, const std::wstring& recordsFilePath);

    // Full Round 2 initializer (Race4Car or TimeTrialSolo, separate record files, deterministic seed)
    void initializeSession(const Track* track, SessionMode mode,
                           const std::wstring& recordsFilePath, uint64_t drivingSeed = 42ULL);

    void setDrivingSeed(uint64_t seed) { drivingSeed_ = seed; }
    uint64_t drivingSeed() const { return drivingSeed_; }

    // Optional physics-driven AI driver override for car 0 (used in --benchmark --race & headless race sims)
    void setPlayerAiOverride(bool enabled, AiSkillTier tier = AiSkillTier::IntermediateGreen);
    bool playerAiOverride() const { return playerAiOverride_; }

    void restartRace();

    void updateFrame(float frameDtSeconds, const VehicleControls& playerControls);
    void updateFrameWithTickSchedule(
        float frameDtSeconds,
        const std::function<VehicleControls(uint64_t)>& scheduleFn);
    uint64_t totalExecutedTicks() const { return executedTicksTotal_; }

    void stepFixedTick(const VehicleControls& playerControls);

    // Safe recovery (+3.0 s penalty, behind last valid progress point, traffic-checked!)
    void respawnToSafeTrack();
    void resetCarToSafeTrack(int carIndex, const char* reasonLabel = "manual recovery");

    void setPaused(bool paused);
    bool isPaused() const { return paused_; }

    // Mode, Phase & Timers
    SessionMode mode() const { return mode_; }
    int   carCount() const { return activeCarCount_; }
    RacePhase phase() const { return phase_; }
    float countdownRemainingS() const { return countdownTimerS_; }
    float goBannerTimerS() const { return goBannerTimerS_; }
    float raceClockS() const { return raceClockS_; }
    float postFinishGraceRemainingS() const { return postFinishGraceS_; }
    bool  allCarsConcluded() const { return allCarsConcluded_; }

    // Player (car 0) convenience queries
    int      playerPosition() const { return cars_[0].liveRank; }
    int      currentLapNumber() const { return cars_[0].currentLap; }
    uint32_t nextGateIndex() const { return cars_[0].nextGateIdx; }
    uint32_t totalGates() const { return track_ ? static_cast<uint32_t>(track_->gates().size()) : 0u; }

    float currentLapRawTimeS() const { return cars_[0].currentLapRawS; }
    float currentLapPenaltyS() const { return cars_[0].currentLapPenaltyS; }
    float totalPlayerPenaltyS() const { return cars_[0].totalPenaltyS; }
    float currentLapEffectiveTimeS() const { return cars_[0].currentLapRawS + cars_[0].currentLapPenaltyS; }
    float completedLapTimeS(int lapZeroBased) const {
        return (lapZeroBased >= 0 && lapZeroBased < kTotalLaps) ? cars_[0].lapTimesS[lapZeroBased] : 0.0f;
    }
    float totalRaceTimeS() const { return cars_[0].classifiedTotalTimeS; }

    bool  hasSessionBestLap() const { return sessionHasBestLap_; }
    float sessionBestLapS() const { return sessionBestLapS_; }
    const PersistentRecords& records() const { return records_; }
    bool  newLapRecordSet() const { return newLapRecordSet_; }
    bool  newRaceRecordSet() const { return newRaceRecordSet_; }

    // Nearby gaps around Player (negative = ahead of player, positive = behind player)
    bool  hasCarAheadGap(float& outGapSeconds, const char*& outDriverName) const;
    bool  hasCarBehindGap(float& outGapSeconds, const char*& outDriverName) const;

    // Status, ranking explanation & English diagnostics
    bool  isCurrentLapClean() const { return !cars_[0].missedGateViolation && !cars_[0].wrongWayActive; }
    const std::string& statusBannerText() const { return warningText_; }
    float statusBannerTimerS() const { return warningTimerS_; }
    const std::string& rankingExplanationText() const { return rankChangeText_; }
    float rankingExplanationTimerS() const { return rankChangeTimerS_; }
    const char* lapStatusDiagnostic() const;
    const std::vector<std::string>& eventLog() const { return eventLog_; }

    // Multi-car accessors & live classification table
    const CarRaceEntry& carEntry(int idx) const { return cars_[idx]; }
    CarRaceEntry& mutableCarEntry(int idx) { return cars_[idx]; }
    VehicleState renderCarState(int idx) const { return cars_[idx].physics.interpolatedState(interpAlpha_); }
    void buildClassificationTable(std::vector<FinishTableRow>& outRows) const;
    const RacingLinePlanner& planner() const { return planner_; }

    // Player vehicle accessors (preserved for compatibility)
    float interpolationAlpha() const { return interpAlpha_; }
    int   lastFramePhysicsSteps() const { return lastSubsteps_; }
    uint64_t droppedPhysicsStepsTotal() const { return droppedStepsTotal_; }
    bool  consumeTeleportFlag();
    bool  consumeCarTeleportFlag(int idx);

    const VehiclePhysics& vehicle() const { return cars_[0].physics; }
    VehiclePhysics& mutableVehicle() { return cars_[0].physics; }
    VehicleState renderVehicleState() const { return cars_[0].physics.interpolatedState(interpAlpha_); }

    void loadRecords();
    void saveRecords() const;

private:
    void evaluateCarCheckpoints(int carIdx, const Vec3& prevPos, const Vec3& currPos,
                                float clockBefore, float dt);
    void updateContinuousProgressAndStandings(bool emitExplanations);
    void setWarning(const std::string& msg, float durationS = 3.5f);
    void setRankExplanation(const std::string& msg, float durationS = 3.4f);
    void logEvent(const std::string& msg);

    const Track*      track_               = nullptr;
    SessionMode       mode_                = SessionMode::TimeTrialSolo;
    int               activeCarCount_      = 1;
    uint64_t          drivingSeed_         = 42ULL;
    std::wstring      recordsPath_;
    RacingLinePlanner planner_{};

    CarRaceEntry      cars_[kMaxCars]{};
    int               standingsOrder_[kMaxCars] = {0, 1, 2, 3}; // Car indices ordered P1..P4

    bool              playerAiOverride_    = false;
    AiSkillTier       playerAiTier_        = AiSkillTier::IntermediateGreen;

    RacePhase         phase_               = RacePhase::Countdown;
    bool              paused_              = false;
    float             countdownTimerS_     = 3.0f;
    float             goBannerTimerS_      = 0.0f;
    float             raceClockS_          = 0.0f;
    float             postFinishGraceS_    = kPostFinishGraceWindowS;
    bool              allCarsConcluded_    = false;

    float             accumulatorS_        = 0.0f;
    float             interpAlpha_         = 1.0f;
    int               lastSubsteps_        = 0;
    uint64_t          droppedStepsTotal_   = 0;
    uint64_t          executedTicksTotal_  = 0;

    std::string       warningText_;
    float             warningTimerS_       = 0.0f;
    std::string       rankChangeText_;
    float             rankChangeTimerS_    = 0.0f;
    std::vector<std::string> eventLog_;

    bool              sessionHasBestLap_   = false;
    float             sessionBestLapS_     = 0.0f;
    PersistentRecords records_{};
    bool              newLapRecordSet_     = false;
    bool              newRaceRecordSet_    = false;
};

} // namespace cv
