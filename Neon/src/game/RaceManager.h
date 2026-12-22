#pragma once
#include "core/Math.h"
#include "core/Types.h"
#include "track/Track.h"
#include "physics/VehiclePhysics.h"
#include "game/AiDriver.h"
#include <string>
#include <array>
#include <vector>

namespace sc {

enum class RaceState : uint8_t {
    Countdown = 0,
    Racing,
    Paused,
    Finished
};

enum class LapInvalidReason : uint8_t {
    None = 0,
    WrongWay,
    ReverseStartFinish,
    SkippedGate,
    IncompleteLapAtFinish
};

struct RaceRecord {
    bool hasBestRace = false;
    double bestRaceTime = 0.0;
    bool hasBestLap = false;
    double bestLapTime = 0.0;
};

struct RaceTelemetry {
    int physicsStepsLastFrame = 0;
    int droppedStepsTotal = 0;
    int lastSafeGate = 0;
    int totalCarContacts = 0;
    int totalAiResets = 0;
};

struct RacerState {
    int carIndex = 0;
    CarArchetype archetype = CarArchetype::PlayerRed;
    bool isPlayer = false;
    int gridSlot = 4; // 1..4 (P1 = Yellow, P2 = Green, P3 = Blue, P4 = Player)

    int currentLap = 1;
    int nextGate = 1;
    int gatesPassed = 0;
    int lastSafeGate = 0;
    bool hasCrossedStartLine = false;

    double lapStartRawTime = 0.0;
    double currentLapTime = 0.0;      // Includes currentLapPenalty
    double currentLapPenalty = 0.0;
    double totalPenalty = 0.0;
    std::array<double, 2> lapTimes{0.0, 0.0};
    bool currentLapValid = true;
    bool hasBestValidLap = false;
    double bestValidLap = 0.0;

    bool finished = false;
    bool dnf = false;
    double finishElapsedTime = 0.0;   // Raw race clock time at finish line (sub-tick interpolated)
    double classifiedTotalTime = 0.0; // finishElapsedTime + totalPenalty

    // Live ranking & race diagnostics
    int rank = 1;                     // 1..N (live or classified)
    int rawFinishRank = 1;            // Finish rank before penalties
    bool penaltyChangedRank = false;
    float continuousProgressM = 0.0f; // Monotonic race distance across 2 laps (no wrap flicker)
    float trackS = 0.0f;
    float trackLat = 0.0f;
    float gapToLeaderSec = 0.0f;

    int contactCount = 0;
    int offTrackTicks = 0;
    int resetCount = 0;
    int passCount = 0;
    int prevRankForPasses = 1;
};

class RaceManager {
public:
    static constexpr int MAX_CARS = 4;
    static constexpr int TOTAL_LAPS = 2;
    static constexpr float COUNTDOWN_DURATION = 3.2f; // 3..2..1..GO
    static constexpr float RESET_PENALTY_SECONDS = 3.0f;
    static constexpr double FINISH_WAIT_WINDOW = 30.0;

    RaceManager() = default;

    // Initialize with separate record files for Race mode and Time Trial mode
    void init(const Track& track,
              const std::string& raceRecordPath,
              const std::string& timeTrialRecordPath = "");

    // Start a fresh 4-car Race or solo Time Trial with deterministic seed
    void startNewRace(const Track& track, GameMode mode = GameMode::Race, uint64_t seed = 42ULL);

    // Pause / Resume (pause time NEVER counts toward race or lap time)
    void setPaused(bool paused);
    bool isPaused() const { return state_ == RaceState::Paused; }

    // Optional autopilot for player car (used ONLY in headless 4-car tests and --benchmark --race)
    void setPlayerAutopilot(bool enabled, const Track* track = nullptr,
                            const AiSkillProfile* customProfile = nullptr, uint64_t seed = 42ULL);
    bool isPlayerAutopilot() const { return playerAutopilot_; }

    // Fixed-step update called ONCE per physics tick (dt = 1/120 s)
    void stepFixed(const Track& track, const ControlInput& playerInput, float dt = VehiclePhysics::FIXED_DT);

    // Variable-rate frame driver using fixed-timestep accumulator (guarantees FPS independence)
    // Returns render interpolation alpha in [0, 1]
    float updateFrame(const Track& track, const ControlInput& playerInput, double frameDtSeconds);

    // Trigger R reset for player car: returns behind last safe gate, zeros velocities, +3.0s penalty
    void triggerResetToTrack(const Track& track);

    // Trigger legal track reset for any car (checks traffic clearance, applies +3.0s penalty, logs)
    void triggerResetForCar(const Track& track, int carIndex, const char* reason = "Track reset");

    // Load / save persistent local records (separate for Race vs Time Trial)
    void loadRecords();
    void saveRecords() const;

    // Accessors
    GameMode gameMode() const { return mode_; }
    uint64_t seed() const { return seed_; }
    int activeCarCount() const { return activeCarCount_; }
    VehiclePhysics& car(int i) { return cars_[static_cast<size_t>(i)]; }
    const VehiclePhysics& car(int i) const { return cars_[static_cast<size_t>(i)]; }
    VehiclePhysics& playerCar() { return cars_[0]; }
    const VehiclePhysics& playerCar() const { return cars_[0]; }

    const RacerState& racer(int i) const { return racers_[static_cast<size_t>(i)]; }
    const RacerState& playerRacer() const { return racers_[0]; }
    const std::vector<int>& standingsOrder() const { return standingsOrder_; } // car indices in rank order 1..N

    RaceState state() const { return state_; }
    RaceState prePauseState() const { return prePauseState_; }
    int currentLap() const { return racers_[0].currentLap; }
    int nextGateIndex() const { return racers_[0].nextGate; }
    int totalGates() const { return totalGates_; }
    int gatesPassedThisLap() const { return racers_[0].gatesPassed; }
    int playerRank() const { return racers_[0].rank; }

    float countdownTimer() const { return countdownTimer_; }
    float goBannerTimer() const { return goBannerTimer_; }
    double totalRaceTime() const { return totalRaceTime_; }
    double playerDisplayTotalTime() const {
        return racers_[0].finished ? racers_[0].classifiedTotalTime : (totalRaceTime_ + racers_[0].totalPenalty);
    }
    double currentLapTime() const { return racers_[0].currentLapTime; }
    double currentLapPenalty() const { return racers_[0].currentLapPenalty; }
    double totalPenalty() const { return racers_[0].totalPenalty; }
    const std::array<double, TOTAL_LAPS>& lapTimes() const { return racers_[0].lapTimes; }
    bool hasBestValidLapThisRace() const { return racers_[0].hasBestValidLap; }
    double bestValidLapThisRace() const { return racers_[0].bestValidLap; }
    bool isCurrentLapValid() const { return racers_[0].currentLapValid; }
    bool isNewRaceRecord() const { return newRaceRecord_; }
    bool isNewLapRecord() const { return newLapRecord_; }
    double postFinishTimer() const { return postFinishTimer_; }
    bool allCarsSettled() const;

    LapInvalidReason noticeReason() const { return noticeReason_; }
    float noticeTimer() const { return noticeTimer_; }
    std::string noticeText() const;
    std::string noticeHint() const;

    const RaceRecord& record() const { return (mode_ == GameMode::Race) ? raceRecord_ : timeTrialRecord_; }
    const RaceRecord& raceRecord() const { return raceRecord_; }
    const RaceRecord& timeTrialRecord() const { return timeTrialRecord_; }
    const RaceTelemetry& telemetry() const { return telemetry_; }
    const std::vector<std::string>& eventLog() const { return eventLog_; }
    const std::vector<CarContactRecord>& lastTickContacts() const { return lastTickContacts_; }
    float accumulatorAlpha() const { return static_cast<float>(accumulator_ / VehiclePhysics::FIXED_DT); }

    bool consumeTeleportFlag(int carIndex = 0) {
        if (carIndex < 0 || carIndex >= MAX_CARS) return false;
        bool v = carTeleported_[static_cast<size_t>(carIndex)];
        carTeleported_[static_cast<size_t>(carIndex)] = false;
        return v;
    }

private:
    void loadSingleRecord(const std::string& path, RaceRecord& rec);
    void saveSingleRecord(const std::string& path, const RaceRecord& rec) const;

    void checkCheckpointsForCar(const Track& track, int carIdx, const Vec3& prevPos, const Vec3& currPos,
                                double prevRaceTime, float dt);
    void checkWrongWayPlayer(const Track& track, float dt);
    void completeLapForCar(int carIdx, double exactCrossRaceTime);
    void updateStandings(const Track& track);

    GameMode mode_ = GameMode::Race;
    uint64_t seed_ = 42ULL;
    int activeCarCount_ = 4;

    RaceState state_ = RaceState::Countdown;
    RaceState prePauseState_ = RaceState::Countdown;

    int totalGates_ = 24;
    float countdownTimer_ = COUNTDOWN_DURATION;
    float goBannerTimer_ = 0.0f;
    double totalRaceTime_ = 0.0;
    double postFinishTimer_ = 0.0;

    bool newRaceRecord_ = false;
    bool newLapRecord_ = false;

    LapInvalidReason noticeReason_ = LapInvalidReason::None;
    float noticeTimer_ = 0.0f;
    float wrongWayAccum_ = 0.0f;

    std::array<VehiclePhysics, MAX_CARS> cars_{};
    std::array<AiDriver, MAX_CARS> aiDrivers_{};
    std::array<RacerState, MAX_CARS> racers_{};
    std::array<bool, MAX_CARS> carTeleported_{false, false, false, false};
    std::vector<int> standingsOrder_;
    std::vector<AiTrafficCar> trafficScratch_;
    std::vector<CarContactRecord> lastTickContacts_;
    std::vector<std::string> eventLog_;

    bool playerAutopilot_ = false;
    double accumulator_ = 0.0;
    std::string raceRecordPath_;
    std::string timeTrialRecordPath_;
    RaceRecord raceRecord_{};
    RaceRecord timeTrialRecord_{};
    RaceTelemetry telemetry_{};
};

} // namespace sc
