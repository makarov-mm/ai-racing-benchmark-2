// Race rules and the fixed-step simulation driver (shared by the game and the head-less tests).
// Two modes: the four-car, two-lap race (default in the game) and the original solo time trial.
// Every car - the player's and the three AI cars - goes through the same Vehicle::step, the same
// gate rules, the same penalties and the same contact solver.
#pragma once
#include <functional>
#include <string>
#include <vector>

#include "ai.h"
#include "contacts.h"
#include "track.h"
#include "tuning.h"
#include "vehicle.h"

namespace hr {

enum class RacePhase { Countdown, Racing, Finished };   // Finished = the player has taken the flag
enum class RaceMode { Race, TimeTrial };

struct Records {
    float bestLap = 0.0f;    // seconds, 0 = none yet
    float bestRace = 0.0f;   // total of kLapsPerRace laps, 0 = none yet
    int bestPlace = 0;       // race mode only: best finishing position, 0 = none yet
};

// State shared by all cars.
struct RaceState {
    RacePhase phase = RacePhase::Countdown;
    RaceMode mode = RaceMode::TimeTrial;
    uint32_t tick = 0;              // physics ticks since restart (pause never advances it)
    int countdownTicks = 3 * kPhysicsHz;
    double raceTime = 0.0;          // seconds since GO
    float goFlash = 0.0f;           // seconds left to show "GO"
    float graceLeft = 0.0f;         // after the player's finish: seconds until the cars still running are DNF
    bool complete = false;          // every car is classified (finished or DNF)
    int order[kMaxCars] = {0, 1, 2, 3};   // car indices sorted by live position
    bool newLapRecord = false, newRaceRecord = false;   // player only
};

// State of one driver.
struct DriverState {
    int seq = 0;                    // gates crossed in order since the start; expected gate = seq % gateCount
    int lapsDone = 0;
    int lapPenalties = 0;           // resets during the current lap
    int penaltiesTotal = 0;
    bool lapRunning = false;        // race: the first crossing of the line after the grid starts lap 1
    double lapStart = 0.0;          // race clock when the current lap started
    float lapTimes[kLapsPerRace] = {};   // each lap includes the penalties given during it
    float bestLap = 0.0f;
    bool finished = false, dnf = false;
    double finishClock = 0.0;       // race clock at the final crossing (interpolated inside the physics tick)
    float totalTime = 0.0f;         // classification time = finish clock + penalties; 0 until finished
    // violations / notices
    bool missedGate = false;
    int missedGateIndex = -1;
    bool wrongWay = false;
    float wrongWayTimer = 0.0f;
    float penaltyFlash = 0.0f;      // seconds left to show "+3.0"
    // reset to the track
    bool hasSafe = false;
    float safeS = 0.0f, safeD = 0.0f;
    uint32_t respawnCount = 0;      // increments on every teleport (reset / restart)
    bool resetPending = false;      // AI asked for a reset; done as soon as a clear spot exists
    // ranking
    float progress = 0.0f;          // metres of validated progress, continuous across the finish line
    int position = 1;               // live position, 1-based
    // statistics (reports and tests)
    uint32_t contacts = 0, offTrack = 0, resets = 0, passesMade = 0, passesLost = 0;
    bool wasOff = false, inContact = false;
    float contactCooldown = 0.0f;
};

struct RaceEvent {
    enum Type : uint8_t { Reset, Contact, Pass, LapDone, Finished, Dnf, OffTrack };
    Type type = Reset;
    int car = 0, other = -1;
    double time = 0.0;
    float value = 0.0f;
};

struct Driver {
    Vehicle car;
    DriverState st;
    VehiclePose prevPose, curPose;
    AiDriver ai;
    bool isAi = false;
    bool parked = false;            // tests: the car stands still with the brakes on (a stalled car on the road)
    int id = 0;                     // CarId: body, paint, driver profile
    int gridSlot = 0;
    DriverInput input;              // inputs used in the last tick (diagnostics)
};
const char* driverName(int id);     // "YOU", "BLUE", "GREEN", "YELLOW"

// One line of the classification.
struct ResultRow {
    int car = 0, place = 1;
    bool finished = false, dnf = false;
    float bestLap = 0.0f, total = 0.0f;
    int penalties = 0, lapsDone = 0;
    float gap = 0.0f;               // to the winner, seconds (finished cars)
    int roadOrder = 0;              // order of crossing the line (1 = first on the road), 0 = not finished
};

using InputFn = std::function<DriverInput(uint32_t tick)>;

class Game {
public:
    Game();
    Game(const Game&) = delete;
    Game& operator=(const Game&) = delete;

    Track track;
    RaceState race;
    Records records;
    Driver cars[kMaxCars];
    int carCount = 1;
    // the player's car and state (cars[0]); kept as members so that single-car code reads naturally
    Vehicle& car;
    DriverState& me;
    VehiclePose& prevPose;
    VehiclePose& curPose;
    std::vector<RaceEvent> events;              // filled by tick(); the caller may read and clear it
    bool playerAutopilot = false;               // tests / benchmark: the player's car is driven by the "Test" profile
    bool paused = false;                        // advance() does nothing: cars, clocks, AI and contacts stop together

    // Builds the track, the plans of the AI drivers, loads the records of this mode and restarts.
    void init(const std::string& recordFile, RaceMode mode = RaceMode::TimeTrial, uint64_t seed = 1);
    void setSeed(uint64_t seed) { seed_ = seed; }
    uint64_t seed() const { return seed_; }
    void restart();
    void tick(const DriverInput& in);           // exactly one physics step of kPhysicsDt for every car
    // Reset to the track (key R / automatic recovery): clear spot behind the last valid progress, +3 s.
    bool respawn(int carIndex = 0);
    // Fixed time step with accumulator. Returns the number of steps executed for this frame.
    int advance(double frameDt, const InputFn& input, uint32_t stopAtTick = 0xFFFFFFFFu);
    float alpha() const { return static_cast<float>(accumulator_ / static_cast<double>(kPhysicsDt)); }
    VehiclePose renderPose(int carIndex = 0) const { return interpolate(cars[carIndex].prevPose, cars[carIndex].curPose, alpha()); }
    void clearAccumulator() { accumulator_ = 0.0; }

    // Gate bookkeeping for one movement segment (public so the rules can be tested without physics).
    void processMovement(Vec3 p0, Vec3 p1) { processMovement(0, p0, p1); }
    void processMovement(int carIndex, Vec3 p0, Vec3 p1);

    int expectedGate(int carIndex = 0) const { return cars[carIndex].st.seq % static_cast<int>(track.gates().size()); }
    int currentLap(int carIndex = 0) const { return std::min(cars[carIndex].st.lapsDone + 1, kLapsPerRace); }
    float currentLapTime(int carIndex = 0) const;   // includes penalties of the current lap
    float totalTimeNow(int carIndex = 0) const;     // race clock + penalties so far (final total once finished)
    // Live classification: finished cars by total time, then cars still racing by progress, then DNF.
    void classification(ResultRow rows[kMaxCars]) const;
    // Time gap (seconds, > 0 = the other car is ahead) between two cars still racing, from their progress.
    float gapSeconds(int carIndex, int other) const;

    double lostTime() const { return lostTime_; }
    uint32_t lostSteps() const { return static_cast<uint32_t>(lostTime_ / static_cast<double>(kPhysicsDt)); }
    int stepsLastFrame() const { return stepsLastFrame_; }
    const RacingLine& line(int carIndex) const { return lines_[carIndex]; }
    const SpeedProfile& profile(int carIndex) const { return profiles_[carIndex]; }
    uint32_t contactEventsTotal() const { return contactEvents_; }
    // Hash of the complete simulation state (every car's pose and velocities, clocks, gate counters).
    // Two runs agree on it if and only if they are bit-identical: used to prove that frame rate,
    // graphics mode and visual effects do not influence the race.
    uint64_t stateHash() const;
    float maxPenetration() const { return maxPenetration_; }

    bool loadRecords();
    bool saveRecords() const;

private:
    void creditLap(int carIndex, double crossingTime);
    void updateSafeSpot(int carIndex);
    void updateRanking();
    void placeOnGrid();
    float progressOf(int carIndex) const;

    std::string recordFile_;
    uint64_t seed_ = 1;
    double accumulator_ = 0.0, lostTime_ = 0.0;
    int stepsLastFrame_ = 0;
    RacingLine lines_[kMaxCars];
    SpeedProfile profiles_[kMaxCars];
    bool ahead_[kMaxCars][kMaxCars] = {};
    int roadOrder_[kMaxCars] = {};
    int finishers_ = 0;
    uint32_t contactEvents_ = 0;
    float maxPenetration_ = 0.0f;
};

// Formats seconds as M:SS.mmm into buf.
void formatTime(float seconds, char* buf, size_t size);

}  // namespace hr
