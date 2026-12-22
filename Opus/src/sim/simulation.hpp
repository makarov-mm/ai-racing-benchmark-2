// Fixed-step race simulation. Works the same in the game and in headless tests.
#pragma once

#include <memory>
#include <optional>
#include <string>

#include "sim/ai_driver.hpp"
#include "sim/car_contacts.hpp"
#include "sim/car_models.hpp"
#include "sim/race.hpp"
#include "sim/standings.hpp"
#include "sim/vehicle.hpp"

namespace kromka {

// Car pose for rendering: interpolation between the last two ticks.
struct VehiclePose {
    DVec3 position;
    DQuat orientation;
    struct Wheel {
        double compression{}, angle{}, steer{}, spin{};
    };
    std::array<Wheel, kWheelCount> wheels;
};

struct TickInput {
    Controls controls;
    bool resetToTrack{};
};

// Time accumulator: converts the frame duration into a whole number of physics ticks.
class FixedStepper {
public:
    static constexpr double kMaxFrame = 0.10;  // longer time is dropped, not caught up

    int advance(double frameTime);
    double alpha() const { return accumulator_ / kPhysicsStep; }
    std::uint64_t lostSteps() const { return lostSteps_; }
    void reset() { accumulator_ = 0; }

private:
    double accumulator_{};
    std::uint64_t lostSteps_{};
};

enum class RaceMode : std::uint8_t { TimeTrial, Race };

struct RaceSetup {
    RaceMode mode{RaceMode::TimeTrial};
    std::uint32_t seed{42};                    // errors and reactions of the computer drivers
    const DriverProfile* playerDriver{};       // replaces the human in tests and benchmarks
    std::array<const DriverProfile*, kCarCount> rivals{nullptr, &kExpert, &kIntermediate, &kRookie};
    CarId playerCar{CarId::Merrow};
};

struct GridSlot {
    double s, lateral;
    CarId car;
};
// Two staggered columns behind the line. Neighbouring slots are 7.5 m apart: the longest car plus more than 2 m.
inline constexpr std::array<GridSlot, kCarCount> kGrid{{
    {-7.0, -2.6, CarId::Iskra}, {-14.5, 2.6, CarId::Sosna}, {-22.0, -2.6, CarId::Volna}, {-29.5, 2.6, CarId::Merrow},
}};

struct RaceEvent {
    enum class Kind : std::uint8_t { Pass, Contact, OffTrack, Reset, Lap, Finish, Retired };
    Kind kind{};
    double time{};  // race clock, s
    std::size_t driver{}, other{};
    double s{};
    double value{};  // closing speed, lap time or total time
};
std::string describe(const RaceEvent& event);

// One car with everything that belongs to its driver.
struct Racer {
    CarId car{};
    Vehicle vehicle;
    RaceSession session;
    std::unique_ptr<AiDriver> driver;  // empty for the human in the time trial
    TrackCoord coord;
    double safeS{}, safeLateral{};     // last safe place inside the counted progress
    double offTrackTimer{}, asphaltTimer{};
    bool outside{};
    double resetDelay{};
    std::uint32_t teleportGeneration{};
    VehiclePose previous, current;

    VehiclePose pose(double alpha) const;
};

class Simulation {
public:
    static constexpr std::size_t kPlayer = 0;

    Simulation(const Track& track, const CollisionWorld& world, const RaceSetup& setup = {});

    void restart();
    void restart(std::uint32_t seed);  // the drivers make other small errors than in the last race
    void tick(const TickInput& input);
    // Return to the last safe place with a penalty.
    void resetToTrack(std::size_t racer = kPlayer);
    // Placement at an arbitrary point for captures and tests; does not count laps.
    void relocate(double s, double lateral, double speed) { relocate(kPlayer, s, lateral, speed); }
    void relocate(std::size_t racer, double s, double lateral, double speed);

    const Track& track() const { return track_; }
    const CollisionWorld& world() const { return world_; }
    const RaceSetup& setup() const { return setup_; }
    bool racing() const { return setup_.mode == RaceMode::Race; }

    std::span<const Racer> racers() const { return racers_; }
    std::span<Racer> racers() { return racers_; }
    const Standings& standings() const { return standings_; }
    std::vector<ClassificationRow> classify() const { return standings_.classify(sessionList()); }
    // Seconds left for the others after the player's finish.
    std::optional<double> graceLeft() const { return graceLeft_; }
    // Everybody has finished or retired.
    bool raceOver() const;
    std::span<const CarContact> carContacts() const { return contacts_.contacts(); }
    std::span<const RaceEvent> events() const { return events_; }

    // The player's car
    const Vehicle& vehicle() const { return racers_[kPlayer].vehicle; }
    Vehicle& vehicle() { return racers_[kPlayer].vehicle; }
    const RaceSession& race() const { return racers_[kPlayer].session; }
    RaceSession& race() { return racers_[kPlayer].session; }
    const TrackCoord& coord() const { return racers_[kPlayer].coord; }
    double safeS() const { return racers_[kPlayer].safeS; }
    // Changes with every teleport: camera, marks and reflections start from a clean slate.
    std::uint32_t teleportGeneration() const { return racers_[kPlayer].teleportGeneration; }
    VehiclePose pose(double alpha) const { return racers_[kPlayer].pose(alpha); }

    std::uint64_t tickCount() const { return tickCount_; }
    // Fingerprint of all cars, clocks and penalties: equal inputs must give equal values in every rendering mode.
    std::uint64_t stateHash() const;

private:
    static std::uint32_t driverSeed(std::uint32_t raceSeed, std::size_t racer) { return raceSeed * 31 + std::uint32_t(racer) * 7 + 1; }
    static VehiclePose capture(const Vehicle& vehicle);
    std::vector<const RaceSession*> sessionList() const;
    void look();
    CarView viewOf(const Racer& racer) const;
    Controls controlsFor(std::size_t index, const TickInput& input);
    void stepVehicles();
    void updateSafePoint(Racer& racer);
    void updateStatistics();
    // Free place at or behind the last safe point; empty when traffic leaves none.
    std::optional<TrackCoord> clearSpot(std::size_t racer, bool force) const;
    void putBack(std::size_t racer, const TrackCoord& place);
    void log(RaceEvent::Kind kind, std::size_t driver, std::size_t other = 0, double value = 0);

    const Track& track_;
    const CollisionWorld& world_;
    RaceSetup setup_;
    std::unique_ptr<RoadSurvey> survey_;
    std::vector<Racer> racers_;
    std::vector<Vehicle*> vehicles_;
    std::vector<Controls> controls_;
    std::vector<CarView> views_;
    CarContacts contacts_;
    Standings standings_;
    std::vector<RaceEvent> events_;
    std::array<std::array<double, kCarCount>, kCarCount> touchedAt_{};  // race clock of the last contact of a pair
    std::array<std::array<bool, kCarCount>, kCarCount> ahead_{};
    std::optional<double> graceLeft_;
    std::uint64_t tickCount_{};
};

}  // namespace kromka
