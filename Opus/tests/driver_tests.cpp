// Computer drivers: pace of the skill levels, complete races, obstacles.
#include <algorithm>
#include <vector>

#include "checks.hpp"
#include "core/parallel.hpp"
#include "sim/autopilot.hpp"

namespace kromka::testing {
namespace {

struct SoloResult {
    double standing{}, flying{}, edge{1e9};
    int impacts{}, resets{};
    bool finished{};
    bool clean() const { return finished && impacts == 0 && resets == 0 && edge > -0.2; }
};

SoloResult driveAlone(const Track& track, const CollisionWorld& world, const DriverProfile& profile, std::uint32_t seed, CarId car = CarId::Merrow) {
    RaceSetup setup;
    setup.seed = seed;
    setup.playerDriver = &profile;
    setup.playerCar = car;
    Simulation sim(track, world, setup);
    SoloResult r;
    for (int i = 0; i < ticks(260) && sim.race().phase() != RacePhase::Finished; ++i) {
        sim.tick({});
        r.edge = std::min(r.edge, track.frame(sim.coord().s).halfWidth - std::abs(sim.coord().lateral));
        r.impacts += int(sim.vehicle().impacts().size());
    }
    r.finished = sim.race().finished();
    r.resets = int(sim.race().totalPenalty() / RaceSession::kPenalty);
    if (r.finished) r.standing = sim.race().laps()[0].time, r.flying = sim.race().laps()[1].time;
    return r;
}

double median(std::vector<double> v) {
    std::ranges::sort(v);
    return v.empty() ? 0 : 0.5 * (v[(v.size() - 1) / 2] + v[v.size() / 2]);
}

void testPace(const Track& track, const CollisionWorld& world) {
    section("Drivers: flying laps in clear air, the same car, five paired seeds");
    const std::array profiles{&kExpert, &kIntermediate, &kRookie};
    constexpr std::size_t seeds = 5;
    std::array<SoloResult, 3 * seeds> results;
    parallelFor(results.size(), [&](std::size_t i) { results[i] = driveAlone(track, world, *profiles[i / seeds], 100 + 17 * std::uint32_t(i % seeds)); });
    std::array<double, 3> medians{};
    int failures = 0;
    for (std::size_t p = 0; p < 3; ++p) {
        std::vector<double> laps;
        std::string all;
        for (std::size_t k = 0; k < seeds; ++k) {
            const SoloResult& r = results[p * seeds + k];
            if (r.clean()) laps.push_back(r.flying);
            else ++failures;
            all += std::format(" {:.2f}", r.flying);
        }
        medians[p] = median(laps);
        print(std::format("        {:12} median {:.3f} s ({} clean of {}):{}\n", profiles[p]->name, medians[p], laps.size(), seeds, all));
    }
    check(failures == 0, std::format("{} of 15 runs without contact, reset or leaving the road", 15 - failures));
    check(medians[0] + 1.0 < medians[1] && medians[1] + 1.0 < medians[2],
          std::format("blue is fastest, green follows {:.2f} s later, yellow another {:.2f} s", medians[1] - medians[0], medians[2] - medians[1]));

    std::array<SoloResult, kCarCount> cars;
    parallelFor(kCarCount, [&](std::size_t i) { cars[i] = driveAlone(track, world, kExpert, 5, CarId(i)); });
    const auto [quick, slow] = std::ranges::minmax(cars, {}, &SoloResult::flying);
    check(slow.flying - quick.flying < 0.5, std::format("the cars are equal: the same driver needs {:.2f} to {:.2f} s in all four", quick.flying, slow.flying));
}

struct RaceResult {
    std::array<int, 7> events{};
    bool complete{true}, valid{true};
    double hardest{}, limit{};
    std::string order;
};

RaceResult runRace(const Track& track, const CollisionWorld& world, std::uint32_t seed) {
    RaceSetup setup;
    setup.mode = RaceMode::Race;
    setup.seed = seed;
    setup.playerDriver = &kTestDriver;
    Simulation sim(track, world, setup);
    RaceResult r;
    for (int i = 0; i < ticks(360) && !sim.raceOver(); ++i) {
        sim.tick({});
        for (const CarContact& c : sim.carContacts()) r.hardest = std::max(r.hardest, c.normalSpeed);
    }
    for (const RaceEvent& e : sim.events()) ++r.events[std::size_t(e.kind)];
    for (const ClassificationRow& row : sim.classify()) {
        const RaceSession& s = sim.racers()[row.driver].session;
        r.complete = r.complete && s.finished();
        r.valid = r.valid && (!s.finished() || s.gatesPassed() == 2 * Track::kGateCount + 1);
        r.order += std::format(" {} {:.1f}", kCars[row.driver].driver, row.total);
    }
    return r;
}

void testRaces(const Track& track, const CollisionWorld& world) {
    section("Drivers: five complete races with a physics-driven test driver");
    constexpr std::size_t count = 5;
    std::array<RaceResult, count> races;
    parallelFor(count, [&](std::size_t i) { races[i] = runRace(track, world, 42 + std::uint32_t(i)); });
    using Kind = RaceEvent::Kind;
    int finishes = 0, passes = 0, contacts = 0, excursions = 0, resets = 0;
    bool complete = true, valid = true;
    double hardest = 0;
    for (std::size_t i = 0; i < count; ++i) {
        const RaceResult& r = races[i];
        const auto n = [&](Kind k) { return r.events[std::size_t(k)]; };
        print(std::format("        seed {}: finishes {}, passes {}, contacts {} (up to {:.1f} m/s), off-track {}, resets {}:{}\n", 42 + i, n(Kind::Finish), n(Kind::Pass), n(Kind::Contact), r.hardest,
                          n(Kind::OffTrack), n(Kind::Reset), r.order));
        finishes += n(Kind::Finish), passes += n(Kind::Pass), contacts += n(Kind::Contact), excursions += n(Kind::OffTrack), resets += n(Kind::Reset);
        complete = complete && r.complete;
        valid = valid && r.valid;
        hardest = std::max(hardest, r.hardest);
    }
    check(complete && valid && finishes == int(4 * count), std::format("all {} cars finish two valid laps", finishes));
    check(passes >= int(count), std::format("the cars race each other: {} passes", passes));
    check(contacts <= int(3 * count) && hardest < 9, std::format("no chronic collisions: {} touches in {} races, the hardest at {:.1f} m/s", contacts, count, hardest));
    check(excursions <= 5 && resets <= 2, std::format("{} excursions, {} resets", excursions, resets));
}

struct Obstacle {
    std::string_view name;
    double s, lateral, turned, speed;
};

struct ObstacleResult {
    double last{}, hardest{};
    int resets{}, contacts{};
    bool finished{true};
};

// The player's car stands or crawls on the road; the others have to get past it on every lap.
ObstacleResult passObstacle(const Track& track, const CollisionWorld& world, const Obstacle& o) {
    RaceSetup setup;
    setup.mode = RaceMode::Race;
    setup.seed = 77;
    Simulation sim(track, world, setup);
    const Autopilot pilot(track, 0.1);
    bool placed = false;
    ObstacleResult r;
    for (int i = 0; i < ticks(270); ++i) {
        if (!placed && !sim.race().holdOnGrid()) {
            sim.relocate(o.s, o.lateral, 0);
            const TrackFrame f = track.frame(o.s);
            const double a = radians(o.turned);
            sim.vehicle().placeAt(track.surfacePoint(o.s, o.lateral), normalize(f.tangent * std::cos(a) + f.right * std::sin(a)), f.up, 0);
            placed = true;
        }
        TickInput input;
        input.controls.handbrake = o.speed == 0;
        if (o.speed > 0) {
            input.controls.throttle = sim.vehicle().forwardSpeed() < o.speed ? 0.4 : 0.0;
            input.controls.steer = pilot.drive(sim.vehicle(), sim.coord().s).steer;
        }
        sim.tick(input);
        for (const CarContact& c : sim.carContacts()) r.hardest = std::max(r.hardest, c.normalSpeed);
        r.finished = true;
        for (std::size_t d = 1; d < 4; ++d) r.finished = r.finished && sim.racers()[d].session.finished();
        r.last = sim.race().sinceStart();
        if (r.finished) break;
    }
    for (const RaceEvent& e : sim.events()) r.resets += e.kind == RaceEvent::Kind::Reset, r.contacts += e.kind == RaceEvent::Kind::Contact;
    return r;
}

void testObstacles(const Track& track, const CollisionWorld& world) {
    section("Drivers: slower, stalled and blocking player");
    constexpr std::array cases{Obstacle{"slow car on the line, 8 m/s", 600, 3.7, 0, 8},   Obstacle{"stalled in the S-bend", 1020, 3.4, 0, 0},
                               Obstacle{"stalled at the hairpin apex", 1497, 4.4, 0, 0},  Obstacle{"stalled on the narrow climb", 1860, 2.6, 0, 0},
                               Obstacle{"across the road in the gallery", 1200, 0, 80, 0}, Obstacle{"stalled in the braking zone", 1400, -3.2, 0, 0}};
    std::array<ObstacleResult, cases.size()> results;
    parallelFor(cases.size(), [&](std::size_t i) { results[i] = passObstacle(track, world, cases[i]); });
    for (std::size_t i = 0; i < cases.size(); ++i) {
        const ObstacleResult& r = results[i];
        check(r.finished && r.hardest < 6 && r.resets <= 2, std::format("{}: all rivals finish after {:.0f} s, {} touches (up to {:.1f} m/s), {} resets", cases[i].name, r.last, r.contacts, r.hardest, r.resets));
    }
}

}  // namespace

void testDrivers(const Track& track, const CollisionWorld& world) {
    testPace(track, world);
    testRaces(track, world);
    testObstacles(track, world);
}

}  // namespace kromka::testing
