// Rules of the four-car race: grid, gates per car, order, classification, pause, recovery, restart.
#include <vector>

#include "checks.hpp"
#include "sim/standings.hpp"

namespace kromka::testing {
namespace {

RaceSetup automatic(std::uint32_t seed) {
    RaceSetup setup;
    setup.mode = RaceMode::Race;
    setup.seed = seed;
    setup.playerDriver = &kTestDriver;
    return setup;
}

RaceSetup human(std::uint32_t seed) {
    RaceSetup setup = automatic(seed);
    setup.playerDriver = nullptr;
    return setup;
}

void testGrid(const Track& track, const CollisionWorld& world) {
    section("Race: grid and start");
    Simulation sim(track, world, human(3));
    constexpr std::array<std::string_view, 4> wanted{"YELLOW", "GREEN", "BLUE", "PLAYER"};
    std::string order;
    bool right = true, behind = true;
    for (std::size_t p = 0; p < 4; ++p) {
        const std::size_t driver = sim.standings().order()[p];
        order += std::format("{}P{} {}", p ? ", " : "", p + 1, kCars[driver].driver);
        right = right && kCars[driver].driver == wanted[p];
        const Racer& r = sim.racers()[driver];
        const double nose = wrapDelta(r.coord.s, 0.0, track.length()) - r.vehicle.config().hull.noseZ;
        behind = behind && nose < 0;
    }
    check(right && behind, "all cars stand behind the line: " + order);
    double tightest = 1e9, mirrors = 1e9, aligned = 1;
    for (const Racer& a : sim.racers()) {
        aligned = std::min(aligned, dot(a.vehicle.forward(), track.frame(a.coord.s).tangent));
        for (const Racer& b : sim.racers()) {
            if (&a == &b) continue;
            const double along = std::abs(wrapDelta(a.coord.s, b.coord.s, track.length()));
            const double clear = along - 0.5 * (a.vehicle.config().length + b.vehicle.config().length);
            tightest = std::min(tightest, clear);
            if (along < 10) mirrors = std::min(mirrors, std::abs(a.coord.lateral - b.coord.lateral) - a.vehicle.config().hull.halfWidth - b.vehicle.config().hull.halfWidth);
        }
    }
    check(tightest >= 2.0 && mirrors > 1.0 && aligned > 0.9999, std::format("rows are {:.1f} m apart from bumper to bumper, columns {:.1f} m from side to side, all parallel to the road", tightest, mirrors));

    std::array<DVec3, 4> start;
    for (std::size_t i = 0; i < 4; ++i) start[i] = sim.racers()[i].vehicle.state().position;
    double moved = 0, sink = 0;
    while (sim.race().holdOnGrid()) {
        sim.tick({{1, 0, 0.3, false}, false});
        if (!sim.race().holdOnGrid())  break;
        for (std::size_t i = 0; i < 4; ++i) {
            moved = std::max(moved, distance(sim.racers()[i].vehicle.state().position, start[i]));
            sink = std::max(sink, std::abs(sim.racers()[i].vehicle.state().position.y - start[i].y));
        }
    }
    check(moved < 0.01 && sink < 0.004, std::format("until GO nobody moves, not even under full throttle: {:.1f} mm, suspension settled within {:.1f} mm", moved * 1000, sink * 1000));
    for (int i = 0; i < ticks(3); ++i) sim.tick({{1, 0, 0, false}, false});
    bool rolling = true;
    for (const Racer& r : sim.racers()) rolling = rolling && r.vehicle.forwardSpeed() > 8;
    check(rolling, "three seconds after GO all four are on their way");
}

// Drives a session along the road without physics.
struct Ghost {
    const Track& track;
    RaceSession session;
    double s, lateral{};
    explicit Ghost(const Track& t, double from) : track(t), session(t, LapOrigin::Line), s(from) {
        while (session.holdOnGrid()) session.tick({}, {}, 0, kPhysicsStep);
    }
    DVec3 at(double where) const { return track.surfacePoint(where, lateral) + DVec3{0, 0.5, 0}; }
    void advance(double speed) {
        const double next = s + speed * kPhysicsStep;
        session.tick(at(s), at(next), speed, kPhysicsStep);
        s = next;
    }
    double progress() const { return session.progress(wrap(s, track.length())); }
};

void testGatesPerCar(const Track& track) {
    section("Race: gates, laps and order");
    const double length = track.length();
    Ghost a(track, -7), b(track, -14.5);
    while (a.session.lapsDone() < 1) a.advance(55), b.advance(50);
    check(a.session.gatesPassed() == Track::kGateCount + 1 && b.session.lapsDone() == 0 && b.session.gatesPassed() < a.session.gatesPassed(),
          std::format("each car has its own gates: {} against {}", a.session.gatesPassed(), b.session.gatesPassed()));
    const double first = a.session.laps()[0].time;
    check(std::abs(first - length / 55) < 1e-6, std::format("the first crossing starts lap 1: {:.4f} s for {:.0f} m at 55 m/s", first, length));

    // The seam: one car has just begun its second lap, the other is about to finish its first.
    Standings standings;
    standings.restart(track, 2);
    const auto show = [&] {
        const std::array sessions{&std::as_const(a.session), &std::as_const(b.session)};
        const std::array progress{a.progress(), b.progress()};
        standings.tick(sessions, progress);
        return standings.positionOf(0);
    };
    while (b.s < length - 3) b.advance(50);
    check(show() == 1 && a.progress() > b.progress(), std::format("order across the start line: {:.0f} m against {:.0f} m", a.progress(), b.progress()));

    // Two cars closer together than two time marks: the gap stays steady instead of jumping between zero and the mark spacing.
    Ghost e(track, -7), f(track, -11);
    Standings close;
    close.restart(track, 2);
    double narrow = 1e9, wide = 0;
    for (int i = 0; i < ticks(6); ++i) {
        e.advance(40), f.advance(40);
        close.tick(std::array{&std::as_const(e.session), &std::as_const(f.session)}, std::array{e.progress(), f.progress()});
        if (i > ticks(1)) narrow = std::min(narrow, close.gap(0, 1)), wide = std::max(wide, close.gap(0, 1));
    }
    check(narrow > 0.095 && wide < 0.105, std::format("gap of 4 m at 40 m/s: {:.4f} to {:.4f} s", narrow, wide));

    // A shortcut gives no credit until the missed gates are passed.
    Ghost c(track, -7);
    while (c.s < 1200) c.advance(40);
    const double honest = c.progress();
    c.s = 2300;
    for (int i = 0; i < ticks(2); ++i) c.advance(40);
    const double spacing = length / double(Track::kGateCount);
    check(c.session.gateMissed() && c.progress() <= honest + spacing, std::format("a shortcut of 1100 m is worth {:.0f} m, the next gate is still {}", c.progress() - honest, c.session.nextGate() + 1));

    // Backwards the progress falls, and gates do not count twice.
    Ghost d(track, -7);
    while (d.s < 500) d.advance(40);
    const std::size_t gates = d.session.gatesPassed();
    const double ahead = d.progress();
    for (int i = 0; i < ticks(4); ++i) d.advance(-40);
    const double back = d.progress();
    while (d.s < 500) d.advance(40);
    check(back < ahead && d.session.gatesPassed() == gates && std::abs(d.progress() - ahead) < 1, "driving back and forth gains nothing");
}

void testClassification(const Track& track) {
    section("Race: classification");
    // Two cars reach the line within the same tick; the interpolated crossing decides.
    Ghost a(track, -7), b(track, -7);
    const double finish = 2 * track.length();
    while (a.s < finish - 0.30) a.advance(std::min(60.0, (finish - 0.30 - a.s) / kPhysicsStep));
    while (b.s < finish - 0.31) b.advance(std::min(60.0, (finish - 0.31 - b.s) / kPhysicsStep));
    while (a.session.sinceStart() < b.session.sinceStart() - 1e-9) a.advance(0);
    while (b.session.sinceStart() < a.session.sinceStart() - 1e-9) b.advance(0);
    a.advance(60), b.advance(60);
    Standings standings;
    standings.restart(track, 2);
    const std::array sessions{&std::as_const(a.session), &std::as_const(b.session)};
    standings.tick(sessions, std::array{a.progress(), b.progress()});
    const double margin = b.session.elapsed() - a.session.elapsed();
    check(a.session.finished() && b.session.finished() && margin > 0 && margin < kPhysicsStep && standings.order()[0] == 0,
          std::format("both cross the line in the same tick, {:.3f} ms apart: the order is right", margin * 1000));

    // A penalty changes the order, and the table says why.
    Ghost c(track, -7), d(track, -7);
    while (c.s < 700) c.advance(50);
    c.session.addPenalty();
    while (!c.session.finished()) c.advance(50);
    while (!d.session.finished()) d.advance(49.5);
    standings.restart(track, 2);
    const std::array both{&std::as_const(c.session), &std::as_const(d.session)};
    standings.tick(both, std::array{c.progress(), d.progress()});
    const auto rows = standings.classify(both);
    check(standings.order()[0] == 0 && rows[0].driver == 1 && rows[1].driver == 0 && rows[1].roadPlace == 1 && rows[1].place == 2 && rows[1].penalty == RaceSession::kPenalty,
          std::format("first on the road, second in the table: {:.2f} s + {:.0f} s against {:.2f} s", rows[1].elapsed, rows[1].penalty, rows[0].total));
    check(std::abs(rows[1].gap - (rows[1].total - rows[0].total)) < 1e-9 && rows[0].bestLap && *rows[0].bestLap < rows[0].total, "gap and best lap are filled in");
    Ghost e(track, -7);
    while (e.s < 900) e.advance(50);
    e.session.retire();
    standings.restart(track, 3);
    const std::array three{&std::as_const(e.session), &std::as_const(c.session), &std::as_const(d.session)};
    standings.tick(three, std::array{e.progress(), c.progress(), d.progress()});
    check(standings.classify(three).back().driver == 0 && standings.classify(three).back().status == ClassificationRow::Status::Retired, "an unfinished car is listed last as DNF");
}

void testRaceRun(const Track& track, const CollisionWorld& world) {
    section("Race: two laps, pause, recovery, restart");
    Simulation sim(track, world, automatic(7));
    std::array<std::size_t, 4> furthest{};
    bool ordered = true;
    int overtakes = 0;
    for (int i = 0; i < ticks(320) && !sim.raceOver(); ++i) {
        sim.tick({});
        for (std::size_t d = 0; d < 4; ++d) {
            const std::size_t gates = sim.racers()[d].session.gatesPassed();
            ordered = ordered && gates <= furthest[d] + 1;
            furthest[d] = gates;
        }
    }
    for (const RaceEvent& e : sim.events()) overtakes += e.kind == RaceEvent::Kind::Pass;
    const auto rows = sim.classify();
    bool complete = true, sorted = true, explained = true;
    for (std::size_t p = 0; p < rows.size(); ++p) {
        const RaceSession& s = sim.racers()[rows[p].driver].session;
        complete = complete && s.finished() && s.lapsDone() == 2 && s.gatesPassed() == 2 * Track::kGateCount + 1;
        sorted = sorted && (p == 0 || rows[p].total >= rows[p - 1].total);
        explained = explained && std::abs(rows[p].total - rows[p].elapsed - 3.0 * std::round(rows[p].penalty / 3.0)) < 1e-9;
        print(std::format("        {} {:7} total {:.3f} s, best lap {:.3f} s, gap {:.2f} s\n", p + 1, kCars[rows[p].driver].driver, rows[p].total, rows[p].bestLap.value_or(0), rows[p].gap));
    }
    check(complete && ordered, "every car passes all 65 gates in order and completes two laps");
    check(sorted && explained, "the table is sorted by total time");
    const auto place = sim.standings().order();
    check(overtakes >= 1 && place[0] != 3, std::format("{} passes were counted, the order changed on the road", overtakes));

    // Pause: no ticks, nothing changes. The continued race equals an uninterrupted one.
    Simulation whole(track, world, human(5)), paused(track, world, human(5));
    const auto input = [](std::uint64_t t) { return TickInput{{t > 500 ? 1.0 : 0.0, 0, t % 900 > 800 ? 0.4 : 0.0, false}, t == 1700}; };
    FixedStepper clock;
    while (whole.tickCount() < 2400) whole.tick(input(whole.tickCount()));
    while (paused.tickCount() < 1300) paused.tick(input(paused.tickCount()));
    const DVec3 frozen = paused.racers()[1].vehicle.state().position;
    const double stopped = paused.race().sinceStart();
    for (int frame = 0; frame < 300; ++frame) (void)paused.pose(0.5);  // a paused game keeps drawing
    const bool still = distance(frozen, paused.racers()[1].vehicle.state().position) == 0 && paused.race().sinceStart() == stopped;
    while (paused.tickCount() < 2400) paused.tick(input(paused.tickCount()));
    double difference = 0;
    for (std::size_t d = 0; d < 4; ++d) difference = std::max(difference, distance(whole.racers()[d].vehicle.state().position, paused.racers()[d].vehicle.state().position));
    check(still && difference == 0, "a pause freezes all drivers and timers and leaves no trace in the race");

    // Recovery: never ahead of the counted progress, always with a penalty, clear of the others.
    Simulation recovery(track, world, human(9));
    while (recovery.race().sinceStart() < 14) recovery.tick({{1, 0, 0, false}, false});
    const double progress = recovery.race().progress(recovery.coord().s), penalty = recovery.race().totalPenalty();
    recovery.tick({{}, true});
    const double after = recovery.race().progress(recovery.coord().s);
    double nearest = 1e9;
    for (std::size_t d = 1; d < 4; ++d) nearest = std::min(nearest, -CarContacts::overlap(recovery.vehicle(), recovery.racers()[d].vehicle));
    check(after <= progress + 0.5 && recovery.race().totalPenalty() == penalty + RaceSession::kPenalty && nearest > 1,
          std::format("recovery puts the car {:.1f} m behind its progress, +{:.0f} s, {:.1f} m clear of the others", progress - after, RaceSession::kPenalty, nearest));
    const double before = recovery.race().progress(recovery.coord().s);
    for (int i = 0; i < 40; ++i) recovery.tick({{}, i % 4 == 0});
    check(recovery.race().progress(recovery.coord().s) <= before + 0.5, "repeated recovery does not move the car forwards");

    // Restart: the same as a new race.
    Simulation again(track, world, human(5));
    while (again.tickCount() < 3000) again.tick({{1, 0, 0.1, false}, again.tickCount() == 2000});
    again.restart();
    Simulation fresh(track, world, human(5));
    double mismatch = 0;
    for (int i = 0; i < ticks(12); ++i) {
        again.tick({{1, 0, 0, false}, false});
        fresh.tick({{1, 0, 0, false}, false});
        for (std::size_t d = 0; d < 4; ++d) mismatch = std::max(mismatch, distance(again.racers()[d].vehicle.state().position, fresh.racers()[d].vehicle.state().position));
    }
    check(mismatch == 0 && again.events().size() == fresh.events().size() && again.race().totalPenalty() == 0, "a restarted race repeats a new one exactly");
}

void testGrace(const Track& track, const CollisionWorld& world) {
    // A parked rival: the race ends 30 s after the player's finish with a DNF.
    RaceSetup setup = automatic(11);
    Simulation sim(track, world, setup);
    double finished = -1;
    for (int i = 0; i < ticks(340) && !sim.raceOver(); ++i) {
        if (!sim.race().holdOnGrid() && sim.race().phase() == RacePhase::Running) {
            // The yellow car is held back until it cannot finish in time.
            if (sim.racers()[3].coord.s > 200 && sim.racers()[3].coord.s < 400) sim.racers()[3].vehicle.mutableState().velocity *= 0.90;
        }
        sim.tick({});
        if (finished < 0 && sim.race().finished()) finished = sim.race().sinceStart();
    }
    const auto rows = sim.classify();
    const double waited = sim.race().sinceStart() - finished;
    check(sim.raceOver() && rows.back().status == ClassificationRow::Status::Retired && std::abs(waited - Standings::kGraceTime) < 0.05,
          std::format("{} is classified as DNF {:.1f} s after the player's finish", kCars[rows.back().driver].driver, waited));
}

void testRaceFrameRates(const Track& track, const CollisionWorld& world) {
    section("Race: independence from the frame rate");
    std::array<DVec3, 4> reference;
    double worst = 0;
    std::string clocks;
    for (const double fps : {30.0, 60.0, 144.0}) {
        Simulation sim(track, world, automatic(42));
        FixedStepper stepper;
        constexpr std::uint64_t total = 5400;
        while (sim.tickCount() < total) {
            for (int i = stepper.advance(1 / fps); i > 0 && sim.tickCount() < total; --i) sim.tick({});
            (void)sim.pose(stepper.alpha());
        }
        for (std::size_t d = 0; d < 4; ++d) {
            const DVec3 p = sim.racers()[d].vehicle.state().position;
            if (fps == 30.0) reference[d] = p;
            worst = std::max(worst, distance(p, reference[d]));
        }
        clocks += std::format("{}{:.0f} FPS {:.3f} s", clocks.empty() ? "" : ", ", fps, sim.race().sinceStart());
    }
    check(worst == 0, std::format("four cars after 45 s: difference {:.6f} m ({})", worst, clocks));
}

}  // namespace

void testRaceRules(const Track& track, const CollisionWorld& world) {
    testGrid(track, world);
    testGatesPerCar(track);
    testClassification(track);
    testRaceRun(track, world);
    testGrace(track, world);
    testRaceFrameRates(track, world);
}

}  // namespace kromka::testing
