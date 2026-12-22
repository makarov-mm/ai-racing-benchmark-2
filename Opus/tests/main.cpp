// Automated checks without a window or a graphics card. They use the same track, physics and rules code as the game.
#include <chrono>

#ifdef _WIN32
#include <windows.h>
#endif

#include "checks.hpp"
#include "core/random.hpp"
#include "proving_ground.hpp"
#include "sim/autopilot.hpp"

namespace kromka::testing {
namespace {

// ---------------------------------------------------------------- track

void testTrack(const Track& track, const GroundMesh& mesh) {
    section("Track geometry");
    const double length = track.length();
    checkRange(length, 2000, 3000, "lap length", "m");

    double lowest = 1e9, highest = -1e9, narrow = 1e9, wide = 0, straight = 0, run = 0, bankStep = 0, minUp = 1;
    double innerScale = 1e9;
    const std::size_t n = track.sampleCount();
    for (std::size_t i = 0; i < 2 * n; ++i) {
        const TrackFrame &f = track.sample(i), &next = track.sample(i + 1);
        lowest = std::min(lowest, f.position.y);
        highest = std::max(highest, f.position.y);
        narrow = std::min(narrow, 2 * f.halfWidth);
        wide = std::max(wide, 2 * f.halfWidth);
        run = std::abs(f.curvature) < 1.0 / 4000 ? run + track.step() : 0;
        straight = std::max(straight, run);
        bankStep = std::max(bankStep, std::abs(next.bank - f.bank));
        minUp = std::min({minUp, f.up.y, dot(f.up, next.up)});
        const Side inner = f.curvature > 0 ? Side::Right : Side::Left;
        const double reach = f.halfWidth + track.sideProfile(inner, double(i % n) * track.step()).barrierOffset;
        innerScale = std::min(innerScale, 1 - std::abs(f.curvature) * reach);
    }
    checkRange(highest - lowest, 35, 60, "height difference", "m");
    checkRange(narrow, 9, 12.001, "minimum width", "m");
    checkRange(wide, 9, 12.001, "maximum width", "m");
    check(straight >= 350, std::format("longest straight: {:.0f} m (at least 350 needed)", straight));
    check(innerScale > 0.2, std::format("the inner edge does not degenerate: step compression is at least {:.2f}", innerScale));
    check(minUp > 0.95 && bankStep < radians(0.5), std::format("the road is not twisted: up.y >= {:.3f}, banking step <= {:.3f}°/m", minUp, degrees(bankStep)));

    // Seam: the gap is compared with the ordinary step between neighbouring sections.
    const TrackFrame &last = track.sample(n - 1), &first = track.sample(0), &second = track.sample(1);
    const double seamStep = distance(last.position, first.position), usualStep = distance(first.position, second.position);
    check(std::abs(seamStep - usualStep) < 1e-3, std::format("axis seam: step {:.4f} m against {:.4f} m", seamStep, usualStep));
    check(dot(last.tangent, first.tangent) > 0.99999 && std::abs(last.curvature - first.curvature) < 1e-4, "seam: tangent and curvature are continuous");
    const std::size_t lastRow = n * GroundMesh::kColumns;
    float gap = 0;
    for (std::size_t c = 0; c < GroundMesh::kColumns; ++c) gap = std::max(gap, distance(mesh.vertices[c].position, mesh.vertices[lastRow + c].position));
    check(gap == 0.0f, std::format("mesh seam: vertex mismatch {:.6f} m", gap));

    double separation = 1e9;
    for (std::size_t i = 0; i < n; i += 4)
        for (std::size_t j = i + 120; j < n; j += 4) {
            if (n - (j - i) < 120) continue;
            const DVec3 d = track.sample(i).position - track.sample(j).position;
            separation = std::min(separation, std::hypot(d.x, d.z));
        }
    check(separation > 30, std::format("no self-intersections: stretches are at least {:.1f} m apart", separation));

    // The physical surface matches the analytic profile.
    const CollisionWorld world(track);
    double worst = 0;
    int missed = 0;
    for (double s = 0.3; s < length; s += 1.7) {
        const double w = track.frame(s).halfWidth;
        for (const double lateral : {-0.93 * w, -0.4 * w, 0.0, 0.55 * w, 0.93 * w}) {
            const DVec3 p = track.surfacePoint(s, lateral);
            const auto hit = world.raycast(p + DVec3{0, 1, 0}, {0, -1, 0}, 3);
            if (!hit) ++missed;
            else worst = std::max(worst, std::abs(hit->point.y - p.y));
        }
    }
    check(missed == 0 && worst < 0.03, std::format("road contacts: {} misses, deviation up to {:.1f} mm", missed, worst * 1000));
    check(track.hairpinEntry() - 150 > Track::kGalleryTo, std::format("the 150 m board stands beyond the gallery: hairpin entry s = {:.0f} m", track.hairpinEntry()));
}

// ---------------------------------------------------------------- car

void testRest(const Track& track, const CollisionWorld& world) {
    section("Car at rest");
    Simulation sim(track, world);
    const DVec3 start = sim.vehicle().state().position;
    for (int i = 0; i < ticks(3.5); ++i) sim.tick({});
    check(distance(start, sim.vehicle().state().position) < 0.02,
          std::format("before GO on a {:.1f} % slope: moved {:.2f} mm", 100 * track.frame(sim.coord().s).grade, 1000 * distance(start, sim.vehicle().state().position)));

    for (int i = 0; i < ticks(4); ++i) sim.tick({});
    const DVec3 settled = sim.vehicle().state().position;
    double shake = 0;
    for (int i = 0; i < ticks(10); ++i) {
        sim.tick({});
        shake = std::max(shake, length(sim.vehicle().state().velocity));
    }
    check(distance(settled, sim.vehicle().state().position) < 0.02 && shake < 0.01,
          std::format("10 s without pedals: moved {:.2f} mm, speed up to {:.4f} m/s", 1000 * distance(settled, sim.vehicle().state().position), shake));
}

double brakingDistance(Surface surface, double wetness) {
    const CollisionWorld strip = makeStrip(1200, 100, surface, wetness);
    Vehicle v = makeVehicle(100 / 3.6);
    for (int i = 0; i < ticks(0.3); ++i) v.step(strip, {}, false);
    v.mutableState().velocity = v.forward() * (100 / 3.6);
    const DVec3 from = v.state().position;
    for (int i = 0; i < ticks(40) && v.forwardSpeed() > 0.05; ++i) v.step(strip, {0, 1, 0, false}, false);
    return distance(from, v.state().position);
}

void testPerformance() {
    section("Acceleration, braking, top speed (virtual flat ground)");
    const CollisionWorld strip = makeStrip(7000, 60, Surface::Asphalt);
    Vehicle v = makeVehicle();
    for (int i = 0; i < ticks(1); ++i) v.step(strip, {}, true);
    double to100 = 0, to200 = 0, top = 0;
    for (int i = 0; i < ticks(100) && -v.state().position.z < 6800; ++i) {
        v.step(strip, {1, 0, 0, false}, false);
        const double kmh = v.forwardSpeed() * 3.6, t = (i + 1) * kPhysicsStep;
        if (to100 == 0 && kmh >= 100) to100 = t;
        if (to200 == 0 && kmh >= 200) to200 = t;
        top = std::max(top, kmh);
    }
    checkRange(to100, 5, 7, "0-100 km/h", "s");
    print(std::format("        0-200 km/h: {:.2f} s\n", to200));
    checkRange(top, 220, 260, "top speed", "km/h");

    const double dry = brakingDistance(Surface::Asphalt, 0), wet = brakingDistance(Surface::Asphalt, 1);
    const double gravel = brakingDistance(Surface::Gravel, 0), grass = brakingDistance(Surface::Grass, 0);
    checkRange(dry, 35, 45, "100-0 km/h, dry asphalt", "m");
    section("Surface differences");
    check(dry * 1.3 < wet, std::format("wet asphalt takes longer than dry: {:.1f} m against {:.1f} m", wet, dry));
    check(wet < grass && dry * 1.3 < gravel, std::format("gravel {:.1f} m, grass {:.1f} m", gravel, grass));

    double lateral[2]{};
    for (int k = 0; k < 2; ++k) {
        const CollisionWorld pad = makeStrip(1500, 300, k == 0 ? Surface::Asphalt : Surface::Grass);
        Vehicle car = makeVehicle(70 / 3.6);
        for (int i = 0; i < ticks(3); ++i) {
            car.step(pad, {0.35, 0, 1, false}, false);
            if (i > ticks(1.5)) lateral[k] = std::max(lateral[k], std::abs(car.lateralAcceleration()));
        }
    }
    check(lateral[0] > 1.5 * lateral[1], std::format("lateral acceleration: asphalt {:.2f} g, grass {:.2f} g", lateral[0] / kGravity, lateral[1] / kGravity));
}

void testHandbrake() {
    section("Handbrake and recovery of grip");
    const CollisionWorld pad = makeStrip(1500, 300, Surface::Asphalt);
    double angle[2]{};
    bool locked = true;
    Vehicle slid = makeVehicle(70 / 3.6);
    for (int k = 0; k < 2; ++k) {
        Vehicle v = makeVehicle(70 / 3.6);
        for (int i = 0; i < ticks(0.65); ++i) {
            v.step(pad, {0, 0, 1, k == 1 && i > ticks(0.2)}, false);
            angle[k] = std::max(angle[k], std::abs(v.slipAngle()));
        }
        if (k == 1) {
            locked = v.state().wheels[RearLeft].spin == 0 && v.state().wheels[RearRight].spin == 0 && v.state().wheels[FrontLeft].spin > 5;
            slid = v;
        }
    }
    check(locked, "the rear wheels are locked, the front ones roll and steer");
    check(angle[1] > 2 * angle[0], std::format("slide angle with the handbrake {:.1f}°, without it {:.1f}°", degrees(angle[1]), degrees(angle[0])));
    double worst = 0;
    for (int i = 0; i < ticks(3); ++i) {
        const double beta = slid.slipAngle();
        worst = std::max(worst, std::abs(beta));
        slid.step(pad, {0.5, 0, beta < -0.3 ? -1.0 : 0.0, false}, false);  // counter-steering from the keyboard
    }
    check(worst < radians(70.0) && std::abs(slid.slipAngle()) < radians(4.0) && slid.forwardSpeed() > 3,
          std::format("counter-steering catches the car: peak {:.0f}°, after 3 s {:.1f}°, speed {:.0f} km/h", degrees(worst), degrees(slid.slipAngle()), slid.forwardSpeed() * 3.6));
}

double kineticEnergy(const Vehicle& v) {
    const DVec3 o = rotateInverse(v.state().orientation, v.state().angularVelocity), i = v.config().inertia;
    return 0.5 * v.config().mass * lengthSq(v.state().velocity) + 0.5 * dot(o * i, o);
}

void testWalls() {
    section("Impacts on a thin barrier");
    // Wall along the Z axis at x = 6 m, normal towards the car.
    std::vector<WallSegment> walls;
    for (int i = 0; i < 400; ++i) walls.push_back({{6, 50.0 - 2 * i}, {6, 48.0 - 2 * i}, {-1, 0}, -1, 4, BarrierKind::Guardrail});
    const CollisionWorld world = makeStrip(900, 100, Surface::Asphalt, 0, walls);
    for (const double angleDeg : {90.0, 45.0, 12.0}) {
        Vehicle v = makeVehicle(200 / 3.6, -radians(angleDeg));
        const double initial = kineticEnergy(v);
        double deepest = 0, energy = initial, gain = 0;
        for (int i = 0; i < ticks(2.5); ++i) {
            v.step(world, {}, false);
            for (const double x : {-0.92, 0.92})
                for (const double z : {-2.1, 2.3}) deepest = std::max(deepest, (v.state().position + rotate(v.state().orientation, DVec3{x, 0, z})).x - 6);
            const double now = kineticEnergy(v);
            gain = std::max(gain, now - energy);
            energy = now;
        }
        // A tolerance of 0.3 % covers the rebound of compressed suspension springs.
        check(deepest < 0.6 && gain < 0.003 * initial, std::format("200 km/h at {:.0f}°: penetration {:.2f} m, energy gain per tick up to {:.2f} %, speed afterwards {:.0f} km/h",
                                                                   angleDeg, deepest, 100 * gain / initial, length(v.state().velocity) * 3.6));
        if (angleDeg < 20) {
            const double kept = length(v.state().velocity) * 3.6;
            check(v.state().velocity.z < -20 && kept < 190, std::format("glancing hit: slides along the wall, {:.0f} km/h of 200 remain", kept));
        }
    }
    // Pushing into the wall under throttle: no jitter, no acceleration.
    Vehicle v = makeVehicle(5, -radians(90.0));
    for (int i = 0; i < ticks(4); ++i) v.step(world, {0.4, 0, 0, false}, false);
    double shake = 0;
    for (int i = 0; i < ticks(2); ++i) {
        v.step(world, {0.4, 0, 0, false}, false);
        shake = std::max(shake, std::abs(v.state().velocity.x));
    }
    check(shake < 0.08, std::format("pushing into the wall: residual speed {:.3f} m/s", shake));
}

void testFuzz(const Track& track, const CollisionWorld& world) {
    section("Random controls for 120 s: no NaN and no escapes");
    Simulation sim(track, world);
    Rng rng(77);
    Controls c;
    bool finite = true;
    double outside = -100, fastest = 0;
    for (int i = 0; i < ticks(124); ++i) {
        if (i % 30 == 0) c = {rng.chance(0.75f) ? 1.0 : 0.0, rng.chance(0.15f) ? 1.0 : 0.0, double(rng.index(3) - 1), rng.chance(0.12f)};
        sim.tick({c, i % 2400 == 2399});
        finite = finite && sim.vehicle().isFinite();
        outside = std::max(outside, std::abs(sim.coord().lateral) - track.frame(sim.coord().s).halfWidth);
        fastest = std::max(fastest, length(sim.vehicle().state().velocity));
    }
    check(finite, "the state is finite on every tick");
    check(outside < 9.6 && fastest < 80, std::format("the car stayed inside the barriers: up to {:.1f} m from the edge, speed up to {:.0f} km/h", outside, fastest * 3.6));
}

// ---------------------------------------------------------------- rules

// Moves a point along the track between two distances with a tick-sized step.
void travel(RaceSession& race, const Track& track, double from, double to, double speed = 40, double lateral = 0) {
    const double step = speed * kPhysicsStep * (to > from ? 1 : -1);
    const auto at = [&](double s) { return track.surfacePoint(s, lateral) + DVec3{0, 0.5, 0}; };
    DVec3 previous = at(from);
    for (double s = from; (to - s) * step > 0;) {
        s = std::abs(to - s) < std::abs(step) ? to : s + step;
        const DVec3 now = at(s);
        race.tick(previous, now, to > from ? speed : -speed, kPhysicsStep);
        previous = now;
    }
}

void startRace(RaceSession& race) {
    race.restart();
    for (int i = 0; i < ticks(RaceSession::kLeadIn + RaceSession::kCountdown) + 1; ++i) race.tick({}, {}, 0, kPhysicsStep);
}

void testGates(const Track& track) {
    section("Checkpoint gates, shortcuts, penalty");
    const double length = track.length();
    const Gate& gate = track.gates()[5];
    const DVec3 lift{0, 0.5, 0};
    const DVec3 before = track.surfacePoint(gate.s - 0.3, 1) + lift, after = track.surfacePoint(gate.s + 0.3, 1) + lift;
    using Crossing = RaceSession::Crossing;
    check(RaceSession::crossGate(gate, before, after).direction == Crossing::Forward, "a forward crossing is recognised");
    check(RaceSession::crossGate(gate, after, before).direction == Crossing::Backward, "a backward crossing is recognised separately");
    check(RaceSession::crossGate(gate, before + DVec3{0, 9, 0}, after + DVec3{0, 9, 0}).direction == Crossing::None, "passing at another height does not count");
    check(std::abs(RaceSession::crossGate(gate, before, after).fraction - 0.5) < 0.05, "the crossing moment is refined within the tick");

    RaceSession race(track);
    startRace(race);
    travel(race, track, -14, length + 2);
    check(race.lapsDone() == 1, std::format("a full lap counts: {:.3f} s", race.laps().empty() ? 0 : race.laps()[0].time));

    startRace(race);
    travel(race, track, -14, 20);
    travel(race, track, 20, -20);
    travel(race, track, -20, 20);
    check(race.lapsDone() == 0 && race.notice().kind == NoticeKind::LapRejected, "a U-turn at the finish gives no lap, the reason is shown");

    startRace(race);
    travel(race, track, -14, 30);
    travel(race, track, 30, -length + 20);
    check(race.lapsDone() == 0 && race.nextGate() == 1, "a lap driven backwards does not count");
    check(race.notice().kind == NoticeKind::WrongWay, "driving backwards is explained on the screen");

    // Shortcut: from the road by the sea straight to the climb behind the hairpin.
    startRace(race);
    const double leave = track.hairpinEntry() - 60, join = track.hairpinApex() + 130;
    travel(race, track, -14, leave);
    const DVec3 a = track.surfacePoint(leave, 0) + lift, b = track.surfacePoint(join, 0) + lift;
    for (int i = 0; i < 60; ++i) race.tick(lerp(a, b, i / 60.0), lerp(a, b, (i + 1) / 60.0), 20, kPhysicsStep);
    const std::size_t expected = race.nextGate();
    travel(race, track, join, length + 5);
    check(race.lapsDone() == 0 && race.gateMissed(), std::format("cutting the hairpin: the lap is not counted, gate {} is expected", expected + 1));
    travel(race, track, race.lastGateS(), length + 5);
    check(race.lapsDone() == 1, "after returning to the missed gates the lap counts");
}

void testPenalty(const Track& track, const CollisionWorld& world) {
    Simulation sim(track, world);
    const Autopilot pilot(track);
    for (int i = 0; i < ticks(16); ++i) sim.tick({pilot.drive(sim.vehicle(), sim.coord().s), false});
    const double safe = sim.safeS(), lap = sim.race().lapTime();
    sim.tick({{}, true});
    check(std::abs(sim.race().lapTime() - lap - RaceSession::kPenalty - kPhysicsStep) < 1e-6, std::format("R adds {:.0f} s to the lap", RaceSession::kPenalty));
    check(length(sim.vehicle().state().velocity) < 0.2 && std::abs(wrapDelta(sim.coord().s, safe, track.length())) < 1.0 && std::abs(sim.coord().lateral) < 6,
          std::format("R puts the car at s = {:.0f} m and clears its speed", sim.coord().s));
}

void testTwoLaps(const Track& track, const CollisionWorld& world) {
    section("Two autopilot laps through the pedals and the steering");
    Simulation sim(track, world);
    const Autopilot pilot(track);
    double hardest = 0, outside = -100, detached = 0;
    for (int i = 0; i < ticks(300) && sim.race().phase() != RacePhase::Finished; ++i) {
        sim.tick({pilot.drive(sim.vehicle(), sim.coord().s), false});
        for (const ImpactEvent& e : sim.vehicle().impacts()) hardest = std::max(hardest, e.normalSpeed);
        outside = std::max(outside, std::abs(sim.coord().lateral) - track.frame(sim.coord().s).halfWidth);
        for (const WheelState& w : sim.vehicle().state().wheels) detached += w.contact ? 0 : kPhysicsStep;
    }
    check(sim.race().phase() == RacePhase::Finished, "the finish is reached");
    for (const LapResult& lap : sim.race().laps()) print(std::format("        lap: {:.3f} s\n", lap.time));
    check(sim.race().lapsDone() == 2 && sim.race().totalPenalty() == 0, std::format("total {:.3f} s without penalties", sim.race().totalTime()));
    check(sim.race().records().bestLap.has_value() && *sim.race().records().bestLap == *sim.race().bestLapThisRace(), "the best lap became the record");
    check(hardest == 0 && outside < 0.3, std::format("no impacts, margin to the edge {:.2f} m", -outside));
    check(detached < 1.0, std::format("wheels without contact for {:.2f} s in total", detached));
}

void testFrameRates(const Track& track, const CollisionWorld& world) {
    section("Independence from the frame rate");
    // The scenario is indexed by physics ticks: start, acceleration, slide, braking, wall impact.
    const auto script = [](std::uint64_t tick) {
        const double t = double(tick) * kPhysicsStep - 3.8;
        TickInput in;
        in.controls = {t < 9 ? 1.0 : 0.0, t > 11 && t < 12 ? 1.0 : 0.0, t > 6 && t < 7.2 ? 1.0 : t > 7.2 && t < 7.9 ? -1.0 : t > 9.5 && t < 10.2 ? 1.0 : 0.0, t > 9.6 && t < 10.0};
        in.resetToTrack = tick == 1500;
        return in;
    };
    DVec3 reference;
    double referenceClock = 0;
    for (const double fps : {30.0, 60.0, 144.0}) {
        Simulation sim(track, world);
        FixedStepper stepper;
        const std::uint64_t total = 2400;
        while (sim.tickCount() < total)
            for (int i = stepper.advance(1 / fps); i > 0 && sim.tickCount() < total; --i) sim.tick(script(sim.tickCount()));
        const DVec3 p = sim.vehicle().state().position;
        if (fps == 30.0) {
            reference = p;
            referenceClock = sim.race().lapTime();
        }
        check(distance(p, reference) == 0 && sim.race().lapTime() == referenceClock && stepper.lostSteps() == 0,
              std::format("{:.0f} FPS: s = {:.3f} m, difference {:.6f} m, time {:.3f} s", fps, sim.coord().s, distance(p, reference), sim.race().lapTime()));
    }
    FixedStepper stalled;
    const int steps = stalled.advance(1.0);
    check(steps <= ticks(FixedStepper::kMaxFrame) && stalled.lostSteps() > 100, std::format("1 s hang: {} ticks executed, {} lost", steps, stalled.lostSteps()));
}

}  // namespace

int run(const char* logPath, std::string_view only) {
    if (logPath) openLog(logPath);
    const auto begin = std::chrono::steady_clock::now();
    print(std::format("Kromka: physics and rules checks, step {:.6f} s, {} inner steps\n", kPhysicsStep, kSubsteps));
    const Track track;
    const CollisionWorld world(track);
    // The optional second argument selects one group.
    const auto group = [&](std::string_view name, auto&& body) {
        if (only.empty() || only == name) body();
    };
    group("track", [&] { testTrack(track, world.ground()); });
    group("car", [&] {
        testRest(track, world);
        testPerformance();
        testHandbrake();
        testWalls();
        testFuzz(track, world);
    });
    group("rules", [&] {
        testGates(track);
        testPenalty(track, world);
        testTwoLaps(track, world);
        testFrameRates(track, world);
    });
    group("water", [&] { testWater(track, world); });
    group("contacts", [&] { testCarContacts(track, world); });
    group("race", [&] { testRaceRules(track, world); });
    group("drivers", [&] { testDrivers(track, world); });
    group("reflections", [&] { testReflectionChoice(); });
    const std::chrono::duration<double> spent = std::chrono::steady_clock::now() - begin;
    print(std::format("\nTotal: {} checks, {} failed, {:.1f} s\n", checkCount(), failureCount(), spent.count()));
    return failureCount() == 0 ? 0 : 1;
}

}  // namespace kromka::testing

int main(int argc, char** argv) {
#ifdef _WIN32
    SetConsoleOutputCP(CP_UTF8);
#endif
    return kromka::testing::run(argc > 1 ? argv[1] : nullptr, argc > 2 ? argv[2] : "");
}
