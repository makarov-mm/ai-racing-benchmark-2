#include "sim/simulation.hpp"

#include <format>

namespace kromka {

int FixedStepper::advance(double frameTime) {
    if (frameTime > kMaxFrame) {
        lostSteps_ += std::uint64_t((frameTime - kMaxFrame) / kPhysicsStep);
        frameTime = kMaxFrame;
    }
    accumulator_ += std::max(frameTime, 0.0);
    // The tolerance absorbs accumulated rounding so that 60 frames per second give exactly two ticks.
    const int steps = int((accumulator_ + 1e-9) / kPhysicsStep);
    accumulator_ = std::max(accumulator_ - steps * kPhysicsStep, 0.0);
    return steps;
}

std::string describe(const RaceEvent& e) {
    const auto name = [](std::size_t driver) { return kCars[driver].driver; };
    using Kind = RaceEvent::Kind;
    switch (e.kind) {
        case Kind::Pass: return std::format("{:7.2f} s  {} passes {} at {:.0f} m", e.time, name(e.driver), name(e.other), e.s);
        case Kind::Contact: return std::format("{:7.2f} s  {} and {} touch at {:.0f} m, closing {:.1f} m/s", e.time, name(e.driver), name(e.other), e.s, e.value);
        case Kind::OffTrack: return std::format("{:7.2f} s  {} leaves the asphalt at {:.0f} m", e.time, name(e.driver), e.s);
        case Kind::Reset: return std::format("{:7.2f} s  {} is put back at {:.0f} m, +{:.0f} s", e.time, name(e.driver), e.s, e.value);
        case Kind::Lap: return std::format("{:7.2f} s  {} completes a lap in {:.3f} s", e.time, name(e.driver), e.value);
        case Kind::Finish: return std::format("{:7.2f} s  {} finishes, total {:.3f} s", e.time, name(e.driver), e.value);
        case Kind::Retired: return std::format("{:7.2f} s  {} is not classified (DNF)", e.time, name(e.driver));
    }
    return {};
}

Simulation::Simulation(const Track& track, const CollisionWorld& world, const RaceSetup& setup) : track_(track), world_(world), setup_(setup) {
    const std::size_t count = racing() ? kCarCount : 1;
    if (racing() || setup.playerDriver) survey_ = std::make_unique<RoadSurvey>(track, world);
    racers_.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
        const CarId car = i == kPlayer ? setup.playerCar : CarId(i);
        const VehicleConfig& config = carInfo(car).config;
        Racer racer{car, Vehicle(config), RaceSession(track, racing() ? LapOrigin::Line : LapOrigin::Go), nullptr, {}, 0, 0, 0, 0, false, 0, 0, {}, {}};
        const DriverProfile* profile = i == kPlayer ? (setup.playerDriver ? setup.playerDriver : &kTestDriver) : setup.rivals[i];
        if (survey_) racer.driver = std::make_unique<AiDriver>(track, *survey_, *profile, config, driverSeed(setup.seed, i));
        racers_.push_back(std::move(racer));
    }
    for (Racer& r : racers_) vehicles_.push_back(&r.vehicle);
    controls_.resize(count);
    views_.resize(count);
    restart();
}

void Simulation::restart(std::uint32_t seed) {
    setup_.seed = seed;
    for (std::size_t i = 0; i < racers_.size(); ++i)
        if (racers_[i].driver) racers_[i].driver->reseed(driverSeed(seed, i));
    restart();
}

std::uint64_t Simulation::stateHash() const {
    std::uint64_t hash = 1469598103934665603ull;
    const auto add = [&](double v) {
        const auto bits = std::bit_cast<std::uint64_t>(v);
        for (int shift = 0; shift < 64; shift += 16) hash = (hash ^ ((bits >> shift) & 0xffffu)) * 1099511628211ull;
    };
    for (const Racer& r : racers_) {
        const VehicleState& v = r.vehicle.state();
        for (const DVec3& a : {v.position, v.velocity, v.angularVelocity}) add(a.x), add(a.y), add(a.z);
        add(v.orientation.x), add(v.orientation.y), add(v.orientation.z), add(v.orientation.w);
        for (const WheelState& w : v.wheels) add(w.spin), add(w.angle), add(w.compression), add(w.tread);
        add(r.session.sinceStart()), add(r.session.totalPenalty()), add(double(r.session.gatesPassed()));
    }
    return hash;
}

void Simulation::restart() {
    graceLeft_.reset();
    events_.clear();
    touchedAt_ = {};
    for (auto& row : touchedAt_) row.fill(-10);
    for (std::size_t i = 0; i < racers_.size(); ++i) {
        Racer& r = racers_[i];
        r.session.restart();
        r.safeS = Track::kGridS;
        r.safeLateral = 0;
        if (racing())
            for (const GridSlot& slot : kGrid)
                if (slot.car == CarId(i)) r.safeS = slot.s, r.safeLateral = slot.lateral;
        r.offTrackTimer = r.asphaltTimer = r.resetDelay = 0;
        r.outside = false;
        r.vehicle.place(track_, r.safeS, r.safeLateral);
        // The suspension settles before the countdown, so the cars do not sink in the first picture.
        if (racing())
            for (int k = 0; k < 90; ++k) r.vehicle.step(world_, {}, true);
        if (r.driver) r.driver->restart(r.safeS, r.safeLateral);
        r.coord = track_.project(r.vehicle.state().position);
        r.previous = r.current = capture(r.vehicle);
        ++r.teleportGeneration;
    }
    standings_.restart(track_, racers_.size());
    if (racing()) {
        std::vector<double> progress;
        for (const Racer& r : racers_) progress.push_back(r.session.progress(r.coord.s));
        standings_.tick(sessionList(), progress);
    }
    for (std::size_t a = 0; a < racers_.size(); ++a)
        for (std::size_t b = 0; b < racers_.size(); ++b) ahead_[a][b] = racing() && standings_.progressOf(a) > standings_.progressOf(b);
}

std::vector<const RaceSession*> Simulation::sessionList() const {
    std::vector<const RaceSession*> list;
    for (const Racer& r : racers_) list.push_back(&r.session);
    return list;
}

bool Simulation::raceOver() const {
    return std::ranges::all_of(racers_, [](const Racer& r) { return r.session.phase() == RacePhase::Finished; });
}

void Simulation::log(RaceEvent::Kind kind, std::size_t driver, std::size_t other, double value) {
    events_.push_back({kind, racers_[driver].session.sinceStart(), driver, other, racers_[driver].coord.s, value});
}

// ---------------------------------------------------------------- recovery

std::optional<TrackCoord> Simulation::clearSpot(std::size_t index, bool force) const {
    const Racer& me = racers_[index];
    const double length = track_.length();
    // At or behind the last safe point; a longer way back is only taken when traffic asks for it.
    std::optional<TrackCoord> best;
    double bestScore = -1e9;
    for (double back = 0; back <= 48; back += 6) {
        const double s = me.safeS - back;
        const double limit = track_.frame(s).halfWidth - 1.6;
        for (const double lateral : {std::clamp(me.safeLateral, -limit, limit), -limit, limit}) {
            double clearance = 1e9;
            for (std::size_t i = 0; i < racers_.size(); ++i) {
                if (i == index) continue;
                const Racer& other = racers_[i];
                const double ahead = wrapDelta(other.coord.s, s, length);
                const double speed = dot(other.vehicle.state().velocity, track_.frame(other.coord.s).tangent);
                const bool sameLane = std::abs(other.coord.lateral - lateral) < 2.4;
                // Cars from behind need time to react; cars in front only have to be out of the way.
                double room = ahead >= 0 ? ahead - 6.0 + 1.5 * std::min(speed, 0.0) : -ahead - 6.0 - 2.6 * std::max(speed, 0.0);
                if (!sameLane) room = std::max(room, ahead < 0 && -ahead < 1.2 * speed ? -2.0 : std::abs(ahead) > 6 ? 4.0 : std::abs(other.coord.lateral - lateral) - 2.4);
                clearance = std::min(clearance, room);
            }
            const double score = std::min(clearance, 10.0) - 0.05 * back - 0.2 * std::abs(lateral - me.safeLateral);
            if (score > bestScore && (force || clearance > 0)) bestScore = score, best = TrackCoord{wrap(s, length), lateral};
        }
    }
    return best;
}

void Simulation::putBack(std::size_t index, const TrackCoord& place) {
    Racer& r = racers_[index];
    r.vehicle.place(track_, place.s, place.lateral);
    r.coord = track_.project(r.vehicle.state().position);
    // Another reset starts from here, so repeating it never moves the car forwards.
    r.safeS = place.s;
    r.safeLateral = place.lateral;
    r.offTrackTimer = r.asphaltTimer = r.resetDelay = 0;
    r.outside = false;
    r.previous = r.current = capture(r.vehicle);
    ++r.teleportGeneration;
    if (r.driver) r.driver->afterReset();
}

void Simulation::resetToTrack(std::size_t index) {
    Racer& r = racers_[index];
    r.session.addPenalty();
    putBack(index, racers_.size() > 1 ? *clearSpot(index, true) : TrackCoord{r.safeS, r.safeLateral});
    log(RaceEvent::Kind::Reset, index, 0, RaceSession::kPenalty);
}

void Simulation::relocate(std::size_t index, double s, double lateral, double speed) {
    Racer& r = racers_[index];
    r.vehicle.place(track_, s, lateral, speed);
    r.coord = track_.project(r.vehicle.state().position);
    r.safeS = r.coord.s;
    r.safeLateral = lateral;
    r.previous = r.current = capture(r.vehicle);
    ++r.teleportGeneration;
    if (r.driver) {
        r.driver->restart(s, lateral);
        r.driver->afterReset();
    }
}

// ---------------------------------------------------------------- one tick

CarView Simulation::viewOf(const Racer& r) const {
    const VehicleState& state = r.vehicle.state();
    const BodyHull& hull = r.vehicle.config().hull;
    const TrackFrame frame = track_.frame(r.coord.s);
    const DVec3 forward = r.vehicle.forward();
    const double along = std::abs(dot(forward, frame.tangent)), across = std::abs(dot(forward, frame.right));
    const double halfLength = 0.5 * (hull.tailZ - hull.noseZ);
    return {r.coord.s, r.coord.lateral, dot(state.velocity, frame.tangent), dot(state.velocity, frame.right),
            halfLength * along + hull.halfWidth * across, hull.halfWidth * along + halfLength * across, true};
}

void Simulation::look() {
    for (std::size_t i = 0; i < racers_.size(); ++i) views_[i] = viewOf(racers_[i]);
}

Controls Simulation::controlsFor(std::size_t index, const TickInput& input) {
    Racer& r = racers_[index];
    const bool finished = r.session.phase() == RacePhase::Finished;
    const bool human = index == kPlayer && !setup_.playerDriver;
    if (human && !(racing() && finished)) {
        Controls controls = input.controls;
        if (finished) {
            // After the finish the car stops smoothly.
            controls = {0, 0.7, controls.steer, false};
            if (r.vehicle.forwardSpeed() < 0.5) controls.brake = 0;
        }
        return controls;
    }
    const double sinceStart = r.session.phase() == RacePhase::Countdown ? -r.session.countdownLeft() : r.session.sinceStart();
    const AiDriver::Decision d = r.driver->drive(r.vehicle, {index, views_, sinceStart, finished, r.session.gateMissed(), int(r.session.lapsDone())});
    if (d.requestReset && r.session.phase() == RacePhase::Running) {
        // Wait for a gap in the traffic, but not forever.
        r.resetDelay += kPhysicsStep;
        if (const auto place = clearSpot(index, r.resetDelay > 5)) {
            r.session.addPenalty();
            putBack(index, *place);
            log(RaceEvent::Kind::Reset, index, 0, RaceSession::kPenalty);
            return {};
        }
    }
    return d.controls;
}

void Simulation::stepVehicles() {
    if (racers_.size() == 1) {
        racers_[0].vehicle.step(world_, controls_[0], racers_[0].session.holdOnGrid());
        return;
    }
    for (std::size_t i = 0; i < racers_.size(); ++i) vehicles_[i] = &racers_[i].vehicle;
    contacts_.begin(vehicles_);
    for (std::size_t i = 0; i < racers_.size(); ++i) racers_[i].vehicle.beginTick(world_, controls_[i], racers_[i].session.holdOnGrid());
    constexpr double dt = kPhysicsStep / kSubsteps;
    for (int k = 0; k < kSubsteps; ++k) {
        for (Racer& r : racers_) r.vehicle.applyForces(dt);
        contacts_.solve(vehicles_, world_, dt);
        for (Racer& r : racers_) r.vehicle.advance(dt);
    }
    for (Racer& r : racers_) r.vehicle.endTick();
}

void Simulation::tick(const TickInput& input) {
    ++tickCount_;
    if (input.resetToTrack && race().phase() == RacePhase::Running) resetToTrack();

    look();
    for (std::size_t i = 0; i < racers_.size(); ++i) controls_[i] = controlsFor(i, input);
    std::array<DVec3, kCarCount> before;
    for (std::size_t i = 0; i < racers_.size(); ++i) {
        racers_[i].previous = racers_[i].current;
        before[i] = racers_[i].vehicle.state().position;
    }
    stepVehicles();

    for (std::size_t i = 0; i < racers_.size(); ++i) {
        Racer& r = racers_[i];
        if (!r.vehicle.isFinite()) {
            resetToTrack(i);
            continue;
        }
        r.coord = track_.project(r.vehicle.state().position, r.coord.s);
        const TrackFrame frame = track_.frame(r.coord.s);
        const std::size_t laps = r.session.lapsDone();
        const bool finished = r.session.finished();
        r.session.tick(before[i], r.vehicle.state().position, dot(r.vehicle.state().velocity, frame.tangent), kPhysicsStep);
        if (r.session.lapsDone() > laps) log(RaceEvent::Kind::Lap, i, 0, r.session.laps().back().time);
        if (r.session.finished() && !finished) log(RaceEvent::Kind::Finish, i, 0, r.session.totalTime());
        updateSafePoint(r);
        r.current = capture(r.vehicle);
    }
    if (racing()) updateStatistics();
}

// Order, gaps, passes, contacts and the time limit after the player's finish.
void Simulation::updateStatistics() {
    std::array<double, kCarCount> progress{};
    for (std::size_t i = 0; i < racers_.size(); ++i) progress[i] = racers_[i].session.progress(racers_[i].coord.s);
    standings_.tick(sessionList(), progress);
    const double clock = race().sinceStart();
    if (race().holdOnGrid()) return;

    for (std::size_t a = 0; a < racers_.size(); ++a) {
        Racer& r = racers_[a];
        const double beyond = std::abs(r.coord.lateral) - track_.frame(r.coord.s).halfWidth;
        r.asphaltTimer = beyond > 0.2 ? r.asphaltTimer + kPhysicsStep : 0;
        if (r.asphaltTimer > 0.15 && !r.outside) log(RaceEvent::Kind::OffTrack, a), r.outside = true;
        if (beyond < -0.8) r.outside = false;
        for (std::size_t b = 0; b < racers_.size(); ++b) {
            if (a == b || racers_[b].session.phase() == RacePhase::Finished || r.session.phase() == RacePhase::Finished) continue;
            // Three metres of hysteresis: a wheel in front is not a pass yet.
            const bool nowAhead = progress[a] > progress[b] + (ahead_[a][b] ? -3.0 : 3.0);
            if (nowAhead && !ahead_[a][b] && progress[a] > 0) log(RaceEvent::Kind::Pass, a, b);
            ahead_[a][b] = nowAhead;
        }
    }
    for (const CarContact& c : contacts_.contacts()) {
        double& last = touchedAt_[c.a][c.b];
        if (c.normalSpeed > 0.25 && clock - last > 1.0) log(RaceEvent::Kind::Contact, c.a, c.b, c.normalSpeed);
        last = clock;
    }
    if (race().phase() == RacePhase::Finished && !graceLeft_) graceLeft_ = Standings::kGraceTime;
    if (graceLeft_ && *graceLeft_ > 0 && !raceOver()) {
        *graceLeft_ -= kPhysicsStep;
        if (*graceLeft_ <= 1e-9) {
            *graceLeft_ = 0;
            for (std::size_t i = 0; i < racers_.size(); ++i)
                if (racers_[i].session.phase() != RacePhase::Finished) racers_[i].session.retire(), log(RaceEvent::Kind::Retired, i);
        }
    }
}

void Simulation::updateSafePoint(Racer& r) {
    const TrackFrame frame = track_.frame(r.coord.s);
    const double outside = std::abs(r.coord.lateral) - frame.halfWidth;
    // Falling under the road or behind a barrier is impossible in normal driving; this safety net returns the car by itself.
    const double height = r.vehicle.state().position.y - track_.surfacePoint(r.coord.s, std::clamp(r.coord.lateral, -20.0, 20.0)).y;
    r.offTrackTimer = (outside > 14 || height < -1.5) ? r.offTrackTimer + kPhysicsStep : 0;
    if (r.offTrackTimer > 0.5) {
        resetToTrack(std::size_t(&r - racers_.data()));
        return;
    }
    if (r.session.phase() != RacePhase::Running || r.session.gateMissed()) return;

    const bool grounded = std::ranges::all_of(r.vehicle.state().wheels, &WheelState::contact);
    const bool aligned = dot(r.vehicle.forward(), frame.tangent) > 0.85 && std::abs(r.vehicle.slipAngle()) < 0.20;
    const double progress = wrapDelta(r.coord.s, r.safeS, track_.length());
    // The recovery point only moves forward and never jumps over uncounted gates.
    const double sinceGate = wrapDelta(r.coord.s, r.session.lastGateS(), track_.length());
    const double gateSpacing = track_.length() / double(Track::kGateCount);
    if (grounded && aligned && outside < -0.9 && progress > 0 && progress < 60 && sinceGate > -20 && sinceGate < gateSpacing + 2) {
        r.safeS = r.coord.s;
        const double limit = frame.halfWidth - 1.6;
        r.safeLateral = std::clamp(r.coord.lateral, -limit, limit);
    }
}

VehiclePose Simulation::capture(const Vehicle& vehicle) {
    const VehicleState& s = vehicle.state();
    VehiclePose pose{s.position, s.orientation, {}};
    for (std::size_t i = 0; i < kWheelCount; ++i) pose.wheels[i] = {s.wheels[i].compression, s.wheels[i].angle, s.wheels[i].steer, s.wheels[i].spin};
    return pose;
}

VehiclePose Racer::pose(double alpha) const {
    VehiclePose out;
    out.position = lerp(previous.position, current.position, alpha);
    out.orientation = slerp(previous.orientation, current.orientation, alpha);
    for (std::size_t i = 0; i < kWheelCount; ++i) {
        const VehiclePose::Wheel &a = previous.wheels[i], &b = current.wheels[i];
        out.wheels[i] = {lerp(a.compression, b.compression, alpha), a.angle + wrapAngle(b.angle - a.angle) * alpha, lerp(a.steer, b.steer, alpha), b.spin};
    }
    return out;
}

}  // namespace kromka
