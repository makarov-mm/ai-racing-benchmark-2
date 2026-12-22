#include "game/session.hpp"

#include "core/log.hpp"
#include "world/builders.hpp"

namespace kromka {

GameSession::GameSession(const Track& track, const CollisionWorld& world, const Terrain& terrain, const WorldData& data, const RaceSetup& setup)
    : terrain_(terrain), data_(data), simulation_(track, world, setup), camera_(world, terrain), skids_(world), cars_(simulation_.racers().size()) {
    for (std::size_t i = 0; i < cars_.size(); ++i) settle(i);
    ++generation_;
    present(0, 1);
}

void GameSession::restart() {
    simulation_.restart();
    clean();
}

void GameSession::restart(std::uint32_t seed) {
    simulation_.restart(seed);
    clean();
}

void GameSession::graphicsRebuilt() {
    skids_.uploadAgain();
    ++generation_;
}

void GameSession::clean() {
    loggedEvents_ = 0;
    skids_.clear();
    particles_.clear();
    camera_.snap();
    for (std::size_t i = 0; i < cars_.size(); ++i) settle(i);
    ++generation_;
}

// After a teleport nothing of the old place may linger in the picture.
void GameSession::settle(std::size_t car) {
    CarVisual& c = cars_[car];
    const Racer& r = simulation_.racers()[car];
    c.seenTeleport = r.teleportGeneration;
    c.pose = r.pose(1);
    c.sky = skyAt(toFloat(r.vehicle.state().position), r.coord.s);
    c.headlights = gallerySky(r.coord.s) < 0.6f ? 1.0f : 0.0f;
    c.brakeGlow = c.reverseGlow = 0;
}

void GameSession::logEvents() {
    const std::span<const RaceEvent> events = simulation_.events();
    if (simulation_.racing())
        for (; loggedEvents_ < events.size(); ++loggedEvents_) log::info("Race: {}", describe(events[loggedEvents_]));
}

void GameSession::tick(const TickInput& input) {
    simulation_.tick(input);
    logEvents();
    for (std::size_t i = 0; i < cars_.size(); ++i) {
        const Racer& r = simulation_.racers()[i];
        if (r.teleportGeneration != cars_[i].seenTeleport) {
            settle(i);
            skids_.breakStrips(i);
            if (i == Simulation::kPlayer) {
                camera_.snap();
                ++generation_;
            }
            continue;
        }
        const float range = distance(toFloat(r.vehicle.state().position), view_.position);
        skids_.addTick(i, r.vehicle, time_);
        particles_.addTick(i, r.vehicle, cars_[i].sky, smoothstep(190.0f, 45.0f, range));
    }
    for (const CarContact& c : simulation_.carContacts()) {
        particles_.addTouch(c, cars_[c.a].sky);
        if (c.a == Simulation::kPlayer || c.b == Simulation::kPlayer) camera_.addShake(std::min(float(c.impulse) / 9000.0f, 0.4f));
    }

    // The camera reacts to kerb ripples and impacts.
    const Vehicle& car = simulation_.vehicle();
    const auto speed = float(length(car.state().velocity));
    for (const WheelState& w : car.state().wheels)
        if (w.contact && w.surface == Surface::Kerb) camera_.addShake(0.0045f * smoothstep(4.0f, 30.0f, speed));
    for (const ImpactEvent& e : car.impacts()) camera_.addShake(std::min(float(e.impulse) / 9000.0f, 0.5f));
}

void GameSession::place(std::size_t car, double s, double lateral, double speed) {
    simulation_.relocate(car, s, lateral, speed);
    settle(car);
    skids_.breakStrips(car);
    if (car == Simulation::kPlayer) camera_.snap();
    ++generation_;
}

float GameSession::skyAt(const Vec3& p, double s) const { return terrain_.skyVisibility(p.x, p.z) * gallerySky(s); }

void GameSession::present(float dt, double alpha) {
    time_ += double(dt);
    frameTime_ = dt;
    obstacles_.clear();
    for (std::size_t i = 0; i < cars_.size(); ++i) {
        CarVisual& c = cars_[i];
        const Racer& r = simulation_.racers()[i];
        const Vehicle& car = r.vehicle;
        c.pose = r.pose(alpha);
        const double s = r.coord.s;
        c.sky += (skyAt(toFloat(c.pose.position), s) - c.sky) * (dt > 0 ? damp(9.0f, dt) : 0.0f);
        // The headlights come on half a second before the portal.
        const double ahead = std::max(car.forwardSpeed(), 5.0) * 0.5;
        const bool dark = gallerySky(s) < 0.6f || gallerySky(s + ahead) < 0.6f;
        const auto ease = [&](float& value, bool on, float rate) { value += ((on ? 1.0f : 0.0f) - value) * (dt > 0 ? damp(rate, dt) : 0.0f); };
        ease(c.headlights, dark, 12);
        ease(c.brakeGlow, car.braking(), 28);
        ease(c.reverseGlow, car.reversing(), 20);
        if (i != Simulation::kPlayer) {
            const Vec3 forward = toFloat(rotate(c.pose.orientation, DVec3{0, 0, -1})), p = toFloat(c.pose.position);
            const BodyHull& hull = car.config().hull;
            const float middle = float(hull.noseZ + hull.tailZ) * 0.5f;
            obstacles_.push_back({p - forward * middle, forward, float(hull.tailZ - hull.noseZ) * 0.5f, float(hull.halfWidth), p.y + float(car.config().height - car.config().centerOfMassHeight)});
        }
    }
    particles_.update(dt);
    const gfx::Camera own = camera_.update(cars_[Simulation::kPlayer].pose, simulation_.vehicle(), obstacles_, dt);
    view_ = override_ ? *override_ : own;
}

gfx::CarPose GameSession::carPose(std::size_t index) const {
    const CarVisual& visual = cars_[index];
    const Racer& racer = simulation_.racers()[index];
    const Vehicle& car = racer.vehicle;
    const CarModel& model = data_.cars[std::size_t(racer.car)];
    const VehicleConfig& config = car.config();
    gfx::CarPose out;
    out.model = std::uint32_t(racer.car);
    out.body = toMat4(toFloat(visual.pose.orientation), toFloat(visual.pose.position));
    for (std::size_t i = 0; i < kWheelCount; ++i) {
        const VehiclePose::Wheel& w = visual.pose.wheels[i];
        Vec3 mount = toFloat(Vehicle::wheelMount(config, i));
        mount.y += float(w.compression);
        const Quat steer = Quat::axisAngle({0, 1, 0}, -float(w.steer));
        const Quat side = i % 2 == 0 ? Quat::axisAngle({0, 1, 0}, kPi<float>) : Quat{};
        const Mat4 place = out.body * toMat4(steer, mount);
        out.hubs[i] = place * toMat4(side, {});
        out.wheels[i] = place * toMat4(Quat::axisAngle({1, 0, 0}, -float(w.angle)) * side, {});
        const WheelState& state = car.state().wheels[i];
        // The spokes blur over 1/80 s, at most until the image of one spoke reaches the next.
        const float sector = 2 * kPi<float> / float(model.spokes);
        out.wheelBlur[i] = std::clamp(float(state.spin) / 80, -sector, sector) * (i % 2 == 0 ? 1.0f : -1.0f);
        // The contact patch follows the interpolated wheel, not the last tick.
        const Vec3 ground = transformPoint(place, {0, -float(config.wheelRadius), 0});
        out.contacts[i] = {ground, state.contact ? saturate(float(state.load) / 1800.0f) : 0.0f};
    }
    const float turn = float(visual.pose.wheels[FrontLeft].steer + visual.pose.wheels[FrontRight].steer) * 0.5f;
    out.steeringWheel = out.body * toMat4(Quat::axisAngle(model.steeringAxis, -turn * 4.5f), model.steeringPivot);
    out.footprint = {float(config.hull.halfWidth) - 0.255f, float(config.hull.noseZ) + 0.27f, float(config.hull.tailZ) - 0.27f, 0.17f - float(config.centerOfMassHeight)};
    out.brake = visual.brakeGlow;
    out.reverse = visual.reverseGlow;
    out.headlights = visual.headlights;
    out.skyVisibility = visual.sky;
    out.generation = visual.seenTeleport;
    return out;
}

gfx::FrameInput GameSession::frame(std::span<const gfx::HudItem> hud) {
    carPoses_.clear();
    for (std::size_t i = 0; i < cars_.size(); ++i) carPoses_.push_back(carPose(i));
    gfx::FrameInput input;
    input.time = time_;
    input.deltaTime = frameTime_;
    input.camera = view_;
    input.cars = carPoses_;
    input.skids = skids_.view();
    input.particles = particles_.build(view_.position, view_.forward);
    input.hud = hud;
    input.generation = generation_;
    // The lights on the arch follow the digits: 3, 2, 1, GO.
    const RaceSession& race = simulation_.race();
    input.startLights = race.phase() != RacePhase::Countdown ? -1 : 3 - std::min(int(std::ceil(race.countdownLeft() - 1e-6)) - 1, 3);
    return input;
}

}  // namespace kromka
