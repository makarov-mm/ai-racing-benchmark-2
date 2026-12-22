#include "sim/vehicle.hpp"

namespace kromka {
namespace {

constexpr double kRpmToRad = 2 * kPi<double> / 60;
constexpr double kRayHeight = 0.36;        // start of the suspension ray above the wheel centre
constexpr double kLateralEllipse = 0.97;   // lateral half-axis of the friction ellipse relative to the longitudinal one
constexpr double kClutchStiffness = 120;   // N·m·s/rad
constexpr double kClutchCapacity = 950;    // N·m
// Normalised grip curve: zero at zero, one at rho = 1, smooth decay to slideRatio.
double gripCurve(double rho, double slideRatio) {
    const double c = 2.0 - 2.0 / kPi<double> * std::asin(slideRatio);
    const double b = std::tan(kPi<double> / (2.0 * c));
    return std::sin(c * std::atan(b * rho));
}

SurfaceConfig mix(const SurfaceConfig& a, const SurfaceConfig& b, double t) {
    return {lerp(a.friction, b.friction, t), lerp(a.slideRatio, b.slideRatio, t), lerp(a.peakSlip, b.peakSlip, t),
            lerp(a.peakAngle, b.peakAngle, t), lerp(a.rollingResistance, b.rollingResistance, t)};
}

// How far the friction has moved from dry to wet asphalt.
double wetnessOf(const WaterSample& water) { return std::max(kWaterGrip.dampShare * water.damp, smoothstep(0.0, kWaterGrip.filmDepth, water.depth)); }

SurfaceConfig gripAt(const GroundHit& hit) {
    const SurfaceConfig& base = kSurfaces[std::size_t(hit.surface)];
    return hit.surface == Surface::Asphalt ? mix(base, kWetAsphalt, wetnessOf(hit.water)) : base;
}

// Share of the tread lifted by water. The critical speed falls with depth, so the loss grows smoothly with both.
double hydroplaningAt(double depth, double speed) {
    const WaterGripConfig& c = kWaterGrip;
    if (depth <= c.lossFrom || speed < 5) return 0;
    const double critical = c.criticalSpeed * std::pow(c.referenceDepth / depth, c.depthExponent);
    return c.maxLoss * smoothstep(c.lossFrom, c.lossTo, depth) * smoothstep(c.onset, c.full, speed / critical);
}

}  // namespace

double Vehicle::waterGrip(double depth, double speed) {
    const double wet = wetnessOf({depth, 0});
    return lerp(1.0, kWetAsphalt.friction / kSurfaces[0].friction, wet) * (1 - hydroplaningAt(depth, speed));
}

DVec3 Vehicle::wheelMount(const VehicleConfig& c, std::size_t wheel) {
    const AxleConfig& axle = wheel < 2 ? c.front : c.rear;
    return {wheel % 2 == 0 ? -axle.halfTrack : axle.halfTrack, c.wheelRadius - c.centerOfMassHeight, -axle.position};
}

void Vehicle::place(const Track& track, double s, double lateral, double speed) {
    const DVec3 ground = track.surfacePoint(s, lateral);
    const DVec3 ahead = track.surfacePoint(s + 1.3, lateral), behind = track.surfacePoint(s - 1.35, lateral);
    placeAt(ground, normalize(ahead - behind), track.surfaceNormal(s, lateral), speed);
}

void Vehicle::placeAt(const DVec3& groundPoint, const DVec3& forward, const DVec3& up, double speed) {
    const DVec3 back = -forward;
    const DVec3 right = normalize(cross(up, back));
    const DVec3 trueUp = cross(back, right);
    state_ = {};
    state_.position = groundPoint + trueUp * config_.centerOfMassHeight;
    state_.orientation = normalize(DQuat::fromBasis(right, trueUp, back));
    state_.velocity = forward * speed;
    state_.engineSpeed = config_.engine.idleRpm * kRpmToRad;
    state_.gear = 1;
    for (WheelState& w : state_.wheels) w.spin = speed / config_.wheelRadius;
    contacts_ = {};
    bodyContacts_.clear();
    impacts_.clear();
    footBrake_ = shiftTimer_ = reverseTimer_ = idleTimer_ = 0;
    sinceShift_ = 10;
    tractionFactor_ = 1;
    limiterCut_ = false;
    frontFriction_ = 1;
    longitudinalAcceleration_ = lateralAcceleration_ = stabilityRate_ = 0;
}

double Vehicle::slipAngle() const {
    const DVec3 local = rotateInverse(state_.orientation, state_.velocity);
    if (std::hypot(local.x, local.z) < 2.0) return 0;
    return std::atan2(local.x, -local.z);
}

bool Vehicle::isFinite() const {
    const DQuat& q = state_.orientation;
    return kromka::isFinite(state_.position) && kromka::isFinite(state_.velocity) && kromka::isFinite(state_.angularVelocity) &&
           std::isfinite(dot(q, q)) && std::isfinite(state_.engineSpeed) &&
           std::ranges::all_of(state_.wheels, [](const WheelState& w) { return std::isfinite(w.spin) && std::isfinite(w.slipLong) && std::isfinite(w.slipLat); });
}

void Vehicle::step(const CollisionWorld& world, const Controls& controls, bool holdOnGrid) {
    beginTick(world, controls, holdOnGrid);
    constexpr double dt = kPhysicsStep / kSubsteps;
    for (int i = 0; i < kSubsteps; ++i) {
        applyForces(dt);
        solveObstacles(world, dt);
        advance(dt);
    }
    endTick();
}

void Vehicle::beginTick(const CollisionWorld& world, const Controls& controls, bool holdOnGrid) {
    impacts_.clear();
    velocityBefore_ = state_.velocity;
    slideBefore_ = slipAngle();
    hold_ = holdOnGrid;

    updateControls(controls, holdOnGrid);
    updateSteering(controls.steer);
    updateGearbox();
    findContacts(world);
    world.collectWalls({state_.position.x, state_.position.z}, 4.0, nearbyWalls_);
}

void Vehicle::solveObstacles(const CollisionWorld& world, double dt) {
    collideWalls(world, dt);
    collideGround();
}

void Vehicle::endTick() {
    for (WheelState& w : state_.wheels) w.angle = wrap(w.angle, 2 * kPi<double>);
    updateTread();
    stabilityRate_ += (wrapAngle(slipAngle() - slideBefore_) / kPhysicsStep - stabilityRate_) * damp(25.0, kPhysicsStep);
    const DVec3 acceleration = rotateInverse(state_.orientation, (state_.velocity - velocityBefore_) / kPhysicsStep);
    longitudinalAcceleration_ += (-acceleration.z - longitudinalAcceleration_) * damp(12.0, kPhysicsStep);
    lateralAcceleration_ += (acceleration.x - lateralAcceleration_) * damp(12.0, kPhysicsStep);
}

// The tread soaks up water while it rolls through it, then loses it over the next metres of dry road.
void Vehicle::updateTread() {
    const WaterGripConfig& c = kWaterGrip;
    for (WheelState& w : state_.wheels) {
        const double rolled = std::max(std::abs(w.spin) * config_.wheelRadius, w.contact ? length(w.patchVelocity) : 0.0) * kPhysicsStep;
        if (w.contact && w.surface == Surface::Asphalt && w.waterDepth > 0.0002) {
            w.tread = lerp(w.tread, 1.0, 1 - std::exp(-(rolled / c.soakDistance) * smoothstep(0.0002, 0.0015, w.waterDepth)));
        } else {
            const double dampFloor = w.contact ? 0.35 * w.wetness : 0.0;
            w.tread = std::max(w.tread * std::exp(-(w.contact ? rolled / c.dryingDistance : 0.0) - kPhysicsStep / c.dryingTime), std::min(w.tread, dampFloor));
        }
    }
}

// ---------------------------------------------------------------- controls

void Vehicle::updateControls(const Controls& controls, bool hold) {
    constexpr double dt = kPhysicsStep;
    const double v = forwardSpeed();
    const bool gas = controls.throttle > 0.05, stop = controls.brake > 0.05;

    // S engages reverse after a stop and a short hold, W returns to first gear.
    if (!reversing() && stop && !gas && std::abs(v) < 0.6 && !hold) {
        reverseTimer_ += dt;
        if (reverseTimer_ >= config_.reverseDelay) {
            state_.gear = -1;
            reverseTimer_ = 0;
        }
    } else {
        reverseTimer_ = 0;
    }
    if (reversing() && gas && v > -0.6) state_.gear = 1;

    double wantThrottle = reversing() ? controls.brake : controls.throttle;
    double wantBrake = reversing() ? controls.throttle : controls.brake;
    if (!reversing() && gas && v < -1.0) std::swap(wantThrottle, wantBrake);  // W brakes first while rolling backwards

    // Without pedals a standing car holds itself and does not roll down the slope.
    idleTimer_ = (!gas && !stop && state_.velocity.x * state_.velocity.x + state_.velocity.z * state_.velocity.z < 0.12) ? idleTimer_ + dt : 0;
    if (idleTimer_ > 0.4) wantBrake = 1;

    state_.throttle = approach(state_.throttle, saturate(wantThrottle), config_.throttleRate * dt);
    state_.brake = approach(state_.brake, saturate(wantBrake), config_.brakeRate * dt);
    state_.handbrake = approach(state_.handbrake, controls.handbrake ? 1.0 : 0.0, config_.handbrakeRate * dt);
    if (hold) state_.brake = state_.handbrake = 1;
    footBrake_ = state_.brake;
}

double Vehicle::maxYawRate() const {
    // Yaw limit from the front axle grip: on wet road and grass the steering asks for less.
    const double v = std::max(forwardSpeed(), 4.0);
    return std::min(config_.steerGripShare * frontFriction_ * kGravity / v, 1.5);
}

void Vehicle::updateSteering(double steerInput) {
    constexpr double dt = kPhysicsStep;
    const VehicleConfig& c = config_;
    const DVec3 local = rotateInverse(state_.orientation, state_.velocity);
    const double v = std::max(-local.z, 0.0);
    const double yawRate = -dot(state_.angularVelocity, up());  // plus means right
    const double friction = 0.5 * (state_.wheels[FrontLeft].friction + state_.wheels[FrontRight].friction);
    if (friction > 0.1) frontFriction_ += (friction - frontFriction_) * damp(8.0, dt);

    steerInput = std::clamp(steerInput, -1.0, 1.0);
    const bool returning = std::abs(steerInput) < std::abs(state_.steer) || steerInput * state_.steer < 0;
    const double rate = returning ? c.steerReturnRate : lerp(c.steerRate, c.steerRateFast, smoothstep(8.0, 45.0, v) * (1 - state_.handbrake));
    state_.steer = approach(state_.steer, steerInput, rate * dt);

    // Direction of motion of the front axle. The wheels follow it in corners and slides (caster effect),
    // and stay centred on a straight without steering.
    const double beta = std::atan2(local.x, std::max(v, 1.0));
    const double frontDirection = std::atan2(local.x + yawRate * c.front.position, std::max(v, 1.0));
    const double follow = std::max(smoothstep(0.0, 0.35, std::abs(state_.steer)), smoothstep(c.casterFrom, c.casterTo, std::abs(beta)));
    const double wantedYaw = state_.steer * lerp(maxYawRate(), c.driftYawRate, state_.handbrake);
    const double slip = std::clamp(state_.steer * lerp(c.steerSlipAngle, c.steerSlipDrift, state_.handbrake) + c.steerYawGain * (wantedYaw - yawRate),
                                   -c.steerSlipDrift, c.steerSlipDrift);
    const double assisted = follow * frontDirection + slip;
    const double direct = state_.steer * c.maxSteer;
    const double target = std::clamp(lerp(direct, assisted, smoothstep(3.5, 10.0, v)), -c.maxSteer, c.maxSteer);
    for (std::size_t i = 0; i < 2; ++i) state_.wheels[i].steer += (target - state_.wheels[i].steer) * damp(c.steerResponse, dt);
}

double Vehicle::gearRatio() const {
    const GearboxConfig& g = config_.gearbox;
    return (state_.gear < 0 ? -g.reverse : g.forward[std::size_t(state_.gear - 1)]) * g.finalDrive;
}

void Vehicle::updateGearbox() {
    constexpr double dt = kPhysicsStep;
    shiftTimer_ = std::max(0.0, shiftTimer_ - dt);
    sinceShift_ += dt;
    if (state_.gear < 1 || shiftTimer_ > 0 || state_.handbrake > 0.3) return;

    const GearboxConfig& g = config_.gearbox;
    // Revolutions from the car speed, not the wheel speed: wheelspin does not fool the gearbox.
    const double speed = std::hypot(state_.velocity.x, state_.velocity.z);
    const double rpm = speed / config_.wheelRadius * gearRatio() / kRpmToRad;
    const auto shift = [&](int direction) {
        state_.gear += direction;
        shiftTimer_ = g.shiftTime + g.engageTime;
        sinceShift_ = 0;
    };
    const bool sliding = std::abs(slipAngle()) > 0.28 && speed > 6;
    const double ratioDown = state_.gear > 1 ? g.forward[std::size_t(state_.gear - 2)] / g.forward[std::size_t(state_.gear - 1)] : 0;
    const double rpmBelow = rpm * ratioDown;
    if (state_.gear < 6 && engineRpm() > g.upshiftRpm && rpm > g.upshiftRpm * 0.80 && sinceShift_ > 0.30 && !sliding) {
        shift(+1);
    } else if (state_.gear > 1 && sinceShift_ > 0.24) {
        // First gear engages only at very low speed: a short gear in a corner would break the axle loose and make the gearbox hunt.
        const bool demand = state_.throttle > 0.9 || state_.brake > 0.5;
        const double kickdown = state_.gear == 2 ? 3900 : 5400;
        const double lugging = state_.gear == 2 ? 2100 : g.downshiftRpm;
        if (rpm < lugging || (demand && !sliding && rpmBelow < kickdown)) shift(-1);
    }
}

double Vehicle::engineTorque(double rpm) const {
    const auto& curve = EngineConfig::kTorque;
    if (rpm <= curve.front().x) return curve.front().y;
    for (std::size_t i = 1; i < curve.size(); ++i)
        if (rpm < curve[i].x) return lerp(curve[i - 1].y, curve[i].y, inverseLerp(curve[i - 1].x, curve[i].x, rpm));
    return curve.back().y;
}

// ---------------------------------------------------------------- contacts

void Vehicle::findContacts(const CollisionWorld& world) {
    const DVec3 bodyUp = up();
    const double radius = config_.wheelRadius;
    const double reach = kRayHeight + config_.suspensionTravelDown + radius + 0.02;

    for (std::size_t i = 0; i < kWheelCount; ++i) {
        const DVec3 mount = wheelMount(config_, i);
        const double steer = state_.wheels[i].steer;
        const DVec3 heading = rotate(state_.orientation, DVec3{std::sin(steer), 0, -std::cos(steer)});
        const DVec3 axle = cross(heading, bodyUp);
        const DVec3 origin = state_.position + rotate(state_.orientation, mount + DVec3{0, kRayHeight, 0});
        const double halfWidth = (i < 2 ? config_.front.tyreWidth : config_.rear.tyreWidth) * 0.33;

        // The wheel is a disc: three rays along the rolling direction on two tracks. The nearest contact of a track sets its height.
        WheelContact contact;
        WheelState& wheel = state_.wheels[i];
        double centerDistance = 0;
        int tracks = 0;
        for (const double side : {-1.0, 1.0}) {
            double best = 1e9;
            std::optional<GroundHit> bestHit;
            for (const double along : {-0.13, 0.0, 0.13}) {
                const double discDrop = std::sqrt(radius * radius - along * along);
                const auto hit = world.raycast(origin + heading * along + axle * (side * halfWidth), -bodyUp, reach);
                if (hit && dot(hit->normal, bodyUp) > 0.2 && hit->distance - discDrop < best) {
                    best = hit->distance - discDrop;
                    bestHit = hit;
                }
            }
            if (!bestHit || best > kRayHeight + config_.suspensionTravelDown) continue;
            const SurfaceConfig grip = gripAt(*bestHit);
            contact.grip = tracks == 0 ? grip : mix(contact.grip, grip, 0.5);
            contact.normal += bestHit->normal;
            centerDistance += best;
            if (tracks == 0 || bestHit->surface != Surface::Asphalt) wheel.surface = bestHit->surface;
            const double wet = bestHit->surface == Surface::Asphalt ? wetnessOf(bestHit->water) : bestHit->water.damp * 0.5;
            wheel.wetness = tracks == 0 ? wet : 0.5 * (wheel.wetness + wet);
            wheel.waterDepth = tracks == 0 ? bestHit->water.depth : 0.5 * (wheel.waterDepth + bestHit->water.depth);
            wheel.s = bestHit->s;
            ++tracks;
        }
        contact.valid = tracks > 0;
        if (contact.valid) {
            contact.normal = normalize(contact.normal);
            // Contact plane for the duration of the inner steps.
            contact.point = origin - bodyUp * (centerDistance / tracks + radius);
        } else {
            wheel.wetness = wheel.waterDepth = 0;
        }
        contacts_[i] = contact;
    }

    // The body touches the ground only when the suspension bottoms out or the car leans heavily.
    bodyContacts_.clear();
    const bool bottoming = std::ranges::any_of(state_.wheels, [&](const WheelState& w) { return w.compression > 0.05; });
    if (!bottoming && bodyUp.y > 0.94) return;
    for (const DVec3& local : config_.hull.underside) {
        const DVec3 p = state_.position + rotate(state_.orientation, local);
        if (const auto hit = world.raycast(p + DVec3{0, 1.2, 0}, {0, -1, 0}, 1.5)) bodyContacts_.push_back({local, hit->point, hit->normal});
    }
}

// ---------------------------------------------------------------- dynamics

DVec3 Vehicle::applyInverseInertia(const DVec3& torque) const {
    const DVec3 local = rotateInverse(state_.orientation, torque);
    const DVec3& i = config_.inertia;
    return rotate(state_.orientation, DVec3{local.x / i.x, local.y / i.y, local.z / i.z});
}

void Vehicle::applyImpulse(const DVec3& impulse, const DVec3& arm) {
    state_.velocity += impulse / config_.mass;
    state_.angularVelocity += applyInverseInertia(cross(arm, impulse));
}

double Vehicle::impulseDenominator(const DVec3& arm, const DVec3& direction) const {
    return 1 / config_.mass + dot(cross(applyInverseInertia(cross(arm, direction)), arm), direction);
}

void Vehicle::applyForces(double dt) {
    const VehicleConfig& c = config_;
    const bool hold = hold_;
    const DVec3 bodyUp = up();
    DVec3 force{0, -c.mass * kGravity, 0};
    DVec3 torque;

    // Aerodynamics: drag at the centre of mass, downforce at the axles.
    const double speed = length(state_.velocity);
    const double dynamicPressure = 0.5 * c.airDensity * speed;
    force -= state_.velocity * (dynamicPressure * c.dragArea);
    const double forwardV = forwardSpeed();
    const double lift = 0.5 * c.airDensity * forwardV * forwardV;
    for (const auto& [area, position] : {std::pair{c.downforceFront, c.front.position}, std::pair{c.downforceRear, c.rear.position}}) {
        const DVec3 f = bodyUp * (-lift * area);
        force += f;
        torque += cross(rotate(state_.orientation, DVec3{0, 0, -position}), f);
    }

    // Suspension geometry at the current body position.
    struct Working {
        DVec3 arm, forward, side;
        double load{}, longForce{};
    };
    std::array<Working, kWheelCount> work;
    for (std::size_t i = 0; i < kWheelCount; ++i) {
        WheelState& w = state_.wheels[i];
        const WheelContact& contact = contacts_[i];
        w.contact = false;
        w.compressionRate = 0;
        if (!contact.valid) continue;
        const DVec3 origin = state_.position + rotate(state_.orientation, wheelMount(c, i) + DVec3{0, kRayHeight, 0});
        const double slope = std::max(dot(bodyUp, contact.normal), 0.25);
        const double distance = dot(origin - contact.point, contact.normal) / slope;
        const double compression = kRayHeight - (distance - c.wheelRadius);
        if (compression < -c.suspensionTravelDown) continue;
        w.contact = true;
        w.compression = compression;
        w.point = origin - bodyUp * distance;
        w.normal = contact.normal;
        work[i].arm = w.point - state_.position;
        w.patchVelocity = state_.velocity + cross(state_.angularVelocity, work[i].arm);
        w.compressionRate = -dot(w.patchVelocity, contact.normal) / slope;
    }

    for (std::size_t i = 0; i < kWheelCount; ++i) {
        WheelState& w = state_.wheels[i];
        const AxleConfig& axle = i < 2 ? c.front : c.rear;
        if (!w.contact) {
            // A hanging wheel drops to its travel limit and transfers no forces.
            w.compression = approach(w.compression, -c.suspensionTravelDown, 1.6 * dt);
            w.load = w.slipLong = w.slipLat = w.slipIntensity = w.friction = w.hydroplaning = 0;
            w.slipVelocity = {};
            continue;
        }
        const double wheelbase = c.front.position - c.rear.position;
        const double staticLoad = c.mass * kGravity / 2 * std::abs(i < 2 ? c.rear.position : c.front.position) / wheelbase;
        const WheelState& other = state_.wheels[i ^ 1u];
        double load = staticLoad + axle.springRate * w.compression + axle.antiRoll * (w.compression - other.compression) +
                      w.compressionRate * (w.compressionRate > 0 ? axle.bumpDamping : axle.reboundDamping);
        const double overTravel = w.compression - c.suspensionTravelUp;
        if (overTravel > 0) load += c.bumpStopRate * overTravel + 6000 * std::max(w.compressionRate, 0.0);
        w.load = std::max(load, 0.0);
        work[i].load = w.load;

        // Contact patch basis: along the rolling direction and to the right.
        const DVec3 heading = rotate(state_.orientation, DVec3{std::sin(w.steer), 0, -std::cos(w.steer)});
        const DVec3 along = normalize(rejectFrom(heading, w.normal));
        const DVec3 side = cross(along, w.normal);
        work[i].forward = along;
        work[i].side = side;
        const double vx = dot(w.patchVelocity, along), vy = dot(w.patchVelocity, side);
        const double slipX = w.spin * c.wheelRadius - vx, slipY = -vy;
        SurfaceConfig grip = contacts_[i].grip;
        w.hydroplaning = hydroplaningAt(w.waterDepth, std::hypot(vx, vy));
        grip.friction *= axle.grip * (1 - w.hydroplaning) * (1 - kWaterGrip.wetTyreLoss * w.tread * (1 - w.wetness));
        grip.peakAngle *= axle.peakAngleScale;

        // Tyre relaxation: at speed the slip reaches its steady value, near zero speed it works as an elastic link.
        const auto relax = [&](double& state, double slip, double relaxation, double peak) {
            state = (state + dt * slip / relaxation) / (1 + dt * std::abs(vx) / relaxation);
            const double limit = std::min(std::max(2.5 * peak, std::abs(slip) / std::max(std::abs(vx), 0.5)), 4.0);
            state = std::clamp(state, -limit, limit);
        };
        relax(w.slipLong, slipX, c.relaxationLong, grip.peakSlip);
        relax(w.slipLat, slipY, c.relaxationLat, grip.peakAngle);

        // Damping of the elastic link at low speed removes the rocking of a standing car.
        const double calm = 1 - smoothstep(0.8, 4.0, std::hypot(vx, vy));
        const double kappa = w.slipLong + calm * 0.030 * slipX / c.relaxationLong;
        const double tangent = w.slipLat + calm * 0.050 * slipY / c.relaxationLat;

        const DVec2 normalized{kappa / grip.peakSlip, tangent / grip.peakAngle};
        const double rho = kromka::length(normalized);
        // In a deep slide the force points strictly against the velocity, not along the normalisation axes.
        const double peakMean = 0.5 * (grip.peakSlip + grip.peakAngle);
        const DVec2 direction = kromka::normalize(lerp(normalized, DVec2{kappa, tangent} / peakMean, smoothstep(2.0, 6.0, rho)));
        const double loadFactor = std::clamp(1 - c.loadSensitivity * (w.load / c.nominalLoad - 1), 0.72, 1.12);
        w.friction = grip.friction * loadFactor;
        const double magnitude = w.friction * w.load * gripCurve(rho, grip.slideRatio);
        const double fx = magnitude * direction.x, fy = magnitude * direction.y * kLateralEllipse;
        work[i].longForce = fx;
        w.slipIntensity = rho;
        w.slipVelocity = along * -slipX + side * vy;

        DVec3 f = w.normal * w.load + along * fx + side * fy;
        // Pushing the water aside costs energy; with one side in a pool the drag also turns the car.
        if (w.waterDepth > 0) {
            const double patchSpeed = std::hypot(vx, vy);
            const double drag = std::min(0.5 * 1000 * kWaterGrip.dragCoefficient * axle.tyreWidth * w.waterDepth * sq(patchSpeed), kWaterGrip.maxDrag);
            if (patchSpeed > 0.5) f -= (along * vx + side * vy) * (drag / patchSpeed);
        }
        force += f;
        torque += cross(work[i].arm, f);
    }

    // Engine and clutch. The clutch torque is solved implicitly: a stiff link stays stable in every gear.
    const EngineConfig& e = c.engine;
    const double rpm = engineRpm();
    limiterCut_ = limiterCut_ ? rpm > e.limiterRpm - 220 : rpm > e.limiterRpm;
    double slipSpeed = 0;
    for (std::size_t i = RearLeft; i < kWheelCount; ++i)
        if (state_.wheels[i].contact)
            slipSpeed = std::max(slipSpeed, std::abs(state_.wheels[i].spin * c.wheelRadius) - std::abs(dot(state_.wheels[i].patchVelocity, work[i].forward)));
    const bool drifting = std::abs(slipAngle()) > 0.16 || state_.handbrake > 0.1;
    const double slipLimit = std::max(drifting ? c.slipSpeedLimitDrift : c.slipSpeedLimit, 0.15 * std::abs(forwardV));
    tractionFactor_ = std::clamp(tractionFactor_ + dt * (slipSpeed < slipLimit ? 5.0 : -8.0 * (slipSpeed / slipLimit - 1) - 1.0), 0.12, 1.0);

    const bool shifting = shiftTimer_ > c.gearbox.engageTime;
    const double throttle = (limiterCut_ || shifting) ? 0.0 : state_.throttle * tractionFactor_;
    const double friction = e.frictionTorque + e.frictionPerRad * state_.engineSpeed;
    const double idleAssist = std::clamp((e.idleRpm - rpm) * 0.9, 0.0, 160.0) * e.torqueScale;
    const double engine = throttle * e.torqueScale * engineTorque(rpm) - (1 - throttle) * friction + idleAssist;

    double engagement = (hold || state_.handbrake > 0.25 || shifting) ? 0.0 : 1.0;
    if (!shifting && shiftTimer_ > 0) engagement *= 1 - shiftTimer_ / c.gearbox.engageTime;
    const double capacity = kClutchCapacity * e.torqueScale * engagement * sq(saturate((rpm - 950) / 2500));
    const double ratio = gearRatio();
    const double shaftSpeed = 0.5 * (state_.wheels[RearLeft].spin + state_.wheels[RearRight].spin) * ratio;
    const double shaftInertia = 2 * c.wheelInertia / (ratio * ratio);
    const double shaftLoad = -(work[RearLeft].longForce + work[RearRight].longForce) * c.wheelRadius / ratio;
    const double freeSlip = (state_.engineSpeed + dt * engine / e.inertia) - (shaftSpeed + dt * shaftLoad / shaftInertia);
    const double clutch = std::clamp(kClutchStiffness * freeSlip / (1 + kClutchStiffness * dt * (1 / e.inertia + 1 / shaftInertia)), -capacity, capacity);
    state_.engineSpeed = std::max(state_.engineSpeed + dt * (engine - clutch) / e.inertia, 0.0);

    // The limited-slip differential splits the torque and pulls up the slower wheel.
    const double axleTorque = clutch * ratio * c.gearbox.efficiency;
    const double lockLimit = c.differentialPreload + c.differentialLock * std::abs(axleTorque);
    const double locking = std::clamp(200.0 * (state_.wheels[RearLeft].spin - state_.wheels[RearRight].spin), -lockLimit, lockLimit);

    // Yaw stability: the predicted slide angle is compared with a limit, the outer front wheel absorbs the excess rotation.
    const double beta = slipAngle();
    const double predicted = beta + stabilityRate_ * c.stabilityHorizon;
    const double excess = std::abs(predicted) - c.stabilityAngle;
    const bool stabilize = !hold && excess > 0 && forwardV > 5 && beta * predicted > 0;
    const std::size_t outer = beta < 0 ? FrontLeft : FrontRight;

    for (std::size_t i = 0; i < kWheelCount; ++i) {
        WheelState& w = state_.wheels[i];
        const bool rear = i >= 2;
        const AxleConfig& axle = rear ? c.rear : c.front;
        double drive = 0;
        if (rear) drive = axleTorque / 2 + (i == RearLeft ? -locking : locking);

        // Anti-lock acts on the pedal only; the handbrake locks the wheel completely.
        const double peak = contacts_[i].grip.peakSlip;
        const double rolling = w.contact ? dot(w.patchVelocity, work[i].forward) : 0;
        const bool nearLock = w.contact && footBrake_ > 0.02 && std::abs(rolling) > 2.5 && w.slipLong * (rolling > 0 ? -1 : 1) > 1.05 * peak;
        w.absFactor = std::clamp(w.absFactor + dt * (nearLock ? -22.0 : 9.0), 0.06, 1.0);

        double resist = footBrake_ * axle.brakeTorque * w.absFactor;
        if (rear) resist += state_.handbrake * c.handbrakeTorque;
        if (stabilize && i == outer) resist += c.stabilityTorque * saturate(excess / radians(14.0));
        if (w.contact) resist += contacts_[i].grip.rollingResistance * w.load * c.wheelRadius;
        else resist += 1.5;

        // The brake is dry friction: it stops the wheel but does not spin it backwards.
        const double free = w.spin + dt * (drive - work[i].longForce * c.wheelRadius) / c.wheelInertia;
        const double grab = dt * resist / c.wheelInertia;
        w.spin = std::abs(free) <= grab ? 0.0 : free - std::copysign(grab, free);
        w.angle += w.spin * dt;
    }

    // Semi-implicit integration of the rigid body with the gyroscopic term.
    const DVec3 localOmega = rotateInverse(state_.orientation, state_.angularVelocity);
    const DVec3 gyro = rotate(state_.orientation, cross(localOmega, localOmega * c.inertia));
    state_.velocity += force * (dt / c.mass);
    state_.angularVelocity += applyInverseInertia(torque - gyro) * dt;
}

void Vehicle::advance(double dt) {
    state_.position += state_.velocity * dt;
    const DVec3& o = state_.angularVelocity;
    const DQuat delta = DQuat{o.x, o.y, o.z, 0} * state_.orientation;
    DQuat& q = state_.orientation;
    q = normalize(DQuat{q.x + 0.5 * dt * delta.x, q.y + 0.5 * dt * delta.y, q.z + 0.5 * dt * delta.z, q.w + 0.5 * dt * delta.w});
}

// ---------------------------------------------------------------- collisions

void Vehicle::collideWalls(const CollisionWorld& world, double dt) {
    if (nearbyWalls_.empty()) return;
    const BodyHull& hull = config_.hull;
    const DVec3 bodyRight = rotate(state_.orientation, DVec3{1, 0, 0});
    const DVec3 bodyBack = rotate(state_.orientation, DVec3{0, 0, 1});
    DVec3 correction;

    const auto resolve = [&](const DVec3& point, const DVec3& normal, double depth, BarrierKind kind) {
        const DVec3 arm = point - state_.position;
        const DVec3 velocity = state_.velocity + cross(state_.angularVelocity, arm);
        const double approachSpeed = dot(velocity, normal);
        // Push-out changes the position only and adds no energy.
        const double push = std::max(depth - 0.008, 0.0) * 0.25;
        const double already = dot(correction, normal);
        if (push > already) correction += normal * (push - already);
        if (approachSpeed >= 0) return;

        const double restitution = approachSpeed < -1.0 ? config_.wallRestitution : 0.0;
        const double impulse = -(1 + restitution) * approachSpeed / impulseDenominator(arm, normal);
        applyImpulse(normal * impulse, arm);

        const DVec3 slide = rejectFrom(state_.velocity + cross(state_.angularVelocity, arm), normal);
        const double slideSpeed = length(slide);
        if (slideSpeed > 1e-4) {
            const DVec3 direction = slide / slideSpeed;
            const double stopping = slideSpeed / impulseDenominator(arm, direction);
            applyImpulse(direction * -std::min(stopping, config_.wallFriction * impulse), arm);
        }
        // Remember one strongest hit per barrier and tick.
        const auto same = std::ranges::find_if(impacts_, [&](const ImpactEvent& i) { return lengthSq(i.point - point) < 1.0; });
        if (same == impacts_.end()) impacts_.push_back({point, normal, slide, -approachSpeed, impulse, kind});
        else {
            same->impulse += impulse;
            if (-approachSpeed > same->normalSpeed) *same = {point, normal, slide, -approachSpeed, same->impulse, kind};
        }
    };

    for (const DVec2& corner : hull.outline) {
        const DVec3 point = state_.position + bodyRight * corner.x + bodyBack * corner.y;
        const DVec2 p{point.x, point.z};
        double depth = 0;
        const WallSegment* deepest = nullptr;
        for (const std::uint32_t index : nearbyWalls_) {
            const WallSegment& wall = world.walls()[index];
            if (point.y < wall.bottom || point.y > wall.top) continue;
            const double d = dot(p - wall.a, wall.normal);
            // A 1.5 m thick region behind the wall catches the body at any reachable speed.
            if (d >= 0 || d < -1.5) continue;
            const DVec2 along = wall.b - wall.a;
            const double t = dot(p - wall.a, along) / dot(along, along);
            if (t < -0.001 || t > 1.001) continue;
            if (-d > depth) {
                depth = -d;
                deepest = &wall;
            }
        }
        if (deepest) resolve(point, {deepest->normal.x, 0, deepest->normal.y}, depth, deepest->kind);
    }

    // A convex wall touches the side between the outline points: check its joints inside the body rectangle.
    // The normal comes from the wall, so a smooth barrier does not snag the car on a joint.
    for (const std::uint32_t index : nearbyWalls_) {
        const WallSegment& wall = world.walls()[index];
        const DVec3 vertex{wall.a.x, state_.position.y, wall.a.y};
        if (vertex.y < wall.bottom || vertex.y > wall.top) continue;
        const DVec3 d = vertex - state_.position, normal{wall.normal.x, 0, wall.normal.y};
        const double x = dot(d, bodyRight), z = dot(d, bodyBack);
        if (std::abs(x) > hull.halfWidth || z < hull.noseZ || z > hull.tailZ) continue;
        // How far to move along the normal until the joint leaves the body rectangle.
        const double nx = -dot(normal, bodyRight), nz = -dot(normal, bodyBack);
        const double exitX = std::abs(nx) > 1e-6 ? ((nx > 0 ? hull.halfWidth : -hull.halfWidth) - x) / nx : 1e9;
        const double exitZ = std::abs(nz) > 1e-6 ? ((nz > 0 ? hull.tailZ : hull.noseZ) - z) / nz : 1e9;
        const double depth = std::min(exitX, exitZ);
        if (depth < 1.2) resolve(vertex, normal, depth, wall.kind);
    }
    const double limit = 2.0 * dt;  // push-out is limited to 2 m/s
    const double size = length(correction);
    state_.position += size > limit ? correction * (limit / size) : correction;
}

void Vehicle::collideGround() {
    for (const BodyContact& contact : bodyContacts_) {
        const DVec3 arm = rotate(state_.orientation, contact.local);
        const double depth = dot(contact.point - (state_.position + arm), contact.normal);
        if (depth <= 0) continue;
        const DVec3 velocity = state_.velocity + cross(state_.angularVelocity, arm);
        const double approachSpeed = dot(velocity, contact.normal);
        state_.position += contact.normal * std::min(depth * 0.1, 0.002);
        if (approachSpeed >= 0) continue;
        const double impulse = -approachSpeed / impulseDenominator(arm, contact.normal);
        applyImpulse(contact.normal * impulse, arm);
        const DVec3 slide = rejectFrom(state_.velocity + cross(state_.angularVelocity, arm), contact.normal);
        const double slideSpeed = length(slide);
        if (slideSpeed < 1e-4) continue;
        const DVec3 direction = slide / slideSpeed;
        applyImpulse(direction * -std::min(slideSpeed / impulseDenominator(arm, direction), 0.35 * impulse), arm);
    }
}

}  // namespace kromka
