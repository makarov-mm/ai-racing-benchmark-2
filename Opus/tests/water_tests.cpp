// Water on the road: placement of the pools, grip, drag, drying and the behaviour of single wheels.
#include <vector>

#include "checks.hpp"
#include "proving_ground.hpp"

namespace kromka::testing {
namespace {

constexpr double kApproach = 80 / 3.6;

// Flat pad with water given by a function of (distance, lateral position).
CollisionWorld makeWetPad(CollisionWorld::WaterFunction water, double length = 1200, double halfWidth = 60) {
    GroundMesh mesh = makeStrip(length, halfWidth, Surface::Asphalt).ground();
    return CollisionWorld(std::move(mesh), {}, std::move(water));
}

struct Stop {
    double distance{}, yaw{}, slide{}, lateral{};
    bool finite{true};
};

Stop brakeFrom(const CollisionWorld& pad, double speed) {
    Vehicle car = makeVehicle(speed);
    for (int i = 0; i < ticks(0.3); ++i) car.step(pad, {}, false);
    car.mutableState().velocity = car.forward() * speed;
    const DVec3 from = car.state().position;
    Stop stop;
    for (int i = 0; i < ticks(30) && car.forwardSpeed() > 0.05; ++i) {
        car.step(pad, {0, 1, 0, false}, false);
        stop.finite = stop.finite && car.isFinite();
        const DVec3 f = car.forward();
        stop.yaw = std::max(stop.yaw, std::abs(std::atan2(f.x, -f.z)));
        stop.slide = std::max(stop.slide, std::abs(car.slipAngle()));
    }
    stop.distance = length(car.state().position - from);
    stop.lateral = car.state().position.x - from.x;
    return stop;
}

void testPlacement(const Track& track, const WaterField& water) {
    section("Water: placement");
    const auto zones = water.zones();
    std::string list;
    double shallowest = 1, deepest = 0;
    for (const WaterField::Zone& z : zones) {
        list += std::format("{}{:.0f} m ({:.1f} mm)", list.empty() ? "" : ", ", z.deepS, z.deepest * 1000);
        shallowest = std::min(shallowest, z.deepest);
        deepest = std::max(deepest, z.deepest);
    }
    check(zones.size() >= 6, std::format("{} separate wet zones: {}", zones.size(), list));
    check(shallowest >= 0.002 && deepest <= 0.0125, std::format("the deepest points lie between {:.1f} and {:.1f} mm", shallowest * 1000, deepest * 1000));

    // Dry road between the zones, a dry way past the deep pools, nothing on slopes, kerbs and verges.
    double driest = 1e9, wetLength = 0, steepDepth = 0, outside = 0, narrowest = 1e9;
    double lastWet = -1;
    int wrongSlope = 0;
    for (double s = 0; s < track.length(); s += 0.5) {
        const TrackFrame f = track.frame(s);
        double row = 0, run = 0, widest = 0;
        for (double d = -f.halfWidth - 1.5; d <= f.halfWidth + 1.5; d += 0.125) {
            const double depth = water.depth(s, d);
            row = std::max(row, depth);
            if (std::abs(d) > f.halfWidth + 0.2) outside = std::max(outside, depth);
            if (std::abs(d) <= f.halfWidth) {
                run = depth < 0.0005 ? run + 0.125 : 0;
                widest = std::max(widest, run);
            }
        }
        const double slope = std::hypot(f.grade, std::tan(f.bank));
        if (slope > 0.08) steepDepth = std::max(steepDepth, row);
        if (row > WaterField::capacity(slope) + 0.0002) ++wrongSlope;
        if (row > 0.005) narrowest = std::min(narrowest, widest);
        if (row > 0.0005) {
            if (lastWet >= 0 && s - lastWet > 5) driest = std::min(driest, s - lastWet);
            lastWet = s;
            wetLength += 0.5;
        }
    }
    check(driest > 40 && wetLength < 0.12 * track.length(), std::format("at least {:.0f} m of dry road between the zones, {:.1f} % of the lap has standing water", driest, 100 * wetLength / track.length()));
    check(narrowest > 2.4, std::format("a dry way of {:.1f} m or more leads past every deep pool", narrowest));
    check(outside == 0 && steepDepth == 0 && wrongSlope == 0, "no standing water on verges or steep slopes");
    const WaterField again(track);
    bool same = true;
    for (double s = 700; s < 900; s += 0.37) same = same && again.depth(s, s * 0.01 - 8) == water.depth(s, s * 0.01 - 8);
    check(same, "the field is reproducible");
}

void testStopping() {
    section("Water: stopping from 80 km/h under equal conditions");
    const Stop dry = brakeFrom(makeWetPad([](double, double) { return WaterSample{}; }), kApproach);
    const Stop damp = brakeFrom(makeWetPad([](double, double) { return WaterSample{0, 1}; }), kApproach);
    const Stop film = brakeFrom(makeWetPad([](double, double) { return WaterSample{0.0015, 1}; }), kApproach);
    const Stop pool = brakeFrom(makeWetPad([](double, double) { return WaterSample{0.008, 1}; }), kApproach);
    check(dry.distance * 1.05 < damp.distance && damp.distance * 1.05 < film.distance && film.distance * 1.03 < pool.distance,
          std::format("dry {:.1f} m, damp {:.1f} m, film of 1.5 mm {:.1f} m, pool of 8 mm {:.1f} m", dry.distance, damp.distance, film.distance, pool.distance));
    check(pool.distance < 3 * dry.distance, "even the pool leaves enough grip to stop");

    // Grip changes smoothly with depth and speed.
    double jump = 0, rise = 0;
    for (double v = 2; v < 60; v += 2)
        for (double h = 0; h < 0.013; h += 0.0001) {
            const double a = Vehicle::waterGrip(h, v), b = Vehicle::waterGrip(h + 0.0001, v), c = Vehicle::waterGrip(h, v + 0.5);
            jump = std::max({jump, a - b, a - c});
            rise = std::max({rise, b - a, c - a});
        }
    check(jump < 0.06 && rise < 1e-9, std::format("grip never jumps: at most {:.3f} per 0.1 mm or 0.5 m/s, and never grows with either", jump));
    check(Vehicle::waterGrip(0.008, 40) < 0.62 * Vehicle::waterGrip(0.008, 10) && Vehicle::waterGrip(0.012, 60) > 0.2,
          std::format("hydroplaning is partial: 8 mm keep {:.2f} at 36 km/h, {:.2f} at 144 km/h", Vehicle::waterGrip(0.008, 10), Vehicle::waterGrip(0.008, 40)));
}

void testSplit() {
    section("Water: one side of the car");
    const auto leftSide = [](double, double lateral) { return lateral < 0 ? WaterSample{0.008, 1} : WaterSample{}; };
    const Stop split = brakeFrom(makeWetPad(leftSide), kApproach);
    check(split.finite && split.yaw > radians(1.0) && split.slide < radians(25.0),
          std::format("braking with the left wheels in water: the car turns {:.1f}° towards the dry side, slide {:.1f}°", degrees(split.yaw), degrees(split.slide)));

    // Coasting through a pool with the right wheels only: the drag turns the car to the right.
    Vehicle car = makeVehicle(35);
    const CollisionWorld pad = makeWetPad([](double s, double lateral) { return s > 20 && s < 45 && lateral > 0 ? WaterSample{0.010, 1} : WaterSample{}; });
    double before = car.forwardSpeed(), yawRate = 0;
    for (int i = 0; i < ticks(1.6); ++i) {
        car.step(pad, {}, false);
        yawRate = std::max(yawRate, -car.state().angularVelocity.y);
    }
    Vehicle reference = makeVehicle(35);
    const CollisionWorld dryPad = makeWetPad([](double, double) { return WaterSample{}; });
    for (int i = 0; i < ticks(1.6); ++i) reference.step(dryPad, {}, false);
    check(yawRate > 0.01 && yawRate < 0.4 && car.state().position.x > 0, std::format("crossing a pool on the right: yaw rate up to {:.3f} rad/s, {:.2f} m to the right", yawRate, car.state().position.x));
    check(car.forwardSpeed() < reference.forwardSpeed() - 0.2 && car.forwardSpeed() > 0.85 * before,
          std::format("limited drag: {:.1f} m/s left of {:.1f} m/s, {:.1f} m/s on a dry road", car.forwardSpeed(), before, reference.forwardSpeed()));
}

void testWheels() {
    section("Water: single wheels");
    // An edge across the lateral direction: exactly one front wheel crosses it first.
    const CollisionWorld edge = makeWetPad([](double s, double lateral) {
        const double inside = s - 40 - 10 * lateral;
        return inside > 0 ? WaterSample{0.006 * smoothstep(0.0, 0.5, inside), 1} : WaterSample{};
    });
    Vehicle car = makeVehicle(20);
    bool single = false, finite = true;
    double step = 0;
    std::array<double, kWheelCount> previous{};
    for (int i = 0; i < ticks(4); ++i) {
        car.step(edge, {0.2, 0, 0, false}, false);
        finite = finite && car.isFinite();
        int wet = 0;
        for (std::size_t w = 0; w < kWheelCount; ++w) {
            const WheelState& wheel = car.state().wheels[w];
            wet += wheel.waterDepth > 0.0005;
            if (i > 0 && wheel.contact) step = std::max(step, std::abs(wheel.friction - previous[w]));
            previous[w] = wheel.friction;
        }
        single = single || wet == 1;
    }
    check(single && finite, "a single wheel enters the water first, all forces stay finite");
    check(step < 0.45, std::format("friction of a wheel changes by {:.2f} per tick at most while crossing the edge at 72 km/h", step));

    // Backwards through a pool, then standing in it.
    const CollisionWorld pool = makeWetPad([](double, double) { return WaterSample{0.010, 1}; });
    Vehicle reversing = makeVehicle(0);
    for (int i = 0; i < ticks(6); ++i) reversing.step(pool, {0, 1, 0, false}, false);
    check(reversing.forwardSpeed() < -4 && reversing.isFinite() && reversing.state().wheels[0].waterDepth > 0.009, std::format("reversing through 10 mm of water: {:.1f} m/s", reversing.forwardSpeed()));
    Vehicle standing = makeVehicle(0);
    for (int i = 0; i < ticks(3); ++i) standing.step(pool, {}, false);
    check(length(standing.state().velocity) < 0.01 && standing.state().wheels[0].hydroplaning == 0, "a car standing in a pool stays where it is and has full wet grip");

    // Airborne wheels do not touch the water.
    Vehicle flying = makeVehicle(30);
    flying.shift({0, 1.2, 0});
    flying.step(pool, {}, false);
    bool airborne = true;
    for (const WheelState& w : flying.state().wheels) airborne = airborne && !w.contact && w.waterDepth == 0 && w.hydroplaning == 0;
    check(airborne, "wheels in the air have no water contact");

    // Leaving the water: the tread dries and the dry grip returns.
    const CollisionWorld exit = makeWetPad([](double s, double) { return s < 40 ? WaterSample{0.006, 1} : WaterSample{}; });
    Vehicle leaving = makeVehicle(20);
    double soaked = 0, frictionWet = 0, atHalf = -1, atDry = -1;
    for (int i = 0; i < ticks(12); ++i) {
        leaving.step(exit, {0.25, 0, 0, false}, false);
        const WheelState& w = leaving.state().wheels[0];
        const double s = -leaving.state().position.z;
        if (s < 38) soaked = std::max(soaked, w.tread), frictionWet = w.friction;
        if (s > 44 && atHalf < 0 && w.tread < 0.5) atHalf = s - 40;
        if (s > 44 && atDry < 0 && w.tread < 0.05) atDry = s - 40;
    }
    check(soaked > 0.95 && atHalf > 5 && atHalf < 30 && atDry > 25 && atDry < 90, std::format("the tread is half dry after {:.0f} m and dry after {:.0f} m", atHalf, atDry));
    Vehicle neverWet = makeVehicle(20);
    const CollisionWorld dry = makeWetPad([](double, double) { return WaterSample{}; });
    for (int i = 0; i < ticks(12); ++i) neverWet.step(dry, {0.25, 0, 0, false}, false);
    const double recovered = leaving.state().wheels[0].friction, reference = neverWet.state().wheels[0].friction;
    check(frictionWet < 0.8 * reference && std::abs(recovered - reference) < 0.01 * reference, std::format("friction {:.2f} in the water, {:.3f} afterwards, {:.3f} on a car that stayed dry", frictionWet, recovered, reference));
}

}  // namespace

void testWater(const Track& track, const CollisionWorld& world) {
    testPlacement(track, *world.water());
    testStopping();
    testSplit();
    testWheels();
}

}  // namespace kromka::testing
