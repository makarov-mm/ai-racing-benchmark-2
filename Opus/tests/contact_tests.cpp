// Contacts between cars: impulses, friction, barriers behind them, no tunnelling.
#include <vector>

#include "checks.hpp"
#include "proving_ground.hpp"
#include "sim/car_contacts.hpp"

namespace kromka::testing {
namespace {

struct Scene {
    CollisionWorld world;
    std::vector<Vehicle> cars;
    CarContacts contacts;
    double deepest{}, hardest{};
    bool finite{true}, touched{};

    void add(CarId id, DVec3 position, double yaw, double speed) {
        Vehicle car(carInfo(id).config);
        car.placeAt(position, {-std::sin(yaw), 0, -std::cos(yaw)}, {0, 1, 0}, speed);
        cars.push_back(car);
    }
    void step(const std::vector<Controls>& controls) {
        std::vector<Vehicle*> list;
        for (Vehicle& c : cars) list.push_back(&c);
        contacts.begin(list);
        for (std::size_t i = 0; i < cars.size(); ++i) cars[i].beginTick(world, i < controls.size() ? controls[i] : Controls{}, false);
        for (int k = 0; k < kSubsteps; ++k) {
            for (Vehicle& c : cars) c.applyForces(kPhysicsStep / kSubsteps);
            contacts.solve(list, world, kPhysicsStep / kSubsteps);
            for (Vehicle& c : cars) c.advance(kPhysicsStep / kSubsteps);
        }
        for (Vehicle& c : cars) c.endTick(), finite = finite && c.isFinite();
        for (const CarContact& c : contacts.contacts()) touched = true, hardest = std::max(hardest, c.normalSpeed);
        for (std::size_t i = 0; i < cars.size(); ++i)
            for (std::size_t k = i + 1; k < cars.size(); ++k) deepest = std::max(deepest, CarContacts::overlap(cars[i], cars[k]));
    }
    DVec3 momentum() const {
        DVec3 sum;
        for (const Vehicle& c : cars) sum += c.state().velocity * c.config().mass;
        return sum;
    }
    double energy() const {
        double sum = 0;
        for (const Vehicle& c : cars) {
            const DVec3 o = rotateInverse(c.state().orientation, c.state().angularVelocity);
            sum += 0.5 * c.config().mass * lengthSq(c.state().velocity) + 0.5 * dot(o * c.config().inertia, o);
        }
        return sum;
    }
};

Scene pad(std::vector<WallSegment> walls = {}) { return {makeStrip(1200, 100, Surface::Asphalt, 0, std::move(walls)), {}, {}}; }

void testShapes() {
    section("Cars: shapes and limits");
    std::string sizes;
    bool convex = true, inside = true;
    double worst = 0;
    for (std::size_t i = 0; i < kCarCount; ++i) {
        const VehicleConfig& c = kCars[i].config;
        const BodyHull& h = c.hull;
        sizes += std::format("{}{} {:.2f} x {:.2f} m, wheelbase {:.2f}", i ? "; " : "", kCars[i].name, h.tailZ - h.noseZ, 2 * h.halfWidth, c.front.position - c.rear.position);
        for (const AxleConfig* a : {&c.front, &c.rear}) inside = inside && a->halfTrack + a->tyreWidth / 2 < h.halfWidth + 0.02 && -a->position > h.noseZ && -a->position < h.tailZ;
        for (const DVec2& p : h.outline) convex = convex && std::abs(p.x) <= h.halfWidth + 1e-9 && p.y >= h.noseZ - 1e-9 && p.y <= h.tailZ + 1e-9;
        // Same power, brakes and tyres per kilogram.
        const VehicleConfig& reference = kVehicle;
        worst = std::max({worst, std::abs(c.engine.torqueScale / c.mass * reference.mass - 1), std::abs(c.front.brakeTorque / c.mass / (reference.front.brakeTorque / reference.mass) - 1),
                          std::abs(c.front.grip - reference.front.grip), std::abs(c.rear.grip - reference.rear.grip)});
    }
    check(convex && inside, "wheels lie inside the collision outline: " + sizes);
    check(worst < 1e-9, "power, brakes and tyre grip per kilogram are equal for all cars");
}

void testImpulses() {
    section("Contacts between cars");
    // Impulse exchange without tyres: the cars slide in the air for a moment.
    {
        Scene s = pad();
        s.add(CarId::Merrow, {0, 3, 0}, 0, 0);
        s.add(CarId::Iskra, {1.2, 3, -4.6}, 0.35, 0);
        s.cars[0].mutableState().velocity = {0.6, 0, -9};
        s.cars[1].mutableState().velocity = {-0.4, 0, 3};
        const DVec3 before = s.momentum();
        const double energy = s.energy();
        double spin = 0;
        for (int i = 0; i < ticks(0.25); ++i) {
            s.step({});
            spin = std::max(spin, std::abs(s.cars[0].state().angularVelocity.y));
        }
        const DVec3 change = s.momentum() - before;
        check(s.touched && std::hypot(change.x, change.z) < 0.012 * length(before), std::format("equal and opposite impulses: horizontal momentum changes by {:.2f} %", 100 * std::hypot(change.x, change.z) / length(before)));
        check(s.energy() < energy * 1.02 + 4000 && spin > 0.05, std::format("off-centre contact gives a yaw rate of {:.2f} rad/s and adds no energy", spin));
    }
    // Glancing touch side by side.
    {
        Scene s = pad();
        s.add(CarId::Merrow, {-1.05, 0, 0}, -radians(3.0), 40);
        s.add(CarId::Volna, {1.05, 0, 0.8}, radians(1.0), 40);
        for (int i = 0; i < ticks(1.5); ++i) s.step({{0.3, 0, 0, false}, {0.3, 0, 0, false}});
        check(s.touched && s.finite && s.deepest < 0.06 && s.cars[0].forwardSpeed() > 35 && s.cars[1].forwardSpeed() > 35 && std::abs(s.cars[0].slipAngle()) < radians(12.0),
              std::format("glancing touch at 144 km/h: overlap {:.0f} mm, both keep {:.0f} and {:.0f} km/h", s.deepest * 1000, s.cars[0].forwardSpeed() * 3.6, s.cars[1].forwardSpeed() * 3.6));
    }
    // Rear-end contact under braking.
    {
        Scene s = pad();
        s.add(CarId::Sosna, {0.2, 0, -9}, 0, 30);
        s.add(CarId::Merrow, {0, 0, 0}, 0, 33);
        for (int i = 0; i < ticks(4); ++i) s.step({{0, 1, 0, false}, {0, i > ticks(0.3) ? 0.9 : 0.0, 0, false}});
        const double gap = s.cars[1].state().position.z - s.cars[0].state().position.z;
        check(s.touched && s.finite && s.deepest < 0.10 && gap > 4.2 && s.hardest < 8,
              std::format("rear-end contact under braking: closing {:.1f} m/s, overlap {:.0f} mm, the order is kept", s.hardest, s.deepest * 1000));
    }
    // Head-on at the highest closing speed: no tunnelling.
    {
        Scene s = pad();
        s.add(CarId::Volna, {0.3, 0, 30}, 0, 65);
        s.add(CarId::Iskra, {0, 0, -30}, kPi<double>, 65);
        for (int i = 0; i < ticks(1.5); ++i) s.step({});
        const double order = s.cars[0].state().position.z - s.cars[1].state().position.z;
        check(s.touched && s.finite && order > 3.5 && s.deepest < 0.5, std::format("head-on with a closing speed of 468 km/h: no tunnelling, overlap up to {:.2f} m", s.deepest));
    }
}

void testSqueeze() {
    // A car squeezed between another one and a wall.
    std::vector<WallSegment> walls;
    for (int i = 0; i < 300; ++i) walls.push_back({{3, 50.0 - 2 * i}, {3, 48.0 - 2 * i}, {-1, 0}, -1, 4, BarrierKind::Guardrail});
    Scene s = pad(walls);
    s.add(CarId::Iskra, {1.9, 0, 0}, 0, 30);
    s.add(CarId::Merrow, {-0.2, 0, 0.5}, -radians(4.0), 30);
    double through = -1;
    for (int i = 0; i < ticks(3); ++i) {
        s.step({{0.3, 0, 0, false}, {0.4, 0, 0.5, false}});
        for (const Vehicle& c : s.cars)
            for (const DVec2& p : c.config().hull.outline) through = std::max(through, (c.state().position + rotate(c.state().orientation, DVec3{p.x, 0, p.y})).x - 3);
    }
    check(s.touched && s.finite && through < 0.12 && s.deepest < 0.12, std::format("squeezed against a wall at 108 km/h: {:.0f} mm into the wall, {:.0f} mm into each other", std::max(through, 0.0) * 1000, s.deepest * 1000));
}

void testPileup() {
    Scene s = pad();
    s.add(CarId::Iskra, {0, 0, -40}, radians(80.0), 0);
    s.add(CarId::Sosna, {0.6, 0, -18}, 0, 28);
    s.add(CarId::Volna, {-0.7, 0, -8}, 0.05, 33);
    s.add(CarId::Merrow, {0.3, 0, 4}, -0.04, 36);
    constexpr Controls parked{0, 0, 0, true};
    const double before = s.energy();
    double peak = 0;
    for (int i = 0; i < ticks(5); ++i) {
        // The pedal is released near standstill, otherwise it would engage reverse.
        std::vector<Controls> controls(4, parked);
        for (std::size_t k = 1; k < 4; ++k)
            if (s.cars[k].forwardSpeed() > 1.5) controls[k] = {0, 1, 0, false};
        s.step(controls);
        for (const Vehicle& c : s.cars) peak = std::max(peak, length(c.state().velocity));
    }
    double shake = 0;
    for (int i = 0; i < ticks(1); ++i) {
        s.step(std::vector<Controls>(4, parked));
        for (const Vehicle& c : s.cars) shake = std::max(shake, std::hypot(c.state().velocity.x, c.state().velocity.z));
    }
    double overlap = 0;
    for (std::size_t i = 0; i < s.cars.size(); ++i)
        for (std::size_t k = i + 1; k < s.cars.size(); ++k) overlap = std::max(overlap, CarContacts::overlap(s.cars[i], s.cars[k]));
    check(s.touched && s.finite && peak < 37 && s.energy() < before, std::format("four-car pile-up: closing up to {:.1f} m/s, nobody gets faster than before", s.hardest));
    check(overlap < 0.03 && shake < 1.2, std::format("the wreck comes to rest: overlap {:.0f} mm, residual speed {:.2f} m/s", std::max(overlap, 0.0) * 1000, shake));
}

}  // namespace

void testCarContacts(const Track&, const CollisionWorld&) {
    testShapes();
    testImpulses();
    testSqueeze();
    testPileup();
}

}  // namespace kromka::testing
