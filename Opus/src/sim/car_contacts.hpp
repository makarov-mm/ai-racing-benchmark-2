// Contacts between cars: convex plan outlines, contact points, equal and opposite impulses with friction.
#pragma once

#include <span>
#include <vector>

#include "sim/vehicle.hpp"

namespace kromka {

// Strongest touch of a pair during one tick.
struct CarContact {
    std::size_t a{}, b{};
    DVec3 point, normal;     // normal points from a to b
    DVec3 slide;             // tangential velocity of b against a
    double normalSpeed{};    // closing speed, m/s
    double impulse{};        // N·s over the tick
};

class CarContacts {
public:
    static constexpr double kRestitution = 0.10;   // only for closing speeds above kBounceSpeed
    static constexpr double kBounceSpeed = 1.0;    // m/s
    static constexpr double kFriction = 0.26;
    static constexpr double kSlop = 0.008;         // m of overlap that is left alone
    static constexpr double kPushSpeed = 1.6;      // m/s, separation never injects more
    static constexpr int kIterations = 6;

    // Finds pairs that may touch during this tick.
    void begin(std::span<Vehicle* const> cars);
    bool idle() const { return pairs_.empty(); }
    // Solves all contacts of one inner step together, including the barriers behind the cars.
    void solve(std::span<Vehicle* const> cars, const CollisionWorld& world, double dt);

    std::span<const CarContact> contacts() const { return contacts_; }

    // Overlap depth of two cars in plan, negative when they are apart.
    static double overlap(const Vehicle& a, const Vehicle& b);

private:
    struct Point {
        DVec3 position, armA, armB;
        double depth{}, mass{}, bounce{}, normalImpulse{}, frictionImpulse{};
    };
    struct Manifold {
        std::size_t a{}, b{};
        DVec3 normal, tangent;
        double depth{};
        int count{};
        std::array<Point, 2> points;
    };
    static bool collide(const Vehicle& a, const Vehicle& b, Manifold& out);
    void record(const Manifold& m, std::span<Vehicle* const> cars);

    std::vector<std::pair<std::size_t, std::size_t>> pairs_;
    std::vector<Manifold> manifolds_;
    std::vector<CarContact> contacts_;
};

}  // namespace kromka
