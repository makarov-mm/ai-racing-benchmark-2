#include "sim/car_contacts.hpp"

namespace kromka {
namespace {

// Plan outline in world (x, z) coordinates, counter-clockwise, without collinear points.
struct Outline {
    std::array<DVec2, 14> points{};
    std::array<DVec2, 14> normals{};
    std::size_t count{};
    double low{}, high{};  // height range
};

Outline outlineOf(const Vehicle& car) {
    const VehicleState& s = car.state();
    const BodyHull& hull = car.config().hull;
    const DVec3 right = rotate(s.orientation, DVec3{1, 0, 0}), back = rotate(s.orientation, DVec3{0, 0, 1});
    const auto place = [&](const DVec2& p) { return DVec2{s.position.x + right.x * p.x + back.x * p.y, s.position.z + right.z * p.x + back.z * p.y}; };
    Outline o;
    const auto add = [&](const DVec2& p) {
        if (o.count >= 2) {
            const DVec2 &a = o.points[o.count - 2], &b = o.points[o.count - 1];
            if (std::abs(cross(b - a, p - b)) < 1e-9) --o.count;  // the point continues the previous edge
        }
        o.points[o.count++] = p;
    };
    for (std::size_t i = 0; i < hull.outline.size(); i += 2) add(place(hull.outline[i + 1]));     // right side, nose to tail
    for (std::size_t i = hull.outline.size(); i > 0; i -= 2) add(place(hull.outline[i - 2]));     // left side, tail to nose
    const DVec2 center{s.position.x, s.position.z};
    for (std::size_t i = 0; i < o.count; ++i) {
        const DVec2 e = o.points[(i + 1) % o.count] - o.points[i];
        DVec2 n = normalize(DVec2{e.y, -e.x});
        if (dot(n, o.points[i] - center) < 0) n = n * -1.0;
        o.normals[i] = n;
    }
    o.low = s.position.y + hull.bottom;
    o.high = s.position.y + hull.top;
    return o;
}

struct Axis {
    double separation{-1e9};
    std::size_t edge{};
};

// Largest gap between the faces of a and the points of b.
Axis bestAxis(const Outline& a, const Outline& b) {
    Axis best;
    for (std::size_t i = 0; i < a.count; ++i) {
        double nearest = 1e9;
        for (std::size_t k = 0; k < b.count; ++k) nearest = std::min(nearest, dot(b.points[k] - a.points[i], a.normals[i]));
        if (nearest > best.separation) best = {nearest, i};
    }
    return best;
}

constexpr DVec3 flat(const DVec2& v) { return {v.x, 0, v.y}; }

}  // namespace

double CarContacts::overlap(const Vehicle& a, const Vehicle& b) {
    const Outline oa = outlineOf(a), ob = outlineOf(b);
    const double vertical = std::max(oa.low - ob.high, ob.low - oa.high);
    return -std::max({bestAxis(oa, ob).separation, bestAxis(ob, oa).separation, vertical});
}

bool CarContacts::collide(const Vehicle& a, const Vehicle& b, Manifold& out) {
    const Outline oa = outlineOf(a), ob = outlineOf(b);
    if (oa.low > ob.high || ob.low > oa.high) return false;  // another level of the road
    const Axis fromA = bestAxis(oa, ob);
    if (fromA.separation > 0) return false;
    const Axis fromB = bestAxis(ob, oa);
    if (fromB.separation > 0) return false;

    // The face with the least overlap is the reference; the other outline gives the contact points.
    const bool useA = fromA.separation >= fromB.separation - 0.002;
    const Outline &ref = useA ? oa : ob, &other = useA ? ob : oa;
    const std::size_t edge = useA ? fromA.edge : fromB.edge;
    const DVec2 n = ref.normals[edge], p0 = ref.points[edge], p1 = ref.points[(edge + 1) % ref.count];
    const DVec2 t = normalize(p1 - p0);
    const double t0 = dot(p0, t), t1 = dot(p1, t);

    std::size_t incident = 0;
    for (std::size_t i = 1; i < other.count; ++i)
        if (dot(other.normals[i], n) < dot(other.normals[incident], n)) incident = i;
    DVec2 q0 = other.points[incident], q1 = other.points[(incident + 1) % other.count];

    // Clip the incident edge to the span of the reference face.
    const auto clip = [&](DVec2& from, const DVec2& to, double limit, double sign) {
        const double a0 = (dot(from, t) - limit) * sign, a1 = (dot(to, t) - limit) * sign;
        if (a0 < 0 && a1 > a0) from = lerp(from, to, std::min(a0 / (a0 - a1), 1.0));
    };
    clip(q0, q1, t0, 1), clip(q1, q0, t0, 1), clip(q0, q1, t1, -1), clip(q1, q0, t1, -1);

    out.count = 0;
    out.depth = -(useA ? fromA.separation : fromB.separation);
    out.normal = flat(useA ? n : n * -1.0);
    const double height = 0.5 * (a.state().position.y + b.state().position.y);
    const auto add = [&](const DVec2& q, bool clipped) {
        const double depth = dot(p0 - q, n), along = dot(q, t);
        if (depth <= 0 || (clipped && (along < t0 - 0.01 || along > t1 + 0.01))) return;
        Point p;
        p.position = {q.x + n.x * depth * 0.5, height, q.y + n.y * depth * 0.5};
        p.depth = depth;
        out.points[std::size_t(out.count++)] = p;
    };
    add(q0, true);
    if (dot(q1 - q0, q1 - q0) > 0.04) add(q1, true);
    if (out.count == 0) {
        // Corner against corner: use the deepest point of the other outline.
        std::size_t deepest = 0;
        for (std::size_t i = 1; i < other.count; ++i)
            if (dot(other.points[i], n) < dot(other.points[deepest], n)) deepest = i;
        add(other.points[deepest], false);
    }
    return out.count > 0;
}

void CarContacts::begin(std::span<Vehicle* const> cars) {
    pairs_.clear();
    contacts_.clear();
    for (std::size_t i = 0; i < cars.size(); ++i)
        for (std::size_t k = i + 1; k < cars.size(); ++k) {
            const DVec3 d = cars[k]->state().position - cars[i]->state().position, v = cars[k]->state().velocity - cars[i]->state().velocity;
            // Two body lengths plus the distance that both can close during a tick.
            const double reach = 5.4 + length(v) * kPhysicsStep;
            if (d.x * d.x + d.z * d.z < reach * reach && std::abs(d.y) < 3) pairs_.push_back({i, k});
        }
}

void CarContacts::solve(std::span<Vehicle* const> cars, const CollisionWorld& world, double dt) {
    manifolds_.clear();
    for (const auto& [i, k] : pairs_) {
        Manifold m;
        m.a = i, m.b = k;
        if (collide(*cars[i], *cars[k], m)) manifolds_.push_back(m);
    }
    if (manifolds_.empty()) {
        for (Vehicle* car : cars) car->solveObstacles(world, dt);
        return;
    }

    const auto pointVelocity = [](const Vehicle& car, const DVec3& arm) { return car.state().velocity + cross(car.state().angularVelocity, arm); };
    for (Manifold& m : manifolds_) {
        Vehicle &a = *cars[m.a], &b = *cars[m.b];
        m.tangent = cross(DVec3{0, 1, 0}, m.normal);
        for (int i = 0; i < m.count; ++i) {
            Point& p = m.points[std::size_t(i)];
            p.armA = p.position - a.state().position;
            p.armB = p.position - b.state().position;
            p.mass = a.impulseDenominator(p.armA, m.normal) + b.impulseDenominator(p.armB, m.normal);
            const double closing = -dot(pointVelocity(b, p.armB) - pointVelocity(a, p.armA), m.normal);
            p.bounce = closing > kBounceSpeed ? kRestitution * closing : 0.0;
        }
    }
    // Barriers take part in every round, so a car squeezed against a wall does not get pushed through it.
    for (int round = 0; round < 2; ++round) {
        for (int iteration = 0; iteration < kIterations; ++iteration) {
            for (Manifold& m : manifolds_) {
                Vehicle &a = *cars[m.a], &b = *cars[m.b];
                for (int i = 0; i < m.count; ++i) {
                    Point& p = m.points[std::size_t(i)];
                    const DVec3 relative = pointVelocity(b, p.armB) - pointVelocity(a, p.armA);
                    const double wanted = p.normalImpulse + (p.bounce - dot(relative, m.normal)) / p.mass;
                    const double normal = std::max(wanted, 0.0);
                    const DVec3 push = m.normal * (normal - p.normalImpulse);
                    p.normalImpulse = normal;
                    a.applyImpulse(-push, p.armA);
                    b.applyImpulse(push, p.armB);

                    const DVec3 after = pointVelocity(b, p.armB) - pointVelocity(a, p.armA);
                    const double tangentMass = a.impulseDenominator(p.armA, m.tangent) + b.impulseDenominator(p.armB, m.tangent);
                    const double limit = kFriction * p.normalImpulse;
                    const double friction = std::clamp(p.frictionImpulse - dot(after, m.tangent) / tangentMass, -limit, limit);
                    const DVec3 drag = m.tangent * (friction - p.frictionImpulse);
                    p.frictionImpulse = friction;
                    a.applyImpulse(-drag, p.armA);
                    b.applyImpulse(drag, p.armB);
                }
            }
        }
        for (Vehicle* car : cars) car->solveObstacles(world, dt);
    }
    for (const Manifold& m : manifolds_) {
        Vehicle &a = *cars[m.a], &b = *cars[m.b];
        const double push = std::min(0.2 * std::max(m.depth - kSlop, 0.0), kPushSpeed * dt);
        const double total = a.config().mass + b.config().mass;
        a.shift(m.normal * (-push * b.config().mass / total));
        b.shift(m.normal * (push * a.config().mass / total));
        record(m, cars);
    }
}

void CarContacts::record(const Manifold& m, std::span<Vehicle* const> cars) {
    double impulse = 0;
    const Point* strongest = &m.points[0];
    for (int i = 0; i < m.count; ++i) {
        impulse += m.points[std::size_t(i)].normalImpulse;
        if (m.points[std::size_t(i)].normalImpulse > strongest->normalImpulse) strongest = &m.points[std::size_t(i)];
    }
    const auto same = std::ranges::find_if(contacts_, [&](const CarContact& c) { return c.a == m.a && c.b == m.b; });
    const auto velocity = [&](std::size_t car, const DVec3& arm) { return cars[car]->state().velocity + cross(cars[car]->state().angularVelocity, arm); };
    const DVec3 slide = rejectFrom(velocity(m.b, strongest->armB) - velocity(m.a, strongest->armA), m.normal);
    const double speed = strongest->normalImpulse * strongest->mass / (1 + kRestitution);
    if (same == contacts_.end()) {
        contacts_.push_back({m.a, m.b, strongest->position, m.normal, slide, speed, impulse});
        return;
    }
    same->impulse += impulse;
    if (speed > same->normalSpeed) *same = {m.a, m.b, strongest->position, m.normal, slide, speed, same->impulse};
}

}  // namespace kromka
