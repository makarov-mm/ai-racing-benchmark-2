// Car-to-car contacts: oriented body boxes, one contact point per pair, impulses with friction
// and low restitution applied equally and oppositely (including the yaw torque), split
// penetration correction and a swept test so that fast closing cars cannot pass through
// each other inside one physics step.
#pragma once
#include "vehicle.h"

namespace hr {

struct ContactEvent {
    int a = 0, b = 0;          // indices of the two cars
    Vec3 pos, normal;          // world contact point, normal pointing from a to b
    float impulse = 0.0f;      // normal impulse, N s
    float closingSpeed = 0.0f; // normal approach speed before the impulse, m/s
    float depth = 0.0f;        // penetration found, m
    bool swept = false;        // found by the swept test (would have tunnelled)
};

// Oriented rectangle of a car body in the horizontal plane.
struct CarBox {
    Vec2 c, fwd, side;         // centre and unit axes (x, z)
    float hx = 2.2f, hz = 0.95f, y = 0.0f;
};
CarBox carBox(const Vehicle& v);
CarBox carBoxAt(const Vehicle& v, Vec3 cgPos);
// Overlap test. Returns true when the boxes intersect; 'normal' points from a to b, 'depth' is
// the smallest translation that separates them, 'point' a representative contact point.
bool boxOverlap(const CarBox& a, const CarBox& b, Vec2& normal, float& depth, Vec2& point);

// Resolves all pairs for one step of 'dt'. prevPos[i] is the centre-of-mass position of car i
// before this step. Returns the number of events written (at most maxEvents, strongest kept).
int solveCarContacts(Vehicle* const* cars, int count, const Vec3* prevPos, float dt, ContactEvent* events, int maxEvents);

}  // namespace hr
