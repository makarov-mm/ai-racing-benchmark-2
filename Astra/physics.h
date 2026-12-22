#pragma once

#include "track.h"

namespace astra {

// SI units. Local axes +X right, +Y up, +Z forwards. Car.p is the mass centre.
// The car model uses the road under that centre as its origin at static ride height.
namespace tune {
inline constexpr float mass = 1450.f, gravity = 9.81f;
inline constexpr float rollInertia = 580.f, pitchInertia = 2220.f, yawInertia = 2520.f;
inline constexpr float halfTrack = .805f, halfBase = 1.325f, radius = .34f, ride = .47f;
inline constexpr float droop = .10f, bump = .085f, spring = 39600.f, damper = 4250.f;
inline constexpr float wheelInertia = 1.75f, maxSteer = .44f;
inline constexpr float drive = 4.1f, efficiency = .91f, idle = 920.f, limit = 7300.f;
// Indices: reverse, first, ..., sixth. Torque samples from 0 to 8,000 rpm each 1,000 rpm.
inline constexpr float ratios[] = {-4.15f, 3.45f, 2.26f, 1.64f, 1.29f, 1.04f, .91f};
inline constexpr float torque[] = {200, 300, 328, 358, 380, 377, 351, 307, 220};
inline constexpr float brakes = 5570.f, balance = .665f, drag = .435f;
// Front/rear cornering balance and rear slip control at high lateral demand.
inline constexpr float rearGrip = 1.06f, tractionCut = .57f;
struct Tyre { float longitudinal, lateral, rolling, peakRatio, peakAngle; };
// In Surface enum order. Angles are in radians, ratios dimensionless.
inline constexpr Tyre tyres[] = {
    {1.09f, 1.11f, .014f, .12f, .107f}, // dry
    { .77f,  .75f, .017f, .14f, .120f}, // wet
    { .57f,  .53f, .069f, .20f, .175f}, // gravel
    { .41f,  .39f, .085f, .23f, .190f}, // grass
    { .86f,  .84f, .028f, .13f, .115f}  // curb
};
// Depth in mm, speed in m/s, residual tread water from 0 to 1.
Tyre grip(float mm, float speed, float wetness=0);
}

// Vehicle dimensions in metres around the same local origin as the meshes.
// Both contact solvers and the front wheel steering geometry use this table.
struct Body { float halfTrack, halfBase, halfWidth, halfLength, tyreWidth; };
inline constexpr Body bodies[] = {
    {tune::halfTrack, tune::halfBase, .975f, 2.300f, .255f},
    {.850f, 1.360f, 1.010f, 2.190f, .255f},
    {.805f, 1.405f,  .961f, 2.365f, .255f},
    {.770f, 1.270f,  .910f, 2.005f, .255f}
};

inline constexpr double tickSeconds = 1.0 / 120.0;
struct Clock120 {
    double remainder = 0;
    int lost = 0;
    int advance(double seconds);
    float alpha() const { return float(remainder / tickSeconds); }
};

struct Input {
    bool gas{}, brake{}, left{}, right{}, hand{};
    bool analog{};
    float throttle{}, pedal{}, steering{}; // W, S pressures [0,1] and target angle in radians
};

struct Wheel {
    Vec3 p{}, n{0,1,0};       // road contact in world space
    Surface surface{};
    bool contact{};
    float load{}, travel{}, slip{}, angle{}, spin{}, omega{}, steer{};
    float travelRate{}, speed{};
    float water{}, wetness{}; // depth under contact (mm), then film carried by tread [0,1]
};

struct Car {
    Vec3 p{}, v{}, w{};       // angular velocity is also in world space
    Quat q{};
    Wheel wheels[4]{};        // FL, FR, RL, RR
    float rpm = tune::idle, steer{}, impact{};
    Vec3 hit{};
    int gear = 1;
    bool braking{};
    float shiftTime{}, reverseHold{}, throttle{};
    int model{};

    const Body& body() const { return bodies[model]; }
    Vec3 forward() const { return rotate(q, {0,0,1}); }
    Vec3 up() const { return rotate(q, {0,1,0}); }
    Vec3 right() const { return rotate(q, {1,0,0}); }
    float speed() const { return length(v); }
    void reset(const Road& road);
    void step(const Track& track, Input input);
};

Car interpolate(const Car& a, const Car& b, float t);
void resolveRails(Car& car, const Track& track);
}
