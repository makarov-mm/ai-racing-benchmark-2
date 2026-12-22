// All vehicle and surface settings live here.
// SI units; angles are given through radians(). Edits reach the game and the tests alike.
#pragma once

#include <array>
#include <span>

#include "track/track.hpp"

namespace kromka {

inline constexpr double kPhysicsStep = 1.0 / 120.0;  // fixed simulation step
inline constexpr int kSubsteps = 8;                  // inner steps of tyres and drivetrain within a tick
inline constexpr double kGravity = 9.81;

// Grip properties of one surface.
struct SurfaceConfig {
    double friction;           // peak friction coefficient at the nominal load
    double slideRatio;         // share of the peak that remains in a full slide
    double peakSlip;           // longitudinal slip at the peak
    double peakAngle;          // tangent of the slip angle at the peak
    double rollingResistance;  // rolling resistance coefficient
};

inline constexpr std::array<SurfaceConfig, kSurfaceCount> kSurfaces{{
    {1.13, 0.80, 0.110, 0.145, 0.013},  // dry asphalt
    {1.02, 0.82, 0.120, 0.155, 0.018},  // kerb
    {0.62, 0.94, 0.280, 0.340, 0.105},  // gravel
    {0.50, 0.88, 0.200, 0.250, 0.075},  // grass
    {0.98, 0.80, 0.115, 0.150, 0.014},  // concrete gutter
}};
inline constexpr SurfaceConfig kWetAsphalt{0.72, 0.72, 0.130, 0.160, 0.016};

// Tyres on water. Depth comes from the shared WaterField, speed from the contact patch.
struct WaterGripConfig {
    double filmDepth = 0.001;        // m, a film of this depth already gives the full wet friction
    double dampShare = 0.55;         // how far saturated asphalt without standing water goes towards wet friction
    double lossFrom = 0.0012;        // m, hydroplaning starts beyond this depth
    double lossTo = 0.0085;          // m, and reaches its limit here
    double maxLoss = 0.64;           // largest share of grip that the water can take away
    double referenceDepth = 0.006;   // m, depth for which the critical speed is given
    double criticalSpeed = 25.0;     // m/s at the reference depth; deeper water lowers it
    double depthExponent = 0.35;
    double onset = 0.30, full = 1.35;  // shares of the critical speed between which the loss builds up
    double dragCoefficient = 0.34;   // displacement drag: 0.5 * rho * Cd * width * depth * v^2
    double maxDrag = 650;            // N per wheel
    double soakDistance = 0.8;       // m of rolling through water that wet the tread
    double dryingDistance = 16.0;    // m of rolling on dry asphalt, exponential
    double dryingTime = 9.0;         // s, a standing tyre also dries
    double wetTyreLoss = 0.05;       // grip lost on dry asphalt while the tread is still wet
};
inline constexpr WaterGripConfig kWaterGrip{};

struct AxleConfig {
    double position;       // along the car from the centre of mass, plus means forwards
    double halfTrack;      // to the middle of the wheel
    double springRate;     // N/m
    double bumpDamping;    // N·s/m
    double reboundDamping;
    double antiRoll;       // N/m per difference of travel
    double brakeTorque;    // N·m per wheel with the pedal fully pressed
    double tyreWidth;      // m
    double grip;           // friction multiplier: a wide tyre grips better
    double peakAngleScale; // smaller means a stiffer tyre in cornering
};

struct GearboxConfig {
    std::array<double, 6> forward{3.60, 2.28, 1.64, 1.27, 1.03, 0.87};
    double reverse = 3.30;
    double finalDrive = 4.10;
    double efficiency = 0.90;
    double shiftTime = 0.13;      // interruption of the power flow
    double engageTime = 0.07;     // smooth engagement after the change
    double upshiftRpm = 7050;
    double downshiftRpm = 3350;
};

struct EngineConfig {
    // (rpm, N·m) full-load torque curve.
    static constexpr std::array<DVec2, 9> kTorque{{{800, 210}, {1500, 300}, {2400, 380}, {3200, 420}, {4400, 432},
                                                   {5400, 415}, {6300, 378}, {7000, 332}, {7600, 262}}};
    double inertia = 0.17;        // kg·m²
    double idleRpm = 850;
    double redlineRpm = 7100;
    double limiterRpm = 7450;
    double frictionTorque = 20;   // engine braking
    double frictionPerRad = 0.075;
    double torqueScale = 1.0;     // lighter and heavier cars keep the same power-to-mass ratio
};

// Collision shape in body axes relative to the centre of mass: x to the right, y up, z backwards.
struct BodyHull {
    double noseZ, tailZ, halfWidth;
    std::array<DVec2, 14> outline;     // convex plan outline as left-right pairs from the nose to the tail
    std::array<DVec3, 10> underside;   // points of the floor and the roof
    double bottom = -0.36, top = 0.80;  // height range for contacts between cars

    // The corners are cut like on a real bumper: nose and tail are given by their flat half-width and corner length.
    static constexpr BodyHull make(double nose, double tail, double half, double noseHalf, double noseShoulder, double noseLength, double tailHalf, double tailShoulder,
                                   double tailLength, double roof) {
        return {nose, tail, half,
                {{{-noseHalf, nose}, {noseHalf, nose}, {-noseShoulder, nose + noseLength}, {noseShoulder, nose + noseLength}, {-half, -1.25}, {half, -1.25},
                  {-half, 0.05}, {half, 0.05}, {-half, 1.30}, {half, 1.30}, {-tailShoulder, tail - tailLength}, {tailShoulder, tail - tailLength},
                  {-tailHalf, tail}, {tailHalf, tail}}},
                {{{-0.80, -0.35, nose + 0.15}, {0.80, -0.35, nose + 0.15}, {-0.86, -0.34, 0.0}, {0.86, -0.34, 0.0}, {-0.80, -0.28, tail - 0.15},
                  {0.80, -0.28, tail - 0.15}, {-0.55, roof, -0.2}, {0.55, roof, -0.2}, {-0.55, roof - 0.04, 0.9}, {0.55, roof - 0.04, 0.9}}},
                -0.36, roof};
    }
};

struct VehicleConfig {
    // Geometry (m)
    double length = 4.50, width = 1.90, height = 1.30;
    double wheelRadius = 0.340;
    double centerOfMassHeight = 0.47;
    double suspensionTravelUp = 0.085;    // to the bump stop from the static position
    double suspensionTravelDown = 0.105;

    // Inertia
    double mass = 1450;
    DVec3 inertia{2050, 2300, 540};       // pitch (X), yaw (Y), roll (Z), kg·m²
    double wheelInertia = 1.35;

    // A slightly grippier and stiffer rear axle makes a calm car until the driver throws it into a slide on purpose.
    AxleConfig front{1.30, 0.810, 38000, 2300, 4300, 20000, 3300, 0.245, 0.97, 1.05};
    AxleConfig rear{-1.35, 0.800, 40000, 2400, 4400, 9000, 1750, 0.285, 1.05, 0.86};
    double handbrakeTorque = 3600;        // per rear wheel
    double bumpStopRate = 260000;

    // Tyres
    double nominalLoad = 3557;
    double loadSensitivity = 0.10;        // friction loss under overload
    double relaxationLong = 0.12;         // m, relaxation lengths
    double relaxationLat = 0.30;

    EngineConfig engine;
    GearboxConfig gearbox;
    double differentialPreload = 90;      // N·m
    double differentialLock = 0.35;       // share of the torque that locks the differential
    double slipSpeedLimit = 4.5;          // m/s, soft wheelspin limit
    double slipSpeedLimitDrift = 9.0;     // the same in a slide

    // Aerodynamics: force = 0.5 * rho * C*A * v²
    double airDensity = 1.20;
    double dragArea = 0.85;
    double downforceFront = 0.28, downforceRear = 0.42;

    // Keyboard steering. The key sets the wanted yaw rate,
    // and the wheel angle is chosen so the front axle holds its working slip angle without breaking away.
    double maxSteer = radians(40.0);
    double steerRate = 4.6;                  // 1/s, build-up at low speed
    double steerRateFast = 2.0;              // 1/s, build-up at 160 km/h
    double steerReturnRate = 7.0;            // 1/s, return
    double steerResponse = 35.0;             // 1/s, inertia of the steering gear
    double steerSlipAngle = radians(5.6);    // working slip angle of the front axle in a corner
    double steerSlipDrift = radians(8.5);    // the same with the handbrake
    double steerGripShare = 0.93;            // share of grip that the steering requests in a corner
    double steerYawGain = 0.25;              // rad/(rad/s), correction from the yaw error
    double driftYawRate = 1.75;              // rad/s, wanted rotation with the handbrake
    double casterFrom = radians(2.5), casterTo = radians(7.0);  // slide angle at which the wheels start to follow the velocity

    // Stabilisation by braking the outer front wheel: acts only when a slide is about to become a spin
    double stabilityAngle = radians(34.0);
    double stabilityHorizon = 0.32;       // s, look-ahead from the growth rate of the angle
    double stabilityTorque = 2600;        // N·m

    // Pedals: a key becomes a smooth stroke
    double throttleRate = 6.0, brakeRate = 9.0, handbrakeRate = 14.0;

    // Body against barriers
    double wallRestitution = 0.12;
    double wallFriction = 0.24;
    double reverseDelay = 0.35;           // hold time of S before reverse engages

    BodyHull hull = BodyHull::make(-2.15, 2.35, 0.975, 0.72, 0.94, 0.38, 0.78, 0.955, 0.32, 0.80);

    // Same handling for another mass: forces scale with it, so accelerations stay the same.
    constexpr void scaleMass(double newMass) {
        const double k = newMass / mass;
        mass = newMass;
        inertia = inertia * k;
        nominalLoad *= k;
        engine.torqueScale *= k;
        engine.inertia *= k;
        engine.frictionTorque *= k;
        engine.frictionPerRad *= k;
        wheelInertia *= k;
        differentialPreload *= k;
        for (AxleConfig* axle : {&front, &rear}) {
            axle->springRate *= k;
            axle->bumpDamping *= k;
            axle->reboundDamping *= k;
            axle->antiRoll *= k;
            axle->brakeTorque *= k;
        }
        handbrakeTorque *= k;
        bumpStopRate *= k;
        stabilityTorque *= k;
        dragArea *= k;
        downforceFront *= k;
        downforceRear *= k;
    }
};

inline constexpr VehicleConfig kVehicle{};

}  // namespace kromka
