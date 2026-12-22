// Rigid-body car driven purely by forces at the four tyre contacts (no spline following,
// no direct yaw control). Fixed time step, see tuning.h for every parameter.
#pragma once
#include "math.h"
#include "track.h"
#include "tuning.h"

namespace hr {

// Keyboard drivers use the five keys. AI and test drivers set 'analog' and use the axes; both
// kinds go through the same pedal and steering rate limits, steering-angle limit and driver aids.
struct DriverInput {
    bool gas = false, brake = false, left = false, right = false, handbrake = false;
    bool analog = false;
    float steer = 0.0f;        // -1..1, share of the full steering lock, + = right
    float throttle = 0.0f;     // 0..1
    float brakePedal = 0.0f;   // 0..1
    bool reverse = false;      // analog only: select reverse gear (at a standstill)
};

enum WheelIndex { kFL = 0, kFR = 1, kRL = 2, kRR = 3 };

struct WheelState {
    float angVel = 0.0f;       // rad/s, + = rolling forward
    float spin = 0.0f;         // accumulated rotation angle, rad
    float suspLen = 0.30f;     // hard point -> wheel centre
    bool contact = false;
    Surface surface = Surface::Asphalt;
    float wet = 0.0f;          // dampness of the surface under the tyre, 0..1
    float waterMm = 0.0f;      // standing water under the contact patch, millimetres
    float tyreWet = 0.0f;      // wetness of the tread itself, 0..1 (dries while rolling on dry asphalt)
    float hydro = 0.0f;        // share of the contact patch that is aquaplaning, 0..1
    float waterDrag = 0.0f;    // force spent on displacing water, N
    float gripFactor = 1.0f;   // friction multiplier from water (1 = dry)
    float load = 0.0f;         // normal force, N
    float slipRatio = 0.0f;    // effective longitudinal slip
    float slipAngle = 0.0f;    // rad
    float slipNorm = 0.0f;     // combined slip / peak slip (1 = at the friction peak)
    float slipSpeed = 0.0f;    // m/s of rubber sliding over the ground
    float fx = 0.0f, fy = 0.0f;
    Vec3 contactPos, contactNormal{0, 1, 0};
    Vec3 contactVel;           // velocity of the car body at the contact point
    Vec3 rollDir{1, 0, 0}, sideDir{0, 0, 1};
    float trackS = 0.0f, trackD = 0.0f;
    float abs = 1.0f;
};

struct ImpactEvent {
    bool valid = false;
    Vec3 pos, normal;
    float deltaV = 0.0f;       // normal velocity change, m/s
    float slideSpeed = 0.0f;   // tangential speed along the wall, m/s
    WallType type = WallType::Guardrail;
};

struct VehiclePose {            // what the renderer interpolates between physics ticks
    Vec3 pos;
    Quat rot;
    float suspLen[4] = {0.3f, 0.3f, 0.3f, 0.3f};
    float spin[4] = {};
    float steer = 0.0f;
};
VehiclePose interpolate(const VehiclePose& a, const VehiclePose& b, float t);

class Vehicle {
public:
    VehicleParams P;

    // rigid body state (pos = centre of mass, world space)
    Vec3 pos, vel, angVel;
    Quat rot;
    WheelState wheel[4];

    // controls / drivetrain state
    float steer = 0.0f;                 // front wheel angle, rad, + = right
    float throttle = 0.0f, brake = 0.0f, handbrake = 0.0f;
    int gear = 1;                       // -1 reverse, 1..6
    float rpm = 950.0f;
    float shiftTimer = 0.0f, sinceShift = 1.0f, reverseTimer = 0.0f;
    float tcFactor = 1.0f;
    int trackHint = 0;
    ImpactEvent impact;                 // strongest wall impact of the last step
    ImpactEvent carImpact;              // strongest car-to-car impact of the last step (set by the contact solver)
    float impactAccum = 0.0f;           // decaying impact energy for effects
    bool wallTouch = false;             // the body touched a barrier during the last step
    Vec3 wallNormal;                    // normal of that barrier (pointing back into the track)
    uint32_t carContacts = 0;           // counter of steps with car-to-car contact
    bool fault = false;                 // set if a non-finite value was ever produced
    uint32_t wallContacts = 0;          // counter of steps with wall contact

    void reset(const Track& track, float s, float d);
    void resetAt(Vec3 cgPos, Quat orientation);
    void step(const IGround& track, const DriverInput& in, float dt, bool hold);
    // Benchmark only: place the car on the centreline kinematically.
    void setKinematic(const Track& track, float s, float d, float speed, float dt);

    Vec3 forward() const { return rotate(rot, {1, 0, 0}); }
    Vec3 up() const { return rotate(rot, {0, 1, 0}); }
    Vec3 right() const { return rotate(rot, {0, 0, 1}); }
    float speed() const { return length(vel); }
    float forwardSpeed() const { return dot(vel, forward()); }
    Vec3 hardpointLocal(int i) const;
    Vec3 wheelCenterLocal(int i, float suspLen) const;
    float staticLoad(int i) const;
    Mat3 invInertiaWorld() const;
    // Centre of the body box (mid wheelbase) in world space and its half extents.
    Vec3 boxCenter() const { return pos + rotate(rot, Vec3{P.cgToFront - P.wheelbase * 0.5f, 0.0f, 0.0f}); }
    float torqueAt(float rpmValue) const;
    float driveRatio() const;
    VehiclePose pose() const;
    // Body-geometry origin (mid wheelbase, ground level at rest) expressed in the CG frame.
    Vec3 modelOriginLocal() const { return {P.cgToFront - P.wheelbase * 0.5f, -P.cgHeight, 0.0f}; }

private:
    void applyImpulse(Vec3 impulse, Vec3 r, const Mat3& invInertiaWorld);
    Vec3 lastGoodPos_;
    Quat lastGoodRot_;
    uint32_t goodCounter_ = 0;
    float restTimer_ = 0.0f;
};

}  // namespace hr
