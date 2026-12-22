#pragma once
// ============================================================================
// Rigid-Body 4-Wheel Vehicle Dynamics & Multi-Car Contact Solver — Costa Veloce
// - Fixed 1/120 s step, SI units (m, s, kg, rad, N, N*m)
// - Raycast suspension with spring, bump/rebound damper, bumpstop & anti-roll bars
// - Pacejka-style tire model + friction ellipse + standing-water depth field,
//   hydrodynamic drag, progressive partial hydroplaning & gradual wet-tire drying
// - 3.8L V6 torque curve, idle, rev limiter, 6-speed auto + reverse, RWD LSD
// - Swept OBB barrier collisions & oriented 3D car-to-car SAT impulse solver
// ============================================================================

#include "core/Math.h"
#include "core/VehicleConfig.h"
#include "core/Track.h"
#include <functional>

namespace cv {

struct VehicleControls {
    bool  keyW          = false; // Physical W: throttle (or brake when moving backward)
    bool  keyS          = false; // Physical S: brake (or reverse after stop + hold)
    bool  keyA          = false; // Physical A: steer left
    bool  keyD          = false; // Physical D: steer right
    bool  keyHandbrake  = false; // Physical Space: rear axle handbrake

    // Smooth proportional pedal/steering commands used by physics-driven AI drivers
    // (routed through the exact same steering rate, speed limits, gearbox & tires!)
    bool  analogMode    = false;
    float steerInput    = 0.0f;  // [-1..+1] (-1 = left, +1 = right)
    float throttleInput = 0.0f;  // [0..1]
    float brakeInput    = 0.0f;  // [0..1]
    bool  wantReverse   = false; // Explicit reverse request during bounded AI stuck recovery
};

struct WheelState {
    bool        inContact        = false;
    SurfaceType surface          = SurfaceType::Airborne;
    float       wetness          = 0.0f; // Surface film dampness [0..1]
    float       waterDepthMm     = 0.0f; // Shared water-depth field at contact (0..12 mm)
    float       tireWetness      = 0.0f; // Persistent tread moisture [0..1] (dries gradually on dry pavement)
    Vec3        contactPoint{0.0f, 0.0f, 0.0f};
    Vec3        contactNormal{0.0f, 1.0f, 0.0f};
    float       compressionM     = 0.0f;
    float       prevCompressionM = 0.0f;
    float       normalLoadN      = 0.0f;

    float       angularVelRadS   = 0.0f; // Spin speed around axle (+ = forward roll)
    float       spinAngleRad     = 0.0f; // Accumulated visual rotation angle
    float       steerAngleRad    = 0.0f; // Front wheels steer (+ = right)

    float       slipRatio        = 0.0f; // Longitudinal kappa
    float       slipAngleRad     = 0.0f; // Lateral alpha (rad)
    float       combinedSlip     = 0.0f; // Normalized [0..2+] slip intensity for skid marks/smoke
    float       effectiveGripMu  = 1.05f;// Instantaneous effective friction coefficient
    float       longForceN       = 0.0f;
    float       latForceN        = 0.0f;

    Vec3        worldWheelCenter{0.0f, 0.0f, 0.0f};
};

struct WallCollisionEvent {
    bool  occurred       = false;
    bool  isMetal        = false;
    bool  isCarToCar     = false;
    int   otherCarIndex  = -1;
    Vec3  contactPoint{0.0f, 0.0f, 0.0f};
    Vec3  normal{0.0f, 1.0f, 0.0f};
    Vec3  scrapeVelocity{0.0f, 0.0f, 0.0f};
    float normalImpactMps= 0.0f;
    float scrapeIntensity= 0.0f;
};

struct VehicleState {
    Vec3  position{0.0f, 0.56f, 0.0f}; // World CoM position (m)
    Quat  rotation = Quat::identity(); // World chassis orientation
    Vec3  linearVel{0.0f, 0.0f, 0.0f}; // World CoM velocity (m/s)
    Vec3  angularVel{0.0f, 0.0f, 0.0f};// World angular velocity (rad/s)

    float steerAngleRad     = 0.0f;    // Current front steering angle (+ = right)
    float engineRpm         = 1000.0f;
    int   gear              = 2;       // 0=Reverse, 1=Neutral, 2..7 = 1st..6th
    float shiftTimerS       = 0.0f;
    float shiftCooldownS    = 0.0f;
    float reverseHoldTimerS = 0.0f;

    float throttleAmount    = 0.0f;    // Resolved [0..1]
    float brakeAmount       = 0.0f;    // Resolved [0..1] (drives brake lights!)
    float handbrakeAmount   = 0.0f;    // Resolved [0..1]
    bool  reverseLightsOn   = false;

    WheelState wheels[4];              // 0=FL, 1=FR, 2=RL, 3=RR
    WallCollisionEvent lastCollision;

    Vec3 forwardDir() const { return rotation.rotate(Vec3(0.0f, 0.0f, -1.0f)); }
    Vec3 rightDir()   const { return rotation.rotate(Vec3(1.0f, 0.0f,  0.0f)); }
    Vec3 upDir()      const { return rotation.rotate(Vec3(0.0f, 1.0f,  0.0f)); }
    float forwardSpeedMps() const { return dot(linearVel, forwardDir()); }
    float speedMps() const { return linearVel.length(); }
    float speedKmh() const { return speedMps() * 3.6f; }
    const char* gearString() const {
        static const char* kNames[8] = {"R", "N", "1", "2", "3", "4", "5", "6"};
        int idx = (gear >= 0 && gear < 8) ? gear : 1;
        return kNames[idx];
    }
};

using CustomSurfaceFn = std::function<bool(const Vec3& origin, const Vec3& dir, float maxDist, SurfaceHit& outHit)>;

class VehiclePhysics {
public:
    explicit VehiclePhysics(const VehicleConfig& cfg = VehicleConfig{});

    const VehicleConfig& config() const { return cfg_; }
    void setConfig(const VehicleConfig& cfg) { cfg_ = cfg; }

    void reset(const Vec3& worldPos, const Quat& worldRot);

    // Pre-countdown suspension settling onto banked road surface while holding horizontal pose fixed
    void settleOnTrack(const Track* track, int steps = 80);

    // Advance one fixed timestep (dt = VehicleConfig::kFixedDt = 1/120 s)
    void step(float dt, const VehicleControls& input, const Track* track,
              bool lockedBeforeGo = false, const CustomSurfaceFn* customSurface = nullptr);

    // Resolve oriented 3D rigid-body OBB contacts across all active vehicles (equal & opposite
    // impulses + yaw torque, friction, low restitution, swept substep anti-tunneling & wall-pinch safety)
    static int resolveCarToCarCollisions(VehiclePhysics* cars, int count, const Track* track);

    const VehicleState& state() const { return curr_; }
    const VehicleState& prevState() const { return prev_; }
    VehicleState& mutableState() { return curr_; }

    VehicleState interpolatedState(float alpha) const;
    void syncVisualWheelCenters();

    static float magicFormula(float slip, float B, float C, float E);

private:
    void resolveControlsAndGearbox(float dt, const VehicleControls& input);
    void resolveBarrierCollisions(const Vec3& prevPos, const Track* track, bool positionOnly = false);

    VehicleConfig cfg_;
    VehicleState  prev_;
    VehicleState  curr_;
};

} // namespace cv
