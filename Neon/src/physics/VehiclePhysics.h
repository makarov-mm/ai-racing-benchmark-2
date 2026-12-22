#pragma once
#include "core/Math.h"
#include "core/Types.h"
#include "physics/VehicleParams.h"
#include "track/Track.h"
#include <array>
#include <vector>

namespace sc {

struct ControlInput {
    bool throttle = false;  // W
    bool brake = false;     // S
    bool steerLeft = false; // A
    bool steerRight = false;// D
    bool handbrake = false; // Space

    // Analog controls (used by AI drivers; routed through the exact same physical steering,
    // powertrain, braking, and tire friction limits as keyboard input)
    bool useAnalog = false;
    float steerAxis = 0.0f;    // -1 (left) .. +1 (right)
    float throttleAxis = 0.0f; // 0 .. 1
    float brakeAxis = 0.0f;    // 0 .. 1
};

struct WheelState {
    // Geometry & kinematics
    Vec3 localMount;           // Upper strut mount in chassis space
    bool isFront = false;
    bool isRight = false;
    bool isDriven = false;

    // Live contact & suspension
    bool grounded = false;
    Vec3 contactPoint;
    Vec3 contactNormal{0.0f, 1.0f, 0.0f};
    SurfaceType surface = SurfaceType::DryAsphalt;
    float suspLength = 0.26f;
    float prevSuspLength = 0.26f;
    float compression = 0.11f; // restLength - suspLength (m)
    float suspVel = 0.0f;      // m/s
    float normalLoad = 0.0f;   // Fz (N)

    // Shared water-depth & wet-tire state
    float waterDepthMm = 0.0f;     // Standing water depth at contact patch (mm)
    float dampMask = 0.0f;         // Surface dampness [0..1]
    float tireWetness = 0.0f;      // Water film carried by tire tread [0..1] (dries on dry asphalt)
    float hydroplaneFactor = 0.0f; // 0..1 partial hydroplaning severity
    float waterDragForce = 0.0f;   // Hydrodynamic water-displacement drag (N)

    // Tire slip & spin
    float steerAngle = 0.0f;   // rad
    float spinAngle = 0.0f;    // rad (visual rotation)
    float angularVel = 0.0f;   // rad/s
    float slipRatio = 0.0f;    // longitudinal slip
    float slipAngle = 0.0f;    // lateral slip (rad)
    float combinedSlip = 0.0f; // normalized combined slip magnitude (>=1 = sliding)
    float skidIntensity = 0.0f;// 0..1 smooth intensity for skidmarks & smoke
    float contactSpeed = 0.0f; // m/s local ground speed
    Vec3 hubWorldPos;          // world position of wheel center
};

struct CollisionEvent {
    bool occurred = false;
    bool carToCar = false;
    int otherCarIndex = -1;
    Vec3 point;
    Vec3 normal;
    Vec3 tangentVel;
    float impactSpeed = 0.0f;
    bool metallicBarrier = false;
};

struct VehicleRenderPose {
    Vec3 position;
    Quat orientation;
    std::array<Vec3, 4> wheelWorldPos;
    std::array<float, 4> wheelSteerAngle{};
    std::array<float, 4> wheelSpinAngle{};
    std::array<float, 4> wheelCompression{};
    float steeringWheelAngle = 0.0f;
    bool brakeLightsOn = false;
    bool reverseLightsOn = false;
};

struct CarContactRecord {
    int carA = -1;
    int carB = -1;
    Vec3 point;
    Vec3 normal; // points from B to A
    float impactSpeed = 0.0f;
    float penetration = 0.0f;
};

class VehiclePhysics {
public:
    static constexpr float FIXED_DT = 1.0f / 120.0f;

    VehiclePhysics() = default;

    void init(const VehicleParams& params = VehicleParams{});
    void reset(const Vec3& roadPos, const Vec3& forward, const Vec3& up);

    // Advance physics by exactly FIXED_DT (1/120 s)
    void step(const Track& track, const ControlInput& input, bool holdAtStart, float dt = FIXED_DT);

    // Re-enforce track barriers after multi-car collision separation (prevents wall pinching/tunneling)
    void enforceBarriers(const Track& track, float dt = FIXED_DT);

    // Solve oriented rigid-body car-to-car collisions across all active vehicles
    // Returns number of pairs in contact this tick
    static int solveVehicleCollisions(std::vector<VehiclePhysics*>& cars,
                                      const Track& track,
                                      float dt,
                                      std::vector<CarContactRecord>* outContacts = nullptr);

    // Interpolated render state between previous and current physics tick
    VehicleRenderPose interpolatedPose(float alpha) const;

    // Direct kinematic pose setter (ONLY used in legacy solo --benchmark fallback if needed)
    void setBenchmarkPose(const Vec3& roadPos, const Vec3& forward, const Vec3& up, float speedMps, float steerAngle);

    // Accessors
    const VehicleParams& params() const { return params_; }
    const Vec3& position() const { return pos_; }
    const Quat& orientation() const { return orient_; }
    const Vec3& linearVelocity() const { return linVel_; }
    const Vec3& angularVelocity() const { return angVel_; }
    const Vec3& prevPosition() const { return prevPos_; }

    float speedMps() const { return length(linVel_); }
    float speedKmh() const { return speedMps() * 3.6f; }
    float forwardSpeedMps() const { return dot(linVel_, orient_.forward()); }
    Vec3 driverRight() const { return -orient_.right(); } // RH screen-right = cross(forward, up)
    float lateralSpeedMps() const { return dot(linVel_, driverRight()); }
    float engineRpm() const { return engineRpm_; }
    int gear() const { return gear_; } // 0 = R, 1..6 = forward
    float steerInput() const { return steerNormalized_; }
    float throttleActual() const { return throttleActual_; }
    float brakeActual() const { return brakeActual_; }
    bool handbrakeActive() const { return handbrakeActive_; }
    bool brakeLightsOn() const { return brakeLightsOn_; }
    bool reverseLightsOn() const { return gear_ == 0; }

    const std::array<WheelState, 4>& wheels() const { return wheels_; }
    const CollisionEvent& lastCollision() const { return lastCollision_; }
    float curbImpactIntensity() const { return curbImpact_; }
    float maxWheelWaterDepthMm() const;

    // Test-only / recovery helper for direct velocity injection in collision unit tests
    void setVelocityForTest(const Vec3& linVel, const Vec3& angVel = Vec3(0.0f)) {
        linVel_ = linVel;
        angVel_ = angVel;
    }

    bool hasNaN() const;

private:
    void setupWheels();
    void updateDriverControls(const ControlInput& input, bool holdAtStart, float dt);
    void updateGearboxAndEngine(float dt);
    void solveBarrierCollisions(const Track& track, float dt);
    void updateFinalWheelHubs();
    Vec3 invInertiaWorld(const Vec3& vWorld) const;

    VehicleParams params_;

    // Current rigid body state
    Vec3 pos_{0.0f, 1.0f, 0.0f};
    Quat orient_ = Quat::identity();
    Vec3 linVel_{0.0f, 0.0f, 0.0f};
    Vec3 angVel_{0.0f, 0.0f, 0.0f};

    // Previous tick state for render interpolation
    Vec3 prevPos_{0.0f, 1.0f, 0.0f};
    Quat prevOrient_ = Quat::identity();
    std::array<Vec3, 4> prevWheelWorldPos_{};
    std::array<float, 4> prevWheelSteer_{};
    std::array<float, 4> prevWheelSpin_{};
    std::array<float, 4> prevWheelComp_{};

    // Powertrain & driver control state
    int gear_ = 1;                  // 0 = R, 1..6 = forward
    float engineRpm_ = 900.0f;
    float shiftTimer_ = 0.0f;
    float shiftCooldown_ = 0.0f;
    float reverseHoldTimer_ = 0.0f;
    float steerNormalized_ = 0.0f;  // -1 (left) .. +1 (right)
    float throttleActual_ = 0.0f;
    float brakeActual_ = 0.0f;
    bool handbrakeActive_ = false;
    bool brakeLightsOn_ = false;
    float curbImpact_ = 0.0f;
    float elapsedSimTime_ = 0.0f;

    std::array<WheelState, 4> wheels_{};
    CollisionEvent lastCollision_{};
    std::vector<int> barrierScratch_;
};

} // namespace sc
