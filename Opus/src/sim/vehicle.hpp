// Vehicle dynamics: rigid body, four wheels, drivetrain and body contacts.
#pragma once

#include <array>
#include <vector>

#include "sim/vehicle_config.hpp"
#include "track/collision_world.hpp"

namespace kromka {

// Control state for one physics tick. The keyboard gives 0 or 1, the autopilot gives intermediate values.
struct Controls {
    double throttle{};   // W
    double brake{};      // S
    double steer{};      // D minus A, plus means right
    bool handbrake{};
    friend bool operator==(const Controls&, const Controls&) = default;
};

enum WheelIndex : std::uint8_t { FrontLeft, FrontRight, RearLeft, RearRight };
inline constexpr std::size_t kWheelCount = 4;

struct WheelState {
    // Dynamics
    double spin{};             // rad/s, plus means rolling forwards
    double angle{};            // rad, accumulated rotation for rendering
    double steer{};            // rad, plus means right
    double compression{};      // m from the static position, plus means compression
    double compressionRate{};
    double slipLong{}, slipLat{};  // relaxed slips (kappa, tan alpha)
    double absFactor{1};

    // Result of the last tick for marks, particles and diagnostics
    bool contact{};
    DVec3 point, normal{0, 1, 0};
    double s{}, lateral{};
    Surface surface{Surface::Asphalt};
    double wetness{};          // 0 is dry, 1 is wet friction
    double waterDepth{};       // m of standing water under the tread
    double hydroplaning{};     // share of grip taken away by the water
    double tread{};            // water held by the tread: 0 is dry, 1 is soaked
    double load{};             // N
    DVec3 patchVelocity;       // velocity of the body point at the contact
    DVec3 slipVelocity;        // sliding velocity of the rubber over the road
    double slipIntensity{};    // 1 is the grip peak, more means sliding
    double friction{};         // effective friction coefficient
};

// Impact of the body on a barrier during a tick.
struct ImpactEvent {
    DVec3 point, normal, slide;  // slide is the tangential velocity
    double normalSpeed{};
    double impulse{};
    BarrierKind kind{BarrierKind::Guardrail};
};

struct VehicleState {
    DVec3 position;             // centre of mass
    DQuat orientation;
    DVec3 velocity;
    DVec3 angularVelocity;      // world axes
    std::array<WheelState, kWheelCount> wheels;
    double engineSpeed{};       // rad/s
    int gear{1};                // -1 is reverse, 1..6
    double throttle{}, brake{}, handbrake{}, steer{};  // smoothed controls
};

class Vehicle {
public:
    explicit Vehicle(const VehicleConfig& config = kVehicle) : config_(config) {}

    // Puts the car on the road in its equilibrium position.
    void place(const Track& track, double s, double lateral, double speed = 0);
    void placeAt(const DVec3& groundPoint, const DVec3& forward, const DVec3& up, double speed = 0);

    // One physics tick of a single car.
    void step(const CollisionWorld& world, const Controls& controls, bool holdOnGrid);
    // The same tick in phases, so that contacts between cars are solved inside every inner step.
    void beginTick(const CollisionWorld& world, const Controls& controls, bool holdOnGrid);
    void applyForces(double dt);                                  // forces change velocities
    void solveObstacles(const CollisionWorld& world, double dt);  // barriers and ground
    void advance(double dt);                                      // velocities change the pose
    void endTick();

    const VehicleConfig& config() const { return config_; }
    const VehicleState& state() const { return state_; }
    VehicleState& mutableState() { return state_; }
    const std::vector<ImpactEvent>& impacts() const { return impacts_; }

    DVec3 forward() const { return rotate(state_.orientation, DVec3{0, 0, -1}); }
    DVec3 up() const { return rotate(state_.orientation, DVec3{0, 1, 0}); }
    double forwardSpeed() const { return dot(state_.velocity, forward()); }
    double engineRpm() const { return state_.engineSpeed * 60 / (2 * kPi<double>); }
    bool braking() const { return footBrake_ > 0.05; }
    bool reversing() const { return state_.gear < 0; }
    double slipAngle() const;  // angle between the body and the velocity
    double bodyPitchAcceleration() const { return longitudinalAcceleration_; }
    double lateralAcceleration() const { return lateralAcceleration_; }
    double maxYawRate() const;  // yaw rate requested by full steering, rad/s
    bool isFinite() const;

    // Impulse response of the body; the arm goes from the centre of mass to the contact point.
    void applyImpulse(const DVec3& impulse, const DVec3& arm);
    double impulseDenominator(const DVec3& arm, const DVec3& direction) const;
    void shift(const DVec3& offset) { state_.position += offset; }

    // Grip that remains on asphalt under water of this depth compared with a dry road.
    static double waterGrip(double depth, double speed);
    // Wheel mounting point in body axes under static load.
    static DVec3 wheelMount(const VehicleConfig& c, std::size_t wheel);

private:
    struct WheelContact {
        bool valid{};
        DVec3 point, normal;
        SurfaceConfig grip{};
    };
    struct BodyContact {
        DVec3 local;   // body point
        DVec3 point, normal;
    };

    void updateControls(const Controls& controls, bool hold);
    void updateSteering(double steerInput);
    void updateGearbox();
    void findContacts(const CollisionWorld& world);
    void updateTread();
    void collideWalls(const CollisionWorld& world, double dt);
    void collideGround();
    DVec3 applyInverseInertia(const DVec3& torque) const;
    double gearRatio() const;
    double engineTorque(double rpm) const;

    VehicleConfig config_;
    VehicleState state_;
    std::array<WheelContact, kWheelCount> contacts_;
    std::vector<BodyContact> bodyContacts_;
    std::vector<std::uint32_t> nearbyWalls_;
    std::vector<ImpactEvent> impacts_;
    double footBrake_{};
    double shiftTimer_{};        // > 0 while a gear change is in progress
    double sinceShift_{10};
    double reverseTimer_{};
    double idleTimer_{};
    double tractionFactor_{1};
    double frontFriction_{1};
    bool limiterCut_{};
    double longitudinalAcceleration_{}, lateralAcceleration_{};
    double stabilityRate_{};     // smoothed rate of change of the slide angle
    bool hold_{};                // the grid holds the car during this tick
    DVec3 velocityBefore_;
    double slideBefore_{};
};

}  // namespace kromka
