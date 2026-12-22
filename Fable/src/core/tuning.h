// ALL tunable vehicle, surface, water, driver and gameplay parameters live in this one file.
// Units: metres, seconds, kilograms, radians, newtons (water depth: millimetres).
#pragma once
#include "math.h"
#include "track.h"

namespace hr {

// ---------------------------------------------------------------- surfaces
struct SurfaceParams {
    float grip;         // multiplier on the tyre friction coefficients
    float rolling;      // rolling-resistance coefficient
    float drag;         // viscous drag per wheel, N per (m/s)  (loose surfaces)
    float slideKeep;    // fraction of the peak force kept when fully sliding
};
inline const SurfaceParams& surfaceParams(Surface s) {
    static const SurfaceParams k[static_cast<int>(Surface::Count)] = {
        /* Asphalt    */ {1.00f, 0.013f, 0.0f, 0.80f},
        /* WetAsphalt */ {0.72f, 0.014f, 0.0f, 0.72f},
        /* Kerb       */ {0.93f, 0.015f, 0.0f, 0.78f},
        /* Gravel     */ {0.46f, 0.050f, 20.0f, 0.90f},
        /* Grass      */ {0.36f, 0.070f, 25.0f, 0.86f},
        /* Concrete   */ {0.86f, 0.014f, 0.0f, 0.80f},
    };
    return k[static_cast<int>(s)];
}

// ---------------------------------------------------------------- standing water
// One model for every tyre of every car (player and AI). All terms are smooth functions of the
// water depth under the contact patch and of the speed: there is no dry/wet switch.
struct WaterParams {
    float dampGripLoss = 0.16f;       // share of the dry friction lost on a damp film
    float poolGripLoss = 0.12f;       // further loss once the water stands poolDepthMm deep
    float poolDepthMm = 3.0f;
    float hydroDepth0 = 2.0f, hydroDepth1 = 9.0f;     // mm: partial aquaplaning starts / is fully developed
    float hydroSpeed0 = 16.0f, hydroSpeed1 = 36.0f;   // m/s: the same for the rolling speed
    float hydroMaxLoss = 0.75f;       // share of the remaining friction lost when the patch rides on the water
    float dragArea = 0.20f;           // drag coefficient x tyre width (m) for displacing water
    float dragMax = 1100.0f;          // N per wheel
    float wetTyreGripLoss = 0.05f;    // a tyre that just left the water grips a little less on dry asphalt
    float tyreWetRate = 9.0f;         // 1/s: how fast the tread wets in standing water
    float tyreDryBase = 0.22f, tyreDryPerSpeed = 0.032f;   // 1/s and 1/m: the tread dries faster the faster it rolls
};
inline const WaterParams& waterParams() {
    static const WaterParams k;
    return k;
}
// Friction multiplier of a tyre: 'damp' 0..1 surface film, 'depthMm' standing water, 'speed' rolling
// speed (m/s), 'loadRatio' = load / static load, 'tyreWet' 0..1 wetness of the tread itself.
// Also returns the share of the contact patch that is aquaplaning (0..1).
inline float wetGripFactor(float damp, float depthMm, float speed, float loadRatio, float tyreWet, float* hydroOut = nullptr) {
    const WaterParams& W = waterParams();
    float film = std::max(damp, tyreWet * (W.wetTyreGripLoss / W.dampGripLoss));
    float f = 1.0f - W.dampGripLoss * saturate(film) - W.poolGripLoss * saturate(depthMm / W.poolDepthMm);
    float hydro = saturate((depthMm - W.hydroDepth0) / (W.hydroDepth1 - W.hydroDepth0)) * smoothstep(W.hydroSpeed0, W.hydroSpeed1, std::fabs(speed)) *
                  clampf(1.0f / std::max(loadRatio, 0.3f), 0.7f, 1.3f);
    hydro = saturate(hydro);
    if (hydroOut) *hydroOut = hydro;
    return f * (1.0f - W.hydroMaxLoss * hydro);
}
// Force (N) needed to push one tyre through standing water of the given depth.
inline float waterDragForce(float depthMm, float speed) {
    const WaterParams& W = waterParams();
    return std::min(0.5f * 1000.0f * W.dragArea * (depthMm * 0.001f) * speed * speed, W.dragMax);
}

// ---------------------------------------------------------------- vehicle
struct VehicleParams {
    // rigid body
    float mass = 1450.0f;
    Vec3 inertia{560.0f, 2350.0f, 2100.0f};   // about X (roll), Y (yaw), Z (pitch), kg m^2
    float wheelbase = 2.65f;
    float cgToFront = 1.378f;                 // CG -> front axle (52 % of the weight on the rear axle)
    float cgHeight = 0.47f;
    float trackFront = 1.60f, trackRear = 1.62f;
    float wheelRadius = 0.335f;
    float wheelInertia = 1.4f;                // per wheel, kg m^2
    // suspension (per wheel)
    float springFront = 46000.0f, springRear = 50000.0f;   // N/m
    float damperFront = 3500.0f, damperRear = 3700.0f;     // N s/m
    float antiRollFront = 15000.0f, antiRollRear = 7000.0f;   // N per metre of left/right difference
    float staticLength = 0.30f;               // spring length at rest (hard point -> wheel centre)
    float maxCompression = 0.085f;            // travel from rest into bump
    float maxDroop = 0.105f;                  // travel from rest into rebound
    float bumpStop = 220000.0f;               // N/m inside the last 20 mm
    float forceHeight = 0.09f;                // tyre forces act this high above the contact (roll-centre height)
    // tyres
    float muLong = 1.20f, muLat = 1.14f;      // peak friction on dry asphalt at the reference load
    float loadSensitivity = 0.08f;            // friction lost per +100 % load
    float rearGripScale = 1.05f;              // wider rear tyres
    float peakSlipRatio = 0.09f;
    float peakSlipAngle = 0.14f;              // rad (~8 deg)
    float slideFalloff = 1.8f;                // how quickly force drops past the peak (normalised slip)
    float lowSpeed = 2.5f;                    // m/s, slip regularisation speed
    // engine / drivetrain
    static constexpr int kTorquePoints = 9;
    float torqueRpm[kTorquePoints] = {1000, 2000, 3000, 4000, 5000, 6000, 6800, 7200, 7700};
    float torqueNm[kTorquePoints] = {225, 292, 335, 356, 360, 348, 327, 305, 252};
    float idleRpm = 950.0f, redlineRpm = 7200.0f, limiterRpm = 7300.0f, launchRpm = 3400.0f;
    float engineBrakeNm = 22.0f, engineBrakePerRpm = 0.0040f;
    float engineInertia = 0.16f;
    float gears[6] = {3.20f, 2.10f, 1.62f, 1.33f, 1.13f, 0.975f};
    float reverseGear = 3.30f;
    float finalDrive = 3.70f;
    float efficiency = 0.90f;
    float shiftTime = 0.18f;
    float lsdPreload = 90.0f, lsdLock = 0.38f, lsdStiff = 350.0f;   // Nm, fraction of axle torque, Nm per rad/s
    // brakes
    float brakeForce = 18200.0f;              // total at full pedal, N at the contact patches
    float brakeBiasFront = 0.68f;
    float handbrakeTorque = 3400.0f;          // per rear wheel, Nm
    float absUse = 0.90f, absUseRear = 0.80f;   // share of the tyre's peak force the ABS / EBD lets the brakes use
    float tcSlip = 0.17f;
    // stability assist: brakes the outer front wheel when a slide keeps growing past this angle
    float escAngle = 0.36f;                   // rad of body slip tolerated freely (~21 deg)
    float escTorque = 2000.0f;                // Nm at full intervention
    float escYawGain = 0.35f;                 // s, look-ahead on the slide rate
    // aerodynamics
    float airDensity = 1.2f;
    float dragArea = 0.66f;                   // Cd * A
    float liftArea = 0.34f;                   // downforce coefficient * A
    float aeroFront = 0.42f;                  // share of the downforce on the front axle
    // steering
    float steerLock = 0.62f;                  // rad at low speed
    float steerLatAccel = 12.5f;              // m/s^2 used for the speed-dependent limit
    float steerRate = 2.3f, steerReturn = 3.2f;   // rad/s
    float steerSlideRate = 4.5f;              // rad/s while the car is sliding (fast catch)
    float casterGain = 0.92f;                 // how far released wheels follow the slide direction
    // driver aids / pedals
    float throttleRise = 6.5f, throttleFall = 10.0f, brakeRise = 8.0f, brakeFall = 12.0f;   // 1/s
    float reverseHold = 0.30f;                // s of held brake at standstill before reverse engages
    // body collision
    float wallRestitution = 0.12f, wallFriction = 0.35f;
    float halfLength = 2.24f, halfWidth = 0.95f;
    float bodyHeight = 1.30f;                 // roof height above the ground (roll-over contact points)
    float carRestitution = 0.10f, carFriction = 0.35f;   // car-to-car contacts
};

// The four cars. Engine output and tyre friction are comparable (power-to-weight within a few
// per cent, identical friction coefficients); wheelbase, track, weight distribution, inertia and
// the collision box follow each body.
enum CarId { kCarPlayer = 0, kCarBlue = 1, kCarGreen = 2, kCarYellow = 3, kCarCount = 4 };

inline VehicleParams vehicleParams(int car) {
    VehicleParams p;   // defaults = the player's Avocet 45 coupe (unchanged from the time trial)
    auto finish = [&p](float length, float width, float height, float rearShare, float powerScale) {
        const VehicleParams ref;
        p.halfLength = length * 0.5f;
        p.halfWidth = width * 0.5f;
        p.bodyHeight = height;
        p.cgToFront = p.wheelbase * rearShare;
        p.inertia = Vec3{0.87f * p.mass * (width * width + height * height) / 12.0f, 0.82f * p.mass * (length * length + width * width) / 12.0f,
                         0.80f * p.mass * (length * length + height * height) / 12.0f};
        // same ride frequencies as the reference car: spring / damper / bar rates follow the axle loads
        float frontLoad = p.mass * (1.0f - rearShare), rearLoad = p.mass * rearShare;
        float refFront = ref.mass * (1.0f - ref.cgToFront / ref.wheelbase), refRear = ref.mass * (ref.cgToFront / ref.wheelbase);
        p.springFront = ref.springFront * frontLoad / refFront;
        p.springRear = ref.springRear * rearLoad / refRear;
        p.damperFront = ref.damperFront * frontLoad / refFront;
        p.damperRear = ref.damperRear * rearLoad / refRear;
        p.antiRollFront = ref.antiRollFront * p.mass / ref.mass;
        p.antiRollRear = ref.antiRollRear * p.mass / ref.mass;
        for (float& t : p.torqueNm) t *= powerScale * p.mass / ref.mass;
        p.finalDrive = ref.finalDrive * p.wheelRadius / ref.wheelRadius;      // same road speed per rpm
        p.brakeForce = ref.brakeForce * p.mass / ref.mass;
        p.brakeBiasFront = clampf(ref.brakeBiasFront + (0.52f - rearShare) * 0.55f, 0.56f, 0.74f);
        p.handbrakeTorque = ref.handbrakeTorque * rearLoad / refRear;
        p.liftArea = ref.liftArea * p.mass / ref.mass;                        // same downforce per kilogram
        p.dragArea = ref.dragArea * powerScale * p.mass / ref.mass;           // same top speed
    };
    switch (car) {
        case kCarBlue:     // low, wide mid-engine sports car
            p.mass = 1410.0f; p.wheelbase = 2.60f; p.trackFront = 1.66f; p.trackRear = 1.64f; p.cgHeight = 0.44f; p.wheelRadius = 0.335f;
            p.aeroFront = 0.40f;
            finish(4.40f, 1.96f, 1.19f, 0.575f, 1.0f);
            break;
        case kCarGreen:    // long-bonnet fastback grand tourer
            p.mass = 1560.0f; p.wheelbase = 2.80f; p.trackFront = 1.61f; p.trackRear = 1.62f; p.cgHeight = 0.49f; p.wheelRadius = 0.340f;
            p.aeroFront = 0.44f;
            finish(4.70f, 1.92f, 1.32f, 0.495f, 1.0f);
            break;
        case kCarYellow:   // compact, upright performance hatchback
            p.mass = 1290.0f; p.wheelbase = 2.56f; p.trackFront = 1.55f; p.trackRear = 1.54f; p.cgHeight = 0.52f; p.wheelRadius = 0.318f;
            p.aeroFront = 0.45f;
            finish(4.06f, 1.80f, 1.44f, 0.455f, 1.0f);
            break;
        default: break;
    }
    return p;
}

// ---------------------------------------------------------------- AI drivers
// A profile only changes how a driver uses the car: every car obeys the same tyre model,
// barriers, timing rules, penalties and contact solver as the player's.
struct DriverProfile {
    const char* name = "Driver";
    float cornerSpeed = 0.91f;        // fraction of the safe corner speed (grip and curvature)
    float brakeMargin = 7.0f;         // extra braking margin at 100 km/h, metres (scales with speed)
    float latency = 0.20f;            // decision latency, seconds (traffic, hazards, slide corrections)
    float lineVariation = 0.20f;      // typical (RMS) lateral deviation from the driver's own line, metres
    float brakeUse = 0.88f;           // share of the available braking deceleration used on purpose
    float throttleRise = 3.0f;        // 1/s: how quickly the throttle is fed in
    float exitThrottle = 0.90f;       // throttle ceiling while the car is still loaded laterally
    float sideClearance = 0.45f;      // metres kept to other cars and to the edge of the usable road
    float passCommit = 0.7f;          // 0..1: willingness to start and hold a pass (speed advantage / gap needed)
    float headway = 0.20f;            // seconds kept behind a car that cannot be passed yet
    float waterWeight = 1.0f;         // how strongly the racing line avoids standing water (lower = shallower puddle line)
    float speedVariation = 0.012f;    // slow relative variation of the target speed
    float mistakesPerMinute = 0.0f;   // occasional recoverable line errors
    float mistakeSize = 0.0f;         // metres off line at the peak of such an error
};
inline const DriverProfile& driverProfile(int car) {
    static const DriverProfile k[kCarCount] = {
        // name      corner  margin latency  line  brake  thr   exit  side  pass  headway water  speed   mistakes size
        {"Test",     0.93f,  5.0f,  0.15f,  0.12f, 0.90f, 4.0f, 0.95f, 0.40f, 0.8f, 0.14f, 1.0f, 0.008f, 0.0f, 0.0f},   // physics-driven stand-in for the player in tests / benchmarks
        {"Blue",     0.97f,  2.0f,  0.10f,  0.08f, 0.95f, 5.0f, 1.00f, 0.30f, 1.0f, 0.12f, 0.85f, 0.004f, 0.0f, 0.0f},   // expert: precise line, late braking, decisive clean passes
        {"Green",    0.91f,  7.0f,  0.20f,  0.20f, 0.88f, 3.2f, 0.92f, 0.45f, 0.7f, 0.20f, 1.0f, 0.012f, 0.8f, 1.10f},  // intermediate: balanced pace, now and then a small error
        {"Yellow",   0.84f, 14.0f,  0.32f,  0.38f, 0.80f, 2.0f, 0.80f, 0.65f, 0.4f, 0.30f, 1.6f, 0.025f, 0.9f, 1.25f},  // rookie: earlier braking, gentler throttle, wider margins
    };
    return k[car];
}
struct AiTuning {                      // shared by all profiles
    // Measured on the flat test ground (dev tools, see README): the cars sustain 9.6 m/s^2 of lateral
    // acceleration at 12 m/s rising to 10.3 m/s^2 at 40 m/s, brake at 10-11 m/s^2 and reach about
    // 6 m/s^2 of traction. "Safe" = a few per cent inside those limits; profiles scale it down further.
    float safeLatAccel = 9.25f;        // m/s^2 on dry level asphalt at low speed (fraction 1.0)
    float safeLatPerV2 = 0.0005f;      // extra m/s^2 per (m/s)^2 from downforce
    float safeBrakeAccel = 9.0f;       // m/s^2 of tyre deceleration at fraction 1.0
    float safeTraction = 5.6f;         // m/s^2 the rear tyres put down while cornering lightly
    float trailBrakeLoss = 0.50f;      // braking capacity given up per unit of lateral grip in use (rear axle unloads)
    float engineUse = 0.87f;           // share of the ideal full-throttle acceleration reached with gear changes
    // steering: path-tracking law (natural frequency / damping) with understeer feed-forward
    float trackFreq = 1.9f, trackDamping = 0.9f;
    float yawDamping = 0.18f;          // s: feedback on the yaw-rate error (keeps turn-in under braking from over-rotating)
    float trackAuthority = 0.60f;      // share of the free lateral grip assumed when planning how fast to close on the path
    float offLineSpeed = 0.97f;        // share of the grip-limited speed used on a path parallel to the road, away from the racing line
    float offLineBrake = 0.75f;        // share of the safe braking deceleration used to get down to that speed
    float yawRateGain = 0.20f;         // s: steering added per rad/s of yaw rate still missing (or taken off when turning too fast)
    float yawRateLock = 0.05f;         // rad: the most this correction may add to the steady-state angle
    float steerLead = 0.10f;           // s: the curvature of the plan is read this far ahead (steering lag)
    float understeer1 = 0.0007f, understeer3 = 2.2e-5f;   // steer = L*k + u1*ay + u3*ay^3 (rad, ay in m/s^2), measured
    float lookBase = 5.0f, lookPerSpeed = 0.36f, lookMin = 6.5f, lookMax = 26.0f;   // pure-pursuit preview (recovery), metres
    float followGap = 1.6f;                            // metres kept behind a car at a standstill (plus the profile's headway)
    float stuckSpeed = 1.0f, stuckTime = 2.0f;         // m/s, s: below this for that long = stuck
    float reverseTime = 2.4f;                          // s per controlled reversing attempt
    int reverseAttempts = 2;                           // then a reset with the standard penalty
};
inline const AiTuning& aiTuning() {
    static const AiTuning k;
    return k;
}

// ---------------------------------------------------------------- gameplay
constexpr float kPhysicsDt = 1.0f / 120.0f;
constexpr int kPhysicsHz = 120;
constexpr int kLapsPerRace = 2;
constexpr float kRespawnPenalty = 3.0f;   // seconds added per reset (R key or automatic recovery)
constexpr int kMaxStepsPerFrame = 12;     // accumulator clamp (0.1 s)
constexpr int kMaxCars = 4;
constexpr float kFinishGrace = 30.0f;     // seconds the others get after the player has finished, then DNF
// Starting grid (matches the boxes painted on the road): two staggered columns behind the line,
// pole on the left. Every slot is one row further back than the previous one.
constexpr float kGridFirstLine = 11.76f;  // metres from the start line back to the nose of P1
constexpr float kGridRowPitch = 8.0f;     // row spacing (longest car 4.70 m + 3.3 m)
constexpr float kGridColumn = 1.75f;      // lateral offset of the two columns from the centre line

}  // namespace hr
