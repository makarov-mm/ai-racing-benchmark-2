#pragma once
#include "core/Math.h"
#include "core/Types.h"
#include <array>

namespace sc {

// ============================================================================
// Centralized Vehicle, Wet-Water & Surface Tuning Parameters
// All units strictly SI: meters, seconds, kilograms, radians, Newtons, N*m.
// ============================================================================

struct SurfaceGripParams {
    float frictionMult = 1.0f;      // Peak tire friction multiplier
    float slipFalloff = 0.76f;      // Post-peak sliding grip ratio (controls drift feel)
    float rollingResistance = 0.014f;
    float linearDrag = 0.0f;        // Extra off-road drag (gravel/grass resistance)
    float bumpiness = 0.0f;         // Micro-roughness amplitude (for curbs/gravel)
};

struct VehicleParams {
    // Archetype tag
    CarArchetype archetype = CarArchetype::PlayerRed;

    // Physical dimensions (m) & Mass properties (kg, kg*m^2)
    float mass = 1450.0f;
    float length = 4.50f;
    float width = 1.92f;
    float height = 1.29f;
    float wheelbase = 2.66f;        // Front z = +1.33, Rear z = -1.33
    float trackFront = 1.62f;       // x = +-0.81
    float trackRear = 1.64f;        // x = +-0.82
    float cogHeight = 0.46f;        // Center of Gravity height above ground at static ride
    float cogLongitudinalBias = 0.03f; // Slight 51/49 front-mid weight balance (m)

    // Principal moments of inertia in chassis local frame (Ix=pitch, Iy=yaw, Iz=roll)
    Vec3 inertia{2100.0f, 2450.0f, 540.0f};

    // Suspension (independent 4-wheel double wishbone)
    float wheelRadius = 0.34f;
    float wheelWidth = 0.27f;
    float wheelInertia = 1.35f;     // kg*m^2 rotational inertia per wheel
    float suspMountY = 0.14f;       // Strut top mount relative to CoG (+Y)
    float suspRestLength = 0.37f;   // Uncompressed mount-to-hub length (m)
    float suspMinLength = 0.14f;    // Full bump stop length (m)
    float suspSpringFront = 37500.0f; // N/m
    float suspSpringRear  = 34500.0f; // N/m
    float suspDamperBump  = 3300.0f;  // N*s/m
    float suspDamperRebound = 4800.0f;// N*s/m
    float suspBumpStopK   = 180000.0f;// Progressive bump stop stiffness
    float arbFront = 19500.0f;        // Front anti-roll bar N/m
    float arbRear  = 14500.0f;        // Rear anti-roll bar N/m (tuned for controllable oversteer)

    // Tire Model (Combined-Slip Pacejka-inspired curve + friction ellipse)
    float tirePeakMuDry = 1.12f;     // Dry asphalt peak friction coefficient
    float tireLongPeakSlip = 0.13f;  // Longitudinal slip ratio at peak grip
    float tireLatPeakAngle = 0.165f; // Lateral slip angle (rad, ~9.5 deg) at peak grip
    float pacejkaB = 1.35f;          // Shape stiffness factor
    float pacejkaC = 1.55f;          // Peak curve shape (clear peak + controllable falloff)
    float pacejkaE = 0.35f;          // Curvature factor
    float rearLatGripMult = 1.03f;   // Slightly wider rear tires (275 vs 245)
    float loadSensitivity = 0.08f;   // Tire load sensitivity falloff

    // Shared Standing-Water & Hydroplaning Parameters (continuous with Track water depth in mm)
    float waterDampGripLoss = 0.14f;        // Grip loss on damp sheen (dampMask = 1, depth ~0 mm)
    float waterPoolGripLoss = 0.24f;        // Additional static grip loss at 12 mm standing depth
    float hydroplaneStartSpeedMps = 13.0f;  // ~47 km/h onset of speed-dependent partial hydroplaning
    float hydroplaneFullSpeedMps = 45.0f;   // ~162 km/h strong partial hydroplaning
    float hydroplaneRefDepthMm = 8.0f;      // Depth (mm) where hydroplaning sensitivity saturates
    float hydroplaneMaxGripLoss = 0.34f;    // Max extra grip drop from hydroplaning wedge
    float waterMinAsphaltFriction = 0.32f;  // Floor friction so water stays controllable, not zero-friction
    float waterDisplacementDragCd = 0.48f;  // Hydrodynamic splash displacement drag coefficient
    float waterDensityKgM3 = 1000.0f;       // Water density (kg/m^3)
    float tireWetPickRate = 5.0f;           // Rate at which rolling through water wets the tire tread
    float tireDryDistanceM = 48.0f;         // Dry rolling distance (m) for wet tread to dry back to 0
    float tireResidualWetGripLoss = 0.09f;  // Brief residual grip loss while wet tires dry on dry asphalt

    // Powertrain (Naturally Aspirated High-Revving V8, RWD)
    float idleRpm = 900.0f;
    float redlineRpm = 8000.0f;
    float shiftUpRpm = 7550.0f;
    float shiftDownRpm = 3400.0f;
    float shiftDuration = 0.11f;     // Quick dual-clutch shift cut (s)
    float finalDrive = 3.58f;
    float drivetrainEfficiency = 0.89f;
    float engineBrakingTorque = 62.0f; // N*m at high RPM off-throttle
    float lsdLockFactor = 0.42f;     // Rear limited-slip differential torque bias

    // Gear ratios: index 0 = Reverse, 1..6 = Forward gears 1..6
    std::array<float, 7> gearRatios = {-3.15f, 3.45f, 2.24f, 1.58f, 1.21f, 0.96f, 0.79f};

    // Torque curve lookup (RPM -> N*m), ~372 N*m peak @ 5200 RPM, ~222 kW (~298 hp) @ 7200 RPM
    // Calibrated for: 0-100 km/h in ~5.8 s, 100-0 in ~39.5 m, top speed ~245 km/h
    static constexpr int TORQUE_POINTS = 9;
    std::array<float, TORQUE_POINTS> torqueRpm = {
        900.0f, 1800.0f, 2800.0f, 4000.0f, 5200.0f, 6200.0f, 7200.0f, 7800.0f, 8200.0f
    };
    std::array<float, TORQUE_POINTS> torqueNm = {
        228.0f, 280.0f, 322.0f, 355.0f, 372.0f, 350.0f, 298.0f, 248.0f, 115.0f
    };

    float sampleEngineTorque(float rpm) const {
        if (rpm <= torqueRpm.front()) return torqueNm.front();
        if (rpm >= torqueRpm.back()) return 0.0f;
        for (int i = 0; i < TORQUE_POINTS - 1; ++i) {
            if (rpm >= torqueRpm[static_cast<size_t>(i)] && rpm <= torqueRpm[static_cast<size_t>(i + 1)]) {
                float t = (rpm - torqueRpm[static_cast<size_t>(i)]) /
                          (torqueRpm[static_cast<size_t>(i + 1)] - torqueRpm[static_cast<size_t>(i)]);
                return lerpf(torqueNm[static_cast<size_t>(i)], torqueNm[static_cast<size_t>(i + 1)], t);
            }
        }
        return 0.0f;
    }

    // Braking & Handbrake
    float maxBrakeTorqueTotal = 6400.0f; // N*m total across 4 wheels (calibrated for ~39m 100-0)
    float brakeFrontBias = 0.63f;        // 63% front / 37% rear
    float handbrakeRearTorque = 5200.0f; // Locks rear wheels cleanly on demand
    float absSlipThreshold = 0.145f;     // Gentle sports ABS modulation

    // Steering (physical front wheel angle, keyboard-friendly speed sensitivity)
    float maxSteerLowSpeedRad = 34.0f * DEG2RAD;
    float maxSteerHighSpeedRad = 10.5f * DEG2RAD;
    float steerRateRadPerSec = 3.1f;
    float steerReturnRateRadPerSec = 5.4f;
    float counterSteerAssist = 0.28f; // Subtle natural caster/self-aligning feel

    // Aerodynamics
    float airDensity = 1.225f;
    float dragAreaCdA = 0.80f;        // Cd (~0.36) * A (~2.22 m^2) -> balances top speed ~242 km/h
    float downforceClA = 0.24f;       // Subtle sports diffuser & lip downforce
    float drivetrainViscousDrag = 2.6f; // N/(m/s) bearing/gearbox drag

    // Barrier & Car-to-Car collision parameters
    float collisionRestitution = 0.07f;    // Low bounce along guardrails
    float collisionFriction = 0.36f;       // Sliding friction along guardrail/wall
    float carCollisionRestitution = 0.14f; // Realistic damped body-to-body impact
    float carCollisionFriction = 0.28f;    // Side-by-side paint rub friction

    // Surface table indexed by SurfaceType
    std::array<SurfaceGripParams, static_cast<size_t>(SurfaceType::Count)> surfaces = {{
        // DryAsphalt
        {1.00f, 0.78f, 0.014f, 0.0f,  0.000f},
        // WetAsphalt (base fallback; continuous water-depth field scales asphalt grip smoothly)
        {0.72f, 0.68f, 0.016f, 0.3f,  0.000f},
        // Curb (slight rumble & lower peak grip)
        {0.85f, 0.74f, 0.020f, 0.2f,  0.007f},
        // Gravel (loose grip, higher rolling resistance & mild off-road drag)
        {0.56f, 0.72f, 0.042f, 4.0f,  0.004f},
        // Grass (low grip, slippery)
        {0.46f, 0.66f, 0.036f, 3.0f,  0.003f},
        // Rock
        {0.62f, 0.70f, 0.028f, 2.0f,  0.006f},
    }};

    const SurfaceGripParams& surface(SurfaceType s) const {
        size_t idx = static_cast<size_t>(s);
        if (idx >= surfaces.size()) idx = 0;
        return surfaces[idx];
    }

    // Build matched physics parameters for each of the 4 distinct race cars.
    // Powertrain and tire peak grip stay comparable across all 4 cars so AI skill
    // comes strictly from lines, braking, reaction latency, and wet caution — zero cheats.
    static VehicleParams forArchetype(CarArchetype arch) {
        VehicleParams p;
        p.archetype = arch;
        switch (arch) {
            case CarArchetype::PlayerRed:
                // Solara GT-8: Front-mid RWD sports coupe (baseline Round 1 calibration)
                break;

            case CarArchetype::BlueExpert:
                // Apex V10 MR: Low, wide mid-engine sports car
                p.mass = 1440.0f;
                p.length = 4.48f;
                p.width = 2.02f;
                p.height = 1.17f;
                p.wheelbase = 2.68f;
                p.trackFront = 1.68f;
                p.trackRear = 1.70f;
                p.cogHeight = 0.43f;
                p.cogLongitudinalBias = -0.04f; // Mid-rear weight balance
                p.wheelRadius = 0.345f;
                p.inertia = {2050.0f, 2420.0f, 520.0f};
                break;

            case CarArchetype::GreenIntermediate:
                // Verdant GT-S: Long-hood, long-wheelbase fastback GT
                p.mass = 1465.0f;
                p.length = 4.66f;
                p.width = 1.90f;
                p.height = 1.32f;
                p.wheelbase = 2.76f;
                p.trackFront = 1.60f;
                p.trackRear = 1.62f;
                p.cogHeight = 0.47f;
                p.cogLongitudinalBias = 0.05f;
                p.wheelRadius = 0.345f;
                p.inertia = {2240.0f, 2600.0f, 560.0f};
                break;

            case CarArchetype::YellowRookie:
                // Volta RS-H: Compact, upright performance hatchback (short overhang, tall roof)
                p.mass = 1425.0f;
                p.length = 4.12f;
                p.width = 1.84f;
                p.height = 1.44f;
                p.wheelbase = 2.54f;
                p.trackFront = 1.56f;
                p.trackRear = 1.56f;
                p.cogHeight = 0.49f;
                p.cogLongitudinalBias = 0.05f;
                p.wheelRadius = 0.33f;
                p.inertia = {1920.0f, 2220.0f, 565.0f};
                break;

            default:
                break;
        }
        return p;
    }
};

} // namespace sc
