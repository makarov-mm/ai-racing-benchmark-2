#pragma once
// ============================================================================
// Centralized Vehicle, Water, Surface & AI Skill Configuration — Costa Veloce
// All physical quantities in SI: meters, seconds, kilograms, radians, N, N*m.
// ============================================================================

#include "core/Math.h"
#include <cstdint>

namespace cv {

enum class SurfaceType : uint8_t {
    DryAsphalt = 0,
    WetAsphalt = 1,
    Curb       = 2,
    Gravel     = 3,
    Grass      = 4,
    Airborne   = 5
};

struct SurfaceProperties {
    const char* name          = "Dry Asphalt";
    float frictionMu          = 1.05f;   // Peak tire friction multiplier (dry baseline)
    float lateralStiffScale   = 1.00f;   // Cornering stiffness multiplier
    float rollingResistance   = 0.013f;  // Rolling drag coefficient C_rr
    float bumpAmplitudeM      = 0.0f;    // High-freq surface roughness (curbs/gravel)
    float bumpSpatialFreq     = 0.0f;
};

inline SurfaceProperties getSurfaceProperties(SurfaceType s) {
    switch (s) {
        case SurfaceType::DryAsphalt:
            return {"Dry Asphalt", 1.05f, 1.00f, 0.013f, 0.000f, 0.0f};
        case SurfaceType::WetAsphalt:
            return {"Wet Asphalt", 0.82f, 0.89f, 0.016f, 0.000f, 0.0f};
        case SurfaceType::Curb:
            return {"Curb",        0.98f, 0.94f, 0.019f, 0.013f, 11.5f};
        case SurfaceType::Gravel:
            return {"Gravel",      0.64f, 0.72f, 0.070f, 0.010f, 8.0f};
        case SurfaceType::Grass:
            return {"Grass",       0.52f, 0.65f, 0.048f, 0.008f, 5.5f};
        case SurfaceType::Airborne:
        default:
            return {"Airborne",    0.00f, 0.00f, 0.000f, 0.000f, 0.0f};
    }
}

// Four distinct vehicle body archetypes (distinct silhouettes, wheelbases, hulls, lighting & wheels)
enum class CarArchetype : uint8_t {
    PlayerRedCoupe     = 0, // Aurelia V6RS — Glossy deep red sports coupe
    BlueMidEngine      = 1, // Tempesta MR-X — Low wide cobalt-blue mid-engine sports car
    GreenFastbackGT    = 2, // Maranello GT4 — Long-hood emerald-green fastback GT
    YellowHotHatch     = 3, // Fulmine RS3 — Compact upright racing-yellow performance hatchback
    Count              = 4
};

struct CarArchetypeSpec {
    CarArchetype archetype      = CarArchetype::PlayerRedCoupe;
    const char*  driverLabel    = "Player";
    const char*  carModelName   = "Aurelia V6RS";
    const char*  plateText      = "CV-26RS";
    Vec3         paintColorLin  {0.72f, 0.055f, 0.075f};
    Vec3         hudMarkerColor {0.96f, 0.22f,  0.18f};

    // Fitted physical & geometric dimensions (meters)
    float bodyLengthM   = 4.52f;
    float bodyWidthM    = 1.90f;
    float bodyHeightM   = 1.29f;
    float wheelbaseM    = 2.65f;
    float frontTrackM   = 1.62f;
    float rearTrackM    = 1.64f;
    float frontAxleZ    = -1.30f;
    float rearAxleZ     =  1.35f;
    float hullHalfWidth = 0.93f;
    float hullHalfHeight= 0.51f;
    float hullCenterY   = 0.17f;
    float hullHalfLength= 2.24f;
};

inline CarArchetypeSpec getCarArchetypeSpec(CarArchetype arch) {
    switch (arch) {
        case CarArchetype::PlayerRedCoupe:
            return {
                CarArchetype::PlayerRedCoupe, "Player", "Aurelia V6RS", "CV-26RS",
                Vec3(0.72f, 0.050f, 0.070f), Vec3(0.98f, 0.24f, 0.18f),
                4.52f, 1.90f, 1.29f, 2.65f, 1.62f, 1.64f, -1.30f, 1.35f,
                0.93f, 0.51f, 0.17f, 2.24f
            };
        case CarArchetype::BlueMidEngine:
            return {
                CarArchetype::BlueMidEngine, "Blue (Expert)", "Tempesta MR-X", "MR-01EX",
                Vec3(0.045f, 0.20f, 0.78f), Vec3(0.24f, 0.62f, 1.00f),
                4.44f, 1.98f, 1.15f, 2.62f, 1.68f, 1.72f, -1.33f, 1.29f,
                0.97f, 0.45f, 0.12f, 2.20f
            };
        case CarArchetype::GreenFastbackGT:
            return {
                CarArchetype::GreenFastbackGT, "Green (Interm.)", "Maranello GT4", "GT-02EM",
                Vec3(0.038f, 0.44f, 0.19f), Vec3(0.22f, 0.88f, 0.46f),
                4.66f, 1.88f, 1.31f, 2.72f, 1.60f, 1.63f, -1.38f, 1.34f,
                0.92f, 0.52f, 0.18f, 2.31f
            };
        case CarArchetype::YellowHotHatch:
        default:
            return {
                CarArchetype::YellowHotHatch, "Yellow (Rookie)", "Fulmine RS3", "RS-03YL",
                Vec3(0.92f, 0.68f, 0.03f), Vec3(1.00f, 0.84f, 0.14f),
                4.12f, 1.83f, 1.44f, 2.54f, 1.57f, 1.57f, -1.27f, 1.27f,
                0.90f, 0.57f, 0.24f, 2.04f
            };
    }
}

// Documented AI Skill Profiles (Section 5: skill separated strictly from vehicle power/grip!)
enum class AiSkillTier : uint8_t {
    ExpertBlue        = 0,
    IntermediateGreen = 1,
    RookieYellow      = 2
};

struct AiSkillConfig {
    AiSkillTier tier                      = AiSkillTier::IntermediateGreen;
    const char* name                      = "Green";
    float       cornerSpeedFraction       = 0.91f; // Fraction of estimated safe physical corner speed
    float       extraBrakeMarginAt100M    = 7.0f;  // Extra braking safety margin at 100 km/h (meters)
    float       decisionLatencyS          = 0.20f; // Perception/planning buffer delay (seconds)
    float       typicalLateralVariationM  = 0.20f; // Low-frequency seeded wander amplitude (meters)
    float       throttleExitAggression    = 0.90f; // Smoothness vs urgency on corner exit
    float       puddleAvoidanceWeight     = 0.60f; // Tendency to take drier line around standing pools
    float       overtakeConfidence        = 0.72f; // Readiness to commit to clean passing corridor
};

inline AiSkillConfig getAiSkillConfig(AiSkillTier tier) {
    switch (tier) {
        case AiSkillTier::ExpertBlue:
            return {AiSkillTier::ExpertBlue,        "Blue",   0.97f,  2.0f, 0.10f, 0.08f, 0.98f, 0.92f, 0.92f};
        case AiSkillTier::IntermediateGreen:
            return {AiSkillTier::IntermediateGreen, "Green",  0.91f,  7.0f, 0.20f, 0.20f, 0.90f, 0.60f, 0.72f};
        case AiSkillTier::RookieYellow:
        default:
            return {AiSkillTier::RookieYellow,      "Yellow", 0.84f, 14.0f, 0.32f, 0.38f, 0.80f, 0.25f, 0.48f};
    }
}

struct VehicleConfig {
    // Fixed simulation timestep (120 Hz)
    static constexpr float kFixedDt = 1.0f / 120.0f;
    static constexpr int   kMaxSubstepsPerFrame = 12;

    // Dimensions & Mass (comparable engine performance & tire quality across all 4 cars;
    // geometric hull/wheelbase fitted per CarArchetype via applyArchetype)
    float massKg               = 1450.0f;
    float bodyLengthM          = 4.52f;
    float bodyWidthM           = 1.90f;
    float bodyHeightM          = 1.29f;
    float wheelbaseM           = 2.65f;
    float frontTrackM          = 1.62f;
    float rearTrackM           = 1.64f;

    // Local chassis coordinates (+X right, +Y up, -Z forward; origin at CoM, 0.48 m above flat road)
    float frontAxleZ           = -1.30f;
    float rearAxleZ            =  1.35f;
    float strutMountY          =  0.00f;
    float forceAppHeightOffset =  0.14f;

    // Principal moments of inertia in body frame (kg * m^2)
    float inertiaPitchXX       = 2380.0f;
    float inertiaYawYY         = 2580.0f;
    float inertiaRollZZ        = 640.0f;

    // Collision OBB in body frame (relative to CoM)
    float hullHalfWidth        = 0.93f;
    float hullHalfHeight       = 0.51f;
    float hullCenterY          = 0.17f;
    float hullHalfLength       = 2.24f;

    // Wheel & Suspension
    float wheelRadiusM         = 0.335f;
    float wheelWidthM          = 0.265f;
    float wheelInertiaKgM2     = 1.25f;
    float suspRestLengthM      = 0.23f;
    float suspMaxCompM         = 0.12f;
    float suspMaxDroopM        = 0.09f;
    float springFrontNPerM     = 41000.0f;
    float springRearNPerM      = 43000.0f;
    float damperBumpNsPerM     = 4200.0f;
    float damperReboundNsPerM  = 5400.0f;
    float antiRollFrontNPerM   = 13500.0f;
    float antiRollRearNPerM    = 11500.0f;

    // Steering
    float maxSteerLowSpeedRad  = 0.48f;
    float maxSteerHighSpeedRad = 0.095f;
    float steerSpeedRefMps     = 17.5f;
    float steerRateRadPerSec   = 2.60f;
    float steerReturnRadPerSec = 4.50f;
    float steerCounterRadPerSec= 7.20f;
    float casterSelfAlignGain  = 0.92f;
    float rearLateralGripBias  = 1.14f;

    // Pacejka-like tire curve parameters
    float tireLongB            = 11.5f;
    float tireLongC            = 1.48f;
    float tireLongE            = 0.32f;
    float tireLatBFront        = 9.8f;
    float tireLatBRear         = 9.5f;
    float tireLatC             = 1.42f;
    float tireLatE             = 0.28f;
    float tireLoadSensitivity  = 0.000018f;

    // Standing Water, Wet Tire Film & Progressive Partial Hydroplaning Model
    float dampFilmGripMu       = 0.84f;  // Grip on damp asphalt film (0.2-1.2 mm)
    float deepPoolMinGripMu    = 0.40f;  // Minimum grip under high-speed partial hydroplaning (10-12 mm)
    float hydroplaneOnsetMps   = 11.0f;  // ~40 km/h onset of dynamic water wedge in deep pools
    float hydroplaneFullMps    = 46.0f;  // ~165 km/h strong partial hydroplaning
    float waterDisplacementDrag= 145.0f; // Hydrodynamic drag factor N per (meter_depth * (m/s)^2)
    float tireWetRatePerSec    = 7.5f;   // Rate tire tread saturates in water
    float tireDryBasePerSec    = 0.14f;  // Baseline drying rate on dry pavement
    float tireDryPerMeter      = 0.016f; // Distance-driven tread water shedding (~45 m drying trail)

    // Engine & 6-Speed Automatic + Reverse (RWD, identical powertrain class across competitors)
    float idleRpm              = 1000.0f;
    float redlineRpm           = 7200.0f;
    float limiterRpm           = 7600.0f;
    float upshiftRpm           = 7050.0f;
    float downshiftRpm         = 3550.0f;
    float shiftCutDurationS    = 0.11f;
    float clutchFullEngageRpm  = 2350.0f;
    float engineBrakingNm      = 58.0f;
    float finalDriveRatio      = 3.48f;
    float drivelineEfficiency  = 0.91f;
    float lsdLockingGain       = 48.0f;
    float gearRatios[8]        = {
        -3.38f, // [0] = Reverse
         0.00f, // [1] = Neutral
         3.42f, // [2] = 1st
         2.24f, // [3] = 2nd
         1.64f, // [4] = 3rd
         1.28f, // [5] = 4th
         1.04f, // [6] = 5th
         0.86f  // [7] = 6th
    };

    // Braking & Handbrake
    float maxBrakeTorqueFrontNm = 2320.0f;
    float maxBrakeTorqueRearNm  = 1300.0f;
    float handbrakeTorqueRearNm = 3800.0f;

    // Aerodynamics
    float aeroDragCdA          = 0.96f;
    float aeroDownforceClA     = 0.34f;

    // Barrier & Car-to-Car Collision
    float wallRestitution      = 0.10f;
    float wallFrictionMu       = 0.28f;
    float carRestitution       = 0.14f;
    float carFrictionMu        = 0.24f;

    void applyArchetypeGeometry(CarArchetype arch) {
        CarArchetypeSpec s = getCarArchetypeSpec(arch);
        bodyLengthM    = s.bodyLengthM;
        bodyWidthM     = s.bodyWidthM;
        bodyHeightM    = s.bodyHeightM;
        wheelbaseM     = s.wheelbaseM;
        frontTrackM    = s.frontTrackM;
        rearTrackM     = s.rearTrackM;
        frontAxleZ     = s.frontAxleZ;
        rearAxleZ      = s.rearAxleZ;
        hullHalfWidth  = s.hullHalfWidth;
        hullHalfHeight = s.hullHalfHeight;
        hullCenterY    = s.hullCenterY;
        hullHalfLength = s.hullHalfLength;
    }

    float evaluateEngineTorqueNm(float rpm) const {
        if (rpm >= limiterRpm) return 0.0f;
        float limiterScale = 1.0f;
        if (rpm > redlineRpm) {
            limiterScale = 1.0f - (rpm - redlineRpm) / (limiterRpm - redlineRpm);
        }
        float r = rpm;
        float torque = 250.0f;
        if (r <= 2000.0f) {
            float t = (r - 1000.0f) / 1000.0f;
            torque = 250.0f + 110.0f * (t < 0.0f ? 0.0f : t);
        } else if (r <= 4200.0f) {
            float t = (r - 2000.0f) / 2200.0f;
            torque = 360.0f + 78.0f * t;
        } else if (r <= 5800.0f) {
            torque = 438.0f;
        } else {
            float t = (r - 5800.0f) / 1800.0f;
            torque = 438.0f - 85.0f * t;
        }
        return torque * limiterScale;
    }
};

} // namespace cv
