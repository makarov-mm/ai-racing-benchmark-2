#pragma once
#include "core/Types.h"

namespace sc {

// ============================================================================
// Centralized AI Skill & Behavior Configuration
// Starting parameters match Round 2 specification, tuned on the full Costa
// Solare circuit so Expert (Blue) < Intermediate (Green) < Rookie (Yellow)
// solely through racing line, braking margins, latency, and wet caution.
// ============================================================================

struct AiSkillProfile {
    const char* label = "Expert";
    float cornerSpeedFraction = 0.97f;   // Target fraction of physics corner-speed limit
    float extraBrakeMarginAt100M = 2.0f; // Extra braking margin (m) at 100 km/h
    float decisionLatencySec = 0.10f;    // Strategic decision reaction delay (s)
    float lateralVariationM = 0.08f;     // Slowly varying seeded line inaccuracy (m)
    float puddleAvoidBias = 0.85f;       // 0..1 preference for drier racing line around deep puddles
    float wetSpeedCaution = 0.96f;       // Multiplier on wet corner speed limit
    float maxThrottleFrac = 1.00f;       // Straight-line throttle commitment
    float apexCommitment = 0.86f;        // How closely the racing line hugs corner apexes
    float passCommitment = 0.85f;        // Willingness to attempt clean passes on straights/exits
};

inline AiSkillProfile aiProfileForArchetype(CarArchetype arch) {
    AiSkillProfile p;
    switch (arch) {
        case CarArchetype::BlueExpert:
            p.label = "Blue (Expert)";
            p.cornerSpeedFraction = 0.97f;
            p.extraBrakeMarginAt100M = 2.0f;
            p.decisionLatencySec = 0.10f;
            p.lateralVariationM = 0.08f;
            p.puddleAvoidBias = 0.90f;
            p.wetSpeedCaution = 0.96f;
            p.maxThrottleFrac = 1.00f;
            p.apexCommitment = 0.92f;
            p.passCommitment = 0.88f;
            break;

        case CarArchetype::GreenIntermediate:
            p.label = "Green (Intermediate)";
            p.cornerSpeedFraction = 0.91f;
            p.extraBrakeMarginAt100M = 7.0f;
            p.decisionLatencySec = 0.20f;
            p.lateralVariationM = 0.20f;
            p.puddleAvoidBias = 0.55f;
            p.wetSpeedCaution = 0.88f;
            p.maxThrottleFrac = 0.92f;
            p.apexCommitment = 0.58f;
            p.passCommitment = 0.68f;
            break;

        case CarArchetype::YellowRookie:
            p.label = "Yellow (Rookie)";
            p.cornerSpeedFraction = 0.84f;
            p.extraBrakeMarginAt100M = 14.0f;
            p.decisionLatencySec = 0.32f;
            p.lateralVariationM = 0.38f;
            p.puddleAvoidBias = 0.20f;
            p.wetSpeedCaution = 0.80f;
            p.maxThrottleFrac = 0.81f;
            p.apexCommitment = 0.22f;
            p.passCommitment = 0.45f;
            break;

        case CarArchetype::PlayerRed:
        default:
            // Used when simulating a physics-driven test driver in automated race tests / benchmarks
            p.label = "Test Driver";
            p.cornerSpeedFraction = 0.95f;
            p.extraBrakeMarginAt100M = 4.0f;
            p.decisionLatencySec = 0.12f;
            p.lateralVariationM = 0.10f;
            p.puddleAvoidBias = 0.78f;
            p.wetSpeedCaution = 0.94f;
            p.maxThrottleFrac = 0.97f;
            p.apexCommitment = 0.80f;
            p.passCommitment = 0.78f;
            break;
    }
    return p;
}

} // namespace sc
