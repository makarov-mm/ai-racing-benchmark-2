// Skill of the computer drivers. All of them drive the same vehicle model with the same grip, power and rules;
// everything that separates them is listed here.
#pragma once

#include <string_view>

namespace kromka {

struct DriverProfile {
    std::string_view name;
    double cornerSpeed;      // fraction of the estimated safe corner speed
    double brakingMargin;    // m, braking starts earlier by this distance at 100 km/h
    double latency;          // s between seeing other cars and deciding
    double lineVariation;    // m, typical slow wandering around the line
    double brakeUse;         // share of the available deceleration in the braking plan
    double throttleCaution;  // rad of slide angle at which the throttle is released
    double lineShare;        // how much of the road width the line uses, 1 is everything the line offers
    double sideClearance;    // m kept to a car alongside
    double passMargin;       // m/s of speed advantage before a pass is tried
    double puddleDepth;      // mm of water on the line that the driver accepts
    double mistakeChance;    // per corner
    double mistakeSize;      // m of the line error, braking is late by ten times as much
    double reaction;         // s after GO
};

// The brief gave 0.97 / 0.91 / 0.84 for the corner speed, 2 / 7 / 14 m, 0.10 / 0.20 / 0.32 s and 0.08 / 0.20 / 0.38 m.
inline constexpr DriverProfile kExpert{"Expert", 0.97, 2, 0.10, 0.08, 0.95, 0.24, 1.00, 0.45, 1.0, 4.5, 0.01, 0.4, 0.16};
inline constexpr DriverProfile kIntermediate{"Intermediate", 0.91, 7, 0.20, 0.20, 0.88, 0.19, 0.96, 0.60, 1.6, 3.0, 0.03, 0.6, 0.24};
inline constexpr DriverProfile kRookie{"Rookie", 0.84, 14, 0.32, 0.38, 0.78, 0.14, 0.88, 0.80, 2.4, 1.6, 0.09, 0.9, 0.36};
// Replaces the human in automated races and benchmarks.
inline constexpr DriverProfile kTestDriver{"Test driver", 0.94, 4, 0.12, 0.12, 0.92, 0.21, 0.98, 0.50, 1.2, 3.5, 0.0, 0.0, 0.22};

}  // namespace kromka
