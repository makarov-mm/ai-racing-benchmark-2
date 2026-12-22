// Small check framework shared by all headless tests.
#pragma once

#include <format>
#include <string>
#include <string_view>

#include "sim/simulation.hpp"

namespace kromka::testing {

void openLog(const char* path);
void print(const std::string& text);
void section(std::string_view name);
void check(bool ok, const std::string& text);
void checkRange(double value, double lo, double hi, std::string_view name, std::string_view unit);
int checkCount();
int failureCount();

constexpr int ticks(double seconds) { return int(seconds / kPhysicsStep + 0.5); }

// Test groups, one file each.
void testWater(const Track& track, const CollisionWorld& world);
void testCarContacts(const Track& track, const CollisionWorld& world);
void testRaceRules(const Track& track, const CollisionWorld& world);
void testDrivers(const Track& track, const CollisionWorld& world);
void testReflectionChoice();

}  // namespace kromka::testing
