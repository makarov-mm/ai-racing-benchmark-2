#include "core/Math.h"
#include "core/Types.h"
#include "track/Track.h"
#include "physics/VehiclePhysics.h"
#include "game/AiConfig.h"
#include "game/AiDriver.h"
#include "game/RaceManager.h"
#include "effects/EffectsSystem.h"
#include "render/RtPolicy.h"

#include <iostream>
#include <iomanip>
#include <sstream>
#include <cmath>
#include <string>
#include <vector>
#include <algorithm>
#include <array>

using namespace sc;

namespace {

int gPassed = 0;
int gFailed = 0;

bool check(bool cond, const std::string& name, const std::string& detail) {
    if (cond) {
        ++gPassed;
        std::cout << "  [PASS] " << name << "  (" << detail << ")\n";
        return true;
    } else {
        ++gFailed;
        std::cout << "  [FAIL] " << name << "  (" << detail << ")\n";
        return false;
    }
}

std::string fmt(double v, int prec = 2) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(prec) << v;
    return oss.str();
}

// ============================================================================
// 1. Track Geometry, Seam Continuity, Elevation, Wet Zones & Self-Intersection
// ============================================================================
void testTrackGeometry(const Track& track) {
    const auto& d = track.diagnostics();
    check(d.totalLength >= 2000.0f && d.totalLength <= 3000.0f,
          "Track length in 2-3 km", "length=" + fmt(d.totalLength, 1) + " m");
    check(d.elevationSpan >= 35.0f && d.elevationSpan <= 60.0f,
          "Track elevation span 35-60 m",
          "min=" + fmt(d.minElevation, 1) + "m, max=" + fmt(d.maxElevation, 1) + "m, span=" + fmt(d.elevationSpan, 1) + "m");
    check(d.seamPosError < 0.08f && d.seamTangentDot > 0.999f && d.seamNormalDot > 0.999f,
          "Closed spline seam continuity",
          "posErr=" + fmt(d.seamPosError, 4) + "m, tanDot=" + fmt(d.seamTangentDot, 5) + ", upDot=" + fmt(d.seamNormalDot, 5));
    check(d.minInnerEdgeFactor > 0.35f,
          "Inner road edge non-folding", "minInnerFactor=" + fmt(d.minInnerEdgeFactor, 3));
    check(!d.hasSelfIntersection,
          "Zero track self-intersections", "minNonAdjDist=" + fmt(d.minNonAdjacentDist, 1) + " m");
    check(track.brakingMarkers().size() == 3 &&
          track.brakingMarkers()[0].meters == 150 &&
          track.brakingMarkers()[1].meters == 100 &&
          track.brakingMarkers()[2].meters == 50,
          "Hairpin 150/100/50m braking markers",
          "count=" + std::to_string(track.brakingMarkers().size()));
    check(track.galleryEndS() - track.galleryStartS() > 80.0f,
          "Cliffside covered gallery present",
          "length=" + fmt(track.galleryEndS() - track.galleryStartS(), 1) + " m");

    // Verify >= 6 distinct wet zones with standing depths 2..12 mm and dry stretches between them
    float maxDepthSeen = 0.0f;
    int drySamples = 0, wetSamples = 0;
    for (int i = 0; i < 200; ++i) {
        float s = (static_cast<float>(i) / 200.0f) * track.totalLength();
        float maxLatD = 0.0f;
        for (float lat = -4.0f; lat <= 4.0f; lat += 1.0f) {
            maxLatD = std::max(maxLatD, track.evalWaterDepthMm(s, lat));
        }
        maxDepthSeen = std::max(maxDepthSeen, maxLatD);
        if (maxLatD < 0.05f) ++drySamples;
        else if (maxLatD >= 2.0f) ++wetSamples;
    }
    check(track.wetZones().size() >= 6 && maxDepthSeen >= 8.0f && maxDepthSeen <= 12.2f &&
          drySamples > 100 && wetSamples >= 12,
          "Shared water-depth field (>=6 wet zones, 2-12mm depth, dry stretches)",
          "zones=" + std::to_string(track.wetZones().size()) + ", peakDepth=" + fmt(maxDepthSeen, 1) +
          "mm, dryStations=" + std::to_string(drySamples) + "/200");
}

// ============================================================================
// 2. Car Stability at Rest & 4-Car Grid Restraint During Countdown
// ============================================================================
void testCarStabilityAndGridHold(const Track& mainTrack) {
    Track flat;
    flat.buildFlatTestStrip(600.0f, 24.0f, SurfaceType::DryAsphalt);

    VehiclePhysics car;
    car.init();
    car.reset({0.0f, 0.0f, 50.0f}, {0.0f, 0.0f, 1.0f}, {0.0f, 1.0f, 0.0f});
    Vec3 startPos = car.position();

    ControlInput idle{};
    bool anyNaN = false;
    for (int i = 0; i < 120 * 5; ++i) {
        car.step(flat, idle, false, VehiclePhysics::FIXED_DT);
        if (car.hasNaN()) anyNaN = true;
    }
    float drift = length(car.position() - startPos);
    check(!anyNaN && drift < 0.08f && car.speedMps() < 0.05f,
          "Stability at rest on flat road (5s)",
          "drift=" + fmt(drift, 4) + "m, speed=" + fmt(car.speedMps(), 4) + "m/s");

    // 4-car staggered grid countdown hold check
    RaceManager race;
    race.init(mainTrack, "");
    race.startNewRace(mainTrack, GameMode::Race, 42ULL);

    std::array<Vec3, 4> gridPos{};
    float minCarGap = 1e9f;
    for (int i = 0; i < 4; ++i) {
        gridPos[static_cast<size_t>(i)] = race.car(i).position();
        for (int j = i + 1; j < 4; ++j) {
            minCarGap = std::min(minCarGap, length(race.car(i).position() - race.car(j).position()));
        }
    }

    ControlInput revInput{};
    revInput.throttle = true;
    for (int i = 0; i < 120 * 2; ++i) {
        race.stepFixed(mainTrack, revInput, VehiclePhysics::FIXED_DT);
        for (int c = 0; c < 4; ++c) if (race.car(c).hasNaN()) anyNaN = true;
    }
    float maxGridDrift = 0.0f;
    for (int i = 0; i < 4; ++i) {
        maxGridDrift = std::max(maxGridDrift, length(race.car(i).position() - gridPos[static_cast<size_t>(i)]));
    }
    check(!anyNaN && maxGridDrift < 0.002f && race.playerCar().engineRpm() > 3500.0f && minCarGap > 6.0f &&
          race.racer(3).rank == 1 && race.racer(2).rank == 2 && race.racer(1).rank == 3 && race.racer(0).rank == 4,
          "4-car staggered grid restraint & starting order (P1 YLW..P4 YOU)",
          "maxDrift=" + fmt(maxGridDrift, 5) + "m, minGap=" + fmt(minCarGap, 2) +
          "m, playerRPM=" + fmt(race.playerCar().engineRpm(), 0));
}

// ============================================================================
// 3. Straight-Line Performance Calibration (0-100, 100-0, Top Speed)
// ============================================================================
void testPerformanceCalibration() {
    Track strip;
    strip.buildFlatTestStrip(5500.0f, 24.0f, SurfaceType::DryAsphalt);

    VehiclePhysics car;
    car.init(VehicleParams::forArchetype(CarArchetype::PlayerRed));
    car.reset({0.0f, 0.0f, 10.0f}, {0.0f, 0.0f, 1.0f}, {0.0f, 1.0f, 0.0f});

    ControlInput idle{};
    for (int i = 0; i < 30; ++i) car.step(strip, idle, false);

    ControlInput gas{};
    gas.throttle = true;
    float timeTo100 = -1.0f;
    float maxSpeedKmh = 0.0f;
    bool anyNaN = false;

    for (int step = 1; step <= 120 * 50; ++step) {
        car.step(strip, gas, false);
        if (car.hasNaN()) anyNaN = true;
        float spd = car.speedKmh();
        if (spd > maxSpeedKmh) maxSpeedKmh = spd;
        if (timeTo100 < 0.0f && spd >= 100.0f) {
            timeTo100 = static_cast<float>(step) * VehiclePhysics::FIXED_DT;
        }
    }

    check(!anyNaN && timeTo100 >= 5.0f && timeTo100 <= 7.0f,
          "0-100 km/h acceleration (target 5.0-7.0 s)",
          "measured=" + fmt(timeTo100, 2) + " s");
    check(!anyNaN && maxSpeedKmh >= 220.0f && maxSpeedKmh <= 260.0f,
          "Top speed on flat dry strip (target 220-260 km/h)",
          "measured=" + fmt(maxSpeedKmh, 1) + " km/h");

    // 100-0 km/h braking distance
    car.reset({0.0f, 0.0f, 10.0f}, {0.0f, 0.0f, 1.0f}, {0.0f, 1.0f, 0.0f});
    for (int i = 0; i < 30; ++i) car.step(strip, idle, false);
    for (int step = 0; step < 120 * 12; ++step) {
        car.step(strip, gas, false);
        if (car.speedKmh() >= 100.0f) break;
    }
    float speedAtBrakeStart = car.speedKmh();
    Vec3 brakeStartPos = car.position();
    ControlInput brake{};
    brake.brake = true;
    for (int step = 0; step < 120 * 10; ++step) {
        car.step(strip, brake, false);
        if (car.hasNaN()) anyNaN = true;
        if (car.forwardSpeedMps() <= 0.15f) break;
    }
    float brakeDist = length(car.position() - brakeStartPos);
    check(!anyNaN && brakeDist >= 35.0f && brakeDist <= 45.0f,
          "100-0 km/h braking distance (target 35-45 m)",
          "startSpd=" + fmt(speedAtBrakeStart, 1) + " km/h, dist=" + fmt(brakeDist, 2) + " m");
}

// ============================================================================
// 4. Water Physics: Dry vs Damp vs Pooled Braking, Split-Grip Yaw, Drying, Spray
// ============================================================================
void testWetPhysicsAndSpray() {
    auto measureBraking80 = [](SurfaceType surf, float waterMm, float& outStartKmh) -> float {
        Track strip;
        strip.buildFlatTestStrip(1600.0f, 24.0f, surf, waterMm);
        VehiclePhysics car;
        car.init();
        car.reset({0.0f, 0.0f, 10.0f}, {0.0f, 0.0f, 1.0f}, {0.0f, 1.0f, 0.0f});
        ControlInput gas{};
        gas.throttle = true;
        for (int s = 0; s < 120 * 14; ++s) {
            car.step(strip, gas, false);
            if (car.speedKmh() >= 80.0f) break;
        }
        outStartKmh = car.speedKmh();
        Vec3 p0 = car.position();
        ControlInput brk{};
        brk.brake = true;
        for (int s = 0; s < 120 * 14; ++s) {
            car.step(strip, brk, false);
            if (car.forwardSpeedMps() <= 0.2f) break;
        }
        return length(car.position() - p0);
    };

    float sDry = 0, sDamp = 0, sPool = 0, sGrv = 0, sGrs = 0;
    float dDry    = measureBraking80(SurfaceType::DryAsphalt, 0.0f, sDry);
    float dDamp   = measureBraking80(SurfaceType::WetAsphalt, 1.0f, sDamp);
    float dPool   = measureBraking80(SurfaceType::WetAsphalt, 9.5f, sPool);
    float dGravel = measureBraking80(SurfaceType::Gravel, 0.0f, sGrv);
    float dGrass  = measureBraking80(SurfaceType::Grass, 0.0f, sGrs);

    check(dDry < dDamp && dDamp < dPool && dDry < dGravel && dDry < dGrass,
          "80-0 km/h braking order: dry < damp (1mm) < pooled (9.5mm) + gravel/grass",
          "dry=" + fmt(dDry, 1) + "m, damp=" + fmt(dDamp, 1) + "m, pool=" + fmt(dPool, 1) +
          "m, gravel=" + fmt(dGravel, 1) + "m, grass=" + fmt(dGrass, 1) + "m");

    // Split-grip one-sided puddle entry: right wheels in 10mm puddle, left wheels on dry asphalt!
    // Right-side hydrodynamic water drag pulls nose right (negative RH yaw rate) through tire forces!
    Track splitStrip;
    // Note: in flat strip, right = (-1,0,0), so +lateral = negative X!
    splitStrip.buildWetPatchTestStrip(1200.0f, 180.0f, 340.0f, 0.05f, 6.0f, 10.0f);
    VehiclePhysics splitCar;
    splitCar.init();
    splitCar.reset({0.0f, 0.0f, 10.0f}, {0.0f, 0.0f, 1.0f}, {0.0f, 1.0f, 0.0f});
    ControlInput gas{}; gas.throttle = true;
    float maxYawRightSplit = 0.0f;
    float maxRightWater = 0.0f, maxLeftWater = 0.0f;
    float maxRightDrag = 0.0f;
    for (int s = 0; s < 120 * 10; ++s) {
        splitCar.step(splitStrip, gas, false);
        float z = splitCar.position().z;
        if (z > 184.0f && z < 230.0f) {
            // Check left water only while car center is still near road centerline (before asymmetric yaw pulls car right!)
            if (std::fabs(splitCar.position().x) < 0.35f) {
                maxRightWater = std::max(maxRightWater, std::max(splitCar.wheels()[1].waterDepthMm, splitCar.wheels()[3].waterDepthMm));
                maxLeftWater  = std::max(maxLeftWater,  std::max(splitCar.wheels()[0].waterDepthMm, splitCar.wheels()[2].waterDepthMm));
            }
            maxRightDrag  = std::max(maxRightDrag,  splitCar.wheels()[1].waterDragForce + splitCar.wheels()[3].waterDragForce);
            maxYawRightSplit = std::max(maxYawRightSplit, -splitCar.angularVelocity().y);
            if (splitCar.speedKmh() > 120.0f) gas.throttle = false;
        }
        if (z > 245.0f) break;
    }
    check(!splitCar.hasNaN() && maxRightWater > 8.0f && maxLeftWater < 0.2f &&
          maxRightDrag > 300.0f && maxYawRightSplit > 0.04f,
          "One-sided split-grip puddle produces real asymmetric drag & yaw response",
          "rightDepth=" + fmt(maxRightWater, 1) + "mm, leftDepth=" + fmt(maxLeftWater, 1) +
          "mm, rightDrag=" + fmt(maxRightDrag, 0) + "N, yawRight=" + fmt(maxYawRightSplit, 3) + "rad/s");

    // Water exit drying & recovery test: drive through puddle [120..220m] onto dry [220..360m]
    Track exitStrip;
    exitStrip.buildWetPatchTestStrip(900.0f, 120.0f, 220.0f, -10.0f, 10.0f, 9.0f);
    VehiclePhysics dryCar;
    dryCar.init();
    dryCar.reset({0.0f, 0.0f, 10.0f}, {0.0f, 0.0f, 1.0f}, {0.0f, 1.0f, 0.0f});
    EffectsSystem fx;
    float wetnessAtExit = 0.0f, wetnessAfter60m = 1.0f;
    uint32_t skidsBeforeExit = 0, skidsAfterExit = 0;
    uint64_t smokeAtPuddleEntry = 0, smokeAtPuddleExit = 0;
    bool recordedEntry = false;
    ControlInput cruise{}; cruise.throttle = true;
    for (int s = 0; s < 120 * 20; ++s) {
        if (dryCar.speedKmh() > 95.0f) cruise.throttle = false;
        else if (dryCar.speedKmh() < 85.0f) cruise.throttle = true;
        dryCar.step(exitStrip, cruise, false);
        fx.updateCar(exitStrip, 0, dryCar, VehiclePhysics::FIXED_DT);
        fx.simulateParticles(VehiclePhysics::FIXED_DT);
        float z = dryCar.position().z;
        if (z >= 122.0f && !recordedEntry) {
            smokeAtPuddleEntry = fx.telemetry().totalSmokeEmitted;
            recordedEntry = true;
        }
        if (z >= 220.0f && z < 224.0f && wetnessAtExit == 0.0f) {
            wetnessAtExit = dryCar.wheels()[2].tireWetness;
            skidsBeforeExit = fx.activeSkidQuads();
            smokeAtPuddleExit = fx.telemetry().totalSmokeEmitted;
        }
        if (z >= 285.0f) {
            wetnessAfter60m = dryCar.wheels()[2].tireWetness;
            skidsAfterExit = fx.activeSkidQuads();
            break;
        }
    }
    check(wetnessAtExit > 0.7f && wetnessAfter60m < 0.15f && skidsAfterExit > skidsBeforeExit &&
          fx.telemetry().totalSprayFanEmitted > 10 &&
          fx.telemetry().totalSpraySheetEmitted > 10 &&
          fx.telemetry().totalSprayMistEmitted > 5 &&
          fx.telemetry().totalWakeEmitted > 5 &&
          (smokeAtPuddleExit - smokeAtPuddleEntry) == 0,
          "Water exit tire drying, fading wet tracks, 3-layer spray & smoke suppression",
          "wetExit=" + fmt(wetnessAtExit, 2) + "->after60m=" + fmt(wetnessAfter60m, 2) +
          ", wetTrackQuads=" + std::to_string(skidsAfterExit - skidsBeforeExit) +
          ", fan=" + std::to_string(fx.telemetry().totalSprayFanEmitted) +
          ", sheet=" + std::to_string(fx.telemetry().totalSpraySheetEmitted) +
          ", mist=" + std::to_string(fx.telemetry().totalSprayMistEmitted) +
          ", wake=" + std::to_string(fx.telemetry().totalWakeEmitted));

    // Edge cases: Stationary, Airborne, Dry, and Reversing in Water!
    Track wetStrip;
    wetStrip.buildFlatTestStrip(600.0f, 24.0f, SurfaceType::WetAsphalt, 8.5f);
    EffectsSystem fxEdge;
    VehiclePhysics edgeCar;
    edgeCar.init();
    edgeCar.reset({0.0f, 0.0f, 80.0f}, {0.0f, 0.0f, 1.0f}, {0.0f, 1.0f, 0.0f});
    ControlInput idle{};
    for (int s = 0; s < 120; ++s) {
        edgeCar.step(wetStrip, idle, false);
        fxEdge.updateCar(wetStrip, 0, edgeCar, VehiclePhysics::FIXED_DT);
        fxEdge.simulateParticles(VehiclePhysics::FIXED_DT);
    }
    uint64_t stationarySpray = fxEdge.telemetry().totalSprayFanEmitted + fxEdge.telemetry().totalSpraySheetEmitted;

    // Airborne over puddle (spawn 3m high) -> zero spray!
    edgeCar.reset({0.0f, 3.5f, 120.0f}, {0.0f, 0.0f, 1.0f}, {0.0f, 1.0f, 0.0f});
    edgeCar.setVelocityForTest({0.0f, 0.0f, 30.0f});
    for (int s = 0; s < 20; ++s) {
        edgeCar.step(wetStrip, idle, false);
        fxEdge.updateCar(wetStrip, 0, edgeCar, VehiclePhysics::FIXED_DT);
        fxEdge.simulateParticles(VehiclePhysics::FIXED_DT);
    }
    uint64_t airborneSpray = fxEdge.telemetry().totalSprayFanEmitted + fxEdge.telemetry().totalSpraySheetEmitted;

    // Reversing in puddle -> spray kicks FORWARD (+Z)!
    edgeCar.reset({0.0f, 0.0f, 180.0f}, {0.0f, 0.0f, 1.0f}, {0.0f, 1.0f, 0.0f});
    ControlInput rev{}; rev.brake = true;
    for (int s = 0; s < 300; ++s) {
        edgeCar.step(wetStrip, rev, false);
        fxEdge.updateCar(wetStrip, 0, edgeCar, VehiclePhysics::FIXED_DT);
        fxEdge.simulateParticles(VehiclePhysics::FIXED_DT);
    }
    float revSprayVelZ = fxEdge.telemetry().lastSprayVelocity.z;
    check(stationarySpray == 0 && airborneSpray == 0 && edgeCar.forwardSpeedMps() < -5.0f && revSprayVelZ > 0.0f,
          "Zero spray stationary/airborne & reverse-aware spray direction",
          "stat=" + std::to_string(stationarySpray) + ", air=" + std::to_string(airborneSpray) +
          ", revSpd=" + fmt(edgeCar.forwardSpeedMps(), 1) + "m/s, sprayVz=" + fmt(revSprayVelZ, 2));

    // 4 cars spraying simultaneously in deep puddle -> bounded pool, zero NaN!
    EffectsSystem fx4;
    std::array<VehiclePhysics, 4> fleet{};
    for (int c = 0; c < 4; ++c) {
        fleet[static_cast<size_t>(c)].init(VehicleParams::forArchetype(static_cast<CarArchetype>(c)));
        fleet[static_cast<size_t>(c)].reset({-4.5f + c * 3.0f, 0.0f, 20.0f}, {0.0f, 0.0f, 1.0f}, {0.0f, 1.0f, 0.0f});
    }
    uint32_t peakParticles4 = 0;
    bool any4NaN = false;
    ControlInput fullGas{}; fullGas.throttle = true;
    for (int s = 0; s < 120 * 5; ++s) {
        for (int c = 0; c < 4; ++c) {
            fleet[static_cast<size_t>(c)].step(wetStrip, fullGas, false);
            fx4.updateCar(wetStrip, c, fleet[static_cast<size_t>(c)], VehiclePhysics::FIXED_DT);
            if (fleet[static_cast<size_t>(c)].hasNaN()) any4NaN = true;
        }
        fx4.simulateParticles(VehiclePhysics::FIXED_DT);
        if (fx4.hasNaN()) any4NaN = true;
        peakParticles4 = std::max(peakParticles4, fx4.activeParticles());
    }
    check(!any4NaN && peakParticles4 > 200 && peakParticles4 <= EffectsSystem::MAX_PARTICLES,
          "4 cars spraying simultaneously stay bounded within pool cap",
          "peakActive=" + std::to_string(peakParticles4) + "/" + std::to_string(EffectsSystem::MAX_PARTICLES));
}

// ============================================================================
// 5. Handbrake Drift & Countersteer Recovery
// ============================================================================
void testHandbrakeDriftAndRecovery() {
    Track strip;
    strip.buildFlatTestStrip(2000.0f, 60.0f, SurfaceType::DryAsphalt);
    VehiclePhysics car;
    car.init();
    car.reset({0.0f, 0.0f, 10.0f}, {0.0f, 0.0f, 1.0f}, {0.0f, 1.0f, 0.0f});

    ControlInput gas{}; gas.throttle = true;
    for (int s = 0; s < 120 * 7; ++s) {
        car.step(strip, gas, false);
        if (car.speedKmh() >= 95.0f) break;
    }

    ControlInput hbTurn{};
    hbTurn.throttle = true; hbTurn.steerRight = true; hbTurn.handbrake = true;
    float maxRearSlip = 0.0f, maxYawRate = 0.0f, minRearWheelOmega = 999.0f;
    for (int s = 0; s < 78; ++s) {
        car.step(strip, hbTurn, false);
        maxRearSlip = std::max(maxRearSlip, std::max(car.wheels()[2].skidIntensity, car.wheels()[3].skidIntensity));
        maxYawRate = std::max(maxYawRate, std::fabs(car.angularVelocity().y));
        minRearWheelOmega = std::min(minRearWheelOmega, 0.5f * (std::fabs(car.wheels()[2].angularVel) + std::fabs(car.wheels()[3].angularVel)));
    }

    for (int s = 0; s < 300; ++s) {
        ControlInput recover{};
        float yawRight = -car.angularVelocity().y;
        float driftLat = car.lateralSpeedMps();
        bool caught = (std::fabs(yawRight) < 0.20f && std::fabs(driftLat) < 1.0f);
        recover.throttle = caught;
        float steerFb = yawRight * 0.9f - driftLat * 0.08f;
        if (steerFb > 0.08f) recover.steerLeft = true;
        else if (steerFb < -0.08f) recover.steerRight = true;
        car.step(strip, recover, false);
    }

    float finalYawRate = std::fabs(car.angularVelocity().y);
    check(!car.hasNaN() && maxRearSlip > 0.5f && minRearWheelOmega < 10.0f && maxYawRate > 0.45f && finalYawRate < 0.35f,
          "Handbrake rear lock, drift initiation & countersteer recovery",
          "peakSkid=" + fmt(maxRearSlip, 2) + ", peakYaw=" + fmt(maxYawRate, 2) +
          "rad/s, recoveredYaw=" + fmt(finalYawRate, 2));
}

// ============================================================================
// 6. High-Speed Barrier & Car-to-Car Rigid-Body Contacts (Side, Rear, Pinch, Pileup)
// ============================================================================
void testBarrierAndCarContacts() {
    Track strip;
    strip.buildFlatTestStrip(2000.0f, 16.0f, SurfaceType::DryAsphalt);

    // 6a. High-speed barrier collision
    VehiclePhysics car;
    car.init();
    car.reset({0.0f, 0.0f, 10.0f}, {0.0f, 0.0f, 1.0f}, {0.0f, 1.0f, 0.0f});
    ControlInput gas{}; gas.throttle = true;
    for (int s = 0; s < 120 * 14; ++s) {
        car.step(strip, gas, false);
        if (car.speedKmh() >= 175.0f) break;
    }
    float preImpactSpeed = car.speedKmh();
    ControlInput intoWall{}; intoWall.throttle = true; intoWall.steerRight = true;
    bool hitDetected = false, tunneled = false, anyNaN = false;
    float speedAfterHit = preImpactSpeed;
    for (int s = 0; s < 120 * 4; ++s) {
        car.step(strip, intoWall, false);
        if (car.hasNaN()) anyNaN = true;
        if (car.lastCollision().occurred) hitDetected = true;
        if (std::fabs(car.position().x) > 10.5f) tunneled = true;
        if (hitDetected && s > 120) { speedAfterHit = car.speedKmh(); break; }
    }
    check(!anyNaN && hitDetected && !tunneled && speedAfterHit < preImpactSpeed,
          "High-speed barrier collision (no tunneling, speed loss, no NaN)",
          "pre=" + fmt(preImpactSpeed, 1) + "km/h, post=" + fmt(speedAfterHit, 1) + "km/h");

    // 6b. Car-to-car rear-end hit, glancing side-swipe, barrier pinch & 4-car pileup!
    std::array<VehiclePhysics, 4> c4{};
    for (int i = 0; i < 4; ++i) c4[static_cast<size_t>(i)].init(VehicleParams::forArchetype(static_cast<CarArchetype>(i)));

    // Rear-end impact: Car 0 hits Car 1 from behind at +18 m/s closing speed
    c4[0].reset({0.0f, 0.0f, 40.0f}, {0.0f, 0.0f, 1.0f}, {0.0f, 1.0f, 0.0f});
    c4[1].reset({0.15f, 0.0f, 48.0f}, {0.0f, 0.0f, 1.0f}, {0.0f, 1.0f, 0.0f});
    c4[0].setVelocityForTest({0.0f, 0.0f, 28.0f});
    c4[1].setVelocityForTest({0.0f, 0.0f, 10.0f});

    std::vector<VehiclePhysics*> pairPtrs = {&c4[0], &c4[1]};
    std::vector<CarContactRecord> recs;
    ControlInput idle{};
    bool rearContact = false, rearNaN = false, rearTunnel = false;
    float maxYawRear = 0.0f;
    for (int s = 0; s < 180; ++s) {
        c4[0].step(strip, idle, false);
        c4[1].step(strip, idle, false);
        recs.clear();
        VehiclePhysics::solveVehicleCollisions(pairPtrs, strip, VehiclePhysics::FIXED_DT, &recs);
        if (!recs.empty()) rearContact = true;
        if (c4[0].hasNaN() || c4[1].hasNaN()) rearNaN = true;
        if (c4[0].position().z > c4[1].position().z) rearTunnel = true;
        maxYawRear = std::max(maxYawRear, std::fabs(c4[1].angularVelocity().y));
    }
    check(!rearNaN && rearContact && !rearTunnel && c4[1].forwardSpeedMps() > 14.0f && c4[0].forwardSpeedMps() < 23.0f,
          "Car-to-car rear-end impulse transfer (no tunneling, momentum conserved)",
          "vA_after=" + fmt(c4[0].forwardSpeedMps(), 1) + "m/s, vB_after=" + fmt(c4[1].forwardSpeedMps(), 1) +
          "m/s, yawB=" + fmt(maxYawRear, 2));

    // 4-car tight pileup near barrier wall (pinching + multi-body contact stability!)
    c4[0].reset({7.4f, 0.0f, 60.0f}, {0.0f, 0.0f, 1.0f}, {0.0f, 1.0f, 0.0f});
    c4[1].reset({5.1f, 0.0f, 60.8f}, {0.25f, 0.0f, 0.96f}, {0.0f, 1.0f, 0.0f});
    c4[2].reset({6.2f, 0.0f, 54.0f}, {0.1f, 0.0f, 0.99f}, {0.0f, 1.0f, 0.0f});
    c4[3].reset({4.5f, 0.0f, 67.5f}, {-0.15f, 0.0f, 0.98f}, {0.0f, 1.0f, 0.0f});
    c4[0].setVelocityForTest({0.5f, 0.0f, 18.0f});
    c4[1].setVelocityForTest({4.8f, 0.0f, 19.0f});  // Pinches car 0 into right barrier!
    c4[2].setVelocityForTest({0.8f, 0.0f, 30.0f});  // Slams into rear of pileup!
    c4[3].setVelocityForTest({1.2f, 0.0f, 10.0f});  // Slower car ahead

    std::vector<VehiclePhysics*> quadPtrs = {&c4[0], &c4[1], &c4[2], &c4[3]};
    bool pileupNaN = false, wallEscape = false;
    int totalPileupContacts = 0;
    for (int s = 0; s < 240; ++s) {
        for (int i = 0; i < 4; ++i) c4[static_cast<size_t>(i)].step(strip, idle, false);
        recs.clear();
        totalPileupContacts += VehiclePhysics::solveVehicleCollisions(quadPtrs, strip, VehiclePhysics::FIXED_DT, &recs);
        for (int i = 0; i < 4; ++i) {
            if (c4[static_cast<size_t>(i)].hasNaN()) pileupNaN = true;
            if (std::fabs(c4[static_cast<size_t>(i)].position().x) > 10.5f) wallEscape = true;
        }
    }
    check(!pileupNaN && !wallEscape && totalPileupContacts > 0,
          "4-car pileup + barrier pinch stays stable (zero NaN, zero wall tunneling)",
          "contactTicks=" + std::to_string(totalPileupContacts));
}

// ============================================================================
// 7. Checkpoints, Shortcuts, Penalty Rank Change, Pause, Restart & Time Trial
// ============================================================================
void testCheckpointsPenaltiesAndModes(const Track& track) {
    const CheckpointGate& g0 = track.checkpoints()[0];
    Vec3 behind = g0.center - g0.forward * 3.0f + g0.up * 1.0f;
    Vec3 ahead  = g0.center + g0.forward * 3.0f + g0.up * 1.0f;
    float tCross = -1.0f;
    int fwdDir = intersectSegmentGate(behind, ahead, g0.center, g0.right, g0.up, g0.forward, g0.halfWidth, g0.minUp, g0.maxUp, &tCross);
    int revDir = intersectSegmentGate(ahead, behind, g0.center, g0.right, g0.up, g0.forward, g0.halfWidth, g0.minUp, g0.maxUp);
    int tooHigh = intersectSegmentGate(behind + g0.up * 20.0f, ahead + g0.up * 20.0f,
                                       g0.center, g0.right, g0.up, g0.forward, g0.halfWidth, g0.minUp, g0.maxUp);
    check(fwdDir == 1 && revDir == -1 && tooHigh == 0 && std::fabs(tCross - 0.5f) < 0.01f,
          "Gate segment crossing (forward/reverse/height/sub-tick fraction)",
          "fwd=" + std::to_string(fwdDir) + ", rev=" + std::to_string(revDir) + ", t=" + fmt(tCross, 3));

    // Time Trial mode (--time-trial): reverse start/finish, R penalty, pause freezes timer, shortcut rejection
    RaceManager race;
    race.init(track, "");
    race.startNewRace(track, GameMode::TimeTrial, 42ULL);
    check(race.activeCarCount() == 1 && race.gameMode() == GameMode::TimeTrial,
          "Time Trial mode starts single player car", "cars=" + std::to_string(race.activeCarCount()));

    ControlInput idle{};
    for (int i = 0; i < 420; ++i) race.stepFixed(track, idle);
    check(race.state() == RaceState::Racing, "Countdown transitions to Racing", "state=Racing");

    // Pause check: race time must NOT advance while paused!
    double tBeforePause = race.totalRaceTime();
    race.setPaused(true);
    race.updateFrame(track, idle, 0.05);
    race.updateFrame(track, idle, 0.05);
    double tDuringPause = race.totalRaceTime();
    race.setPaused(false);
    check(std::fabs(tDuringPause - tBeforePause) < 1e-9,
          "Pause freezes race & lap clock completely",
          "delta=" + fmt(tDuringPause - tBeforePause, 6) + "s");

    // Drive forward across gate 0 then reverse back over it -> rejected in English!
    ControlInput gas{}; gas.throttle = true;
    for (int i = 0; i < 320; ++i) race.stepFixed(track, gas);
    ControlInput brk{}; brk.brake = true;
    for (int i = 0; i < 640; ++i) race.stepFixed(track, brk);
    check(race.currentLap() == 1 && race.noticeReason() == LapInvalidReason::ReverseStartFinish,
          "Reverse start/finish crossing rejected with English notice",
          "notice=" + race.noticeText());

    // R reset adds +3.0s penalty & zeroes velocity
    double lapBeforeReset = race.currentLapTime();
    race.triggerResetToTrack(track);
    double deltaR = race.currentLapTime() - lapBeforeReset;
    check(std::fabs(deltaR - 3.0) < 0.01 && race.playerCar().speedMps() < 0.01f &&
          std::fabs(race.totalPenalty() - 3.0) < 0.01,
          "Reset (R) adds +3.0s penalty & zeroes velocity",
          "delta=" + fmt(deltaR, 2) + "s, speed=" + fmt(race.playerCar().speedMps(), 3));

    // Shortcut rejection
    race.startNewRace(track, GameMode::TimeTrial, 42ULL);
    for (int i = 0; i < 420; ++i) race.stepFixed(track, idle);
    const CheckpointGate& g10 = track.checkpoints()[10];
    race.playerCar().reset(g10.center - g10.forward * 2.0f, g10.forward, g10.up);
    for (int i = 0; i < 180; ++i) race.stepFixed(track, gas);
    bool cutFlagged = !race.isCurrentLapValid() || (race.noticeReason() == LapInvalidReason::SkippedGate);
    race.playerCar().reset(g0.center - g0.forward * 2.5f, g0.forward, g0.up);
    for (int i = 0; i < 180; ++i) race.stepFixed(track, gas);
    check(cutFlagged && race.currentLap() == 1 && race.state() == RaceState::Racing,
          "Shortcut & skipped gates do not award lap",
          "cutFlagged=" + std::string(cutFlagged ? "yes" : "no") + ", lap=" + std::to_string(race.currentLap()));
}

// ============================================================================
// 8. AI Skill Ordering Benchmark Across 5 Paired Seeds (Same Car, Full Circuit)
// ============================================================================
void testAiSkillOrderingFiveSeeds(const Track& track) {
    const uint64_t seeds[5] = {101ULL, 202ULL, 303ULL, 404ULL, 505ULL};
    const CarArchetype profiles[3] = {
        CarArchetype::BlueExpert,
        CarArchetype::GreenIntermediate,
        CarArchetype::YellowRookie
    };

    std::array<std::vector<double>, 3> flyingLaps;
    std::array<int, 3> failures{0, 0, 0};

    for (int p = 0; p < 3; ++p) {
        AiSkillProfile prof = aiProfileForArchetype(profiles[p]);
        for (int si = 0; si < 5; ++si) {
            RaceManager solo;
            solo.init(track, "");
            solo.setPlayerAutopilot(true, &track, &prof, seeds[si]);
            solo.startNewRace(track, GameMode::TimeTrial, seeds[si]);

            ControlInput dummy{};
            int maxTicks = 120 * 210; // 3.5 min cap for 2 laps
            bool anyNaN = false;
            for (int t = 0; t < maxTicks && solo.state() != RaceState::Finished; ++t) {
                solo.stepFixed(track, dummy);
                if (solo.playerCar().hasNaN()) { anyNaN = true; break; }
            }

            if (anyNaN || solo.state() != RaceState::Finished || solo.playerRacer().resetCount > 0 || !solo.playerRacer().currentLapValid) {
                ++failures[static_cast<size_t>(p)];
            } else {
                // Lap 2 is a true clean flying lap!
                flyingLaps[static_cast<size_t>(p)].push_back(solo.lapTimes()[1]);
            }
        }
    }

    auto median = [](std::vector<double> v) -> double {
        if (v.empty()) return 999.0;
        std::sort(v.begin(), v.end());
        return v[v.size() / 2];
    };

    double medBlue   = median(flyingLaps[0]);
    double medGreen  = median(flyingLaps[1]);
    double medYellow = median(flyingLaps[2]);

    std::cout << "    AI Solo Flying Lap Medians (5 seeds, same car):\n"
              << "      Blue (Expert):       " << fmt(medBlue, 2) << " s (failures=" << failures[0] << "/5)\n"
              << "      Green (Intermediate):" << fmt(medGreen, 2) << " s (failures=" << failures[1] << "/5)\n"
              << "      Yellow (Rookie):     " << fmt(medYellow, 2) << " s (failures=" << failures[2] << "/5)\n";

    check(failures[0] == 0 && failures[1] == 0 && failures[2] == 0 &&
          medBlue + 1.5 < medGreen && medGreen + 1.5 < medYellow,
          "AI skill ordering: Blue < Green < Yellow over 5 paired seeds (zero failures)",
          "Blue=" + fmt(medBlue, 2) + "s < Green=" + fmt(medGreen, 2) + "s < Yellow=" + fmt(medYellow, 2) + "s");
}

// ============================================================================
// 9. Five Full 4-Car Races + Stalled-Player Avoidance + Penalty Rank Change
// ============================================================================
void testFourCarRacesAndAvoidance(const Track& track) {
    const uint64_t raceSeeds[5] = {42ULL, 77ULL, 123ULL, 456ULL, 999ULL};
    int cleanRaces = 0;
    int totalPassesAll = 0;
    int totalContactsAll = 0;
    int totalResetsAll = 0;
    bool anyRaceNaN = false;

    for (int rIdx = 0; rIdx < 5; ++rIdx) {
        RaceManager race;
        race.init(track, "");
        AiSkillProfile testDriver = aiProfileForArchetype(CarArchetype::PlayerRed);
        // Slightly vary test driver across seeds to exercise passing & defending
        if (rIdx == 1) testDriver.cornerSpeedFraction = 0.89f; // Slower player in front/mid pack
        race.setPlayerAutopilot(true, &track, &testDriver, raceSeeds[rIdx]);
        race.startNewRace(track, GameMode::Race, raceSeeds[rIdx]);

        ControlInput dummy{};
        int maxTicks = 120 * 240;
        for (int t = 0; t < maxTicks && !race.allCarsSettled(); ++t) {
            race.stepFixed(track, dummy);
            for (int c = 0; c < 4; ++c) {
                if (race.car(c).hasNaN()) anyRaceNaN = true;
            }
        }

        int finishedCount = 0;
        int racePasses = 0;
        int raceResets = 0;
        for (int c = 0; c < 4; ++c) {
            const auto& rs = race.racer(c);
            if (rs.finished) ++finishedCount;
            racePasses += rs.passCount;
            raceResets += rs.resetCount;
        }
        totalPassesAll += racePasses;
        totalContactsAll += race.telemetry().totalCarContacts;
        totalResetsAll += raceResets;

        std::cout << "    Race seed=" << raceSeeds[rIdx] << ": finished=" << finishedCount << "/4, order=[";
        for (size_t k = 0; k < race.standingsOrder().size(); ++k) {
            int ci = race.standingsOrder()[k];
            if (k > 0) std::cout << ", ";
            std::cout << driverShortTag(race.racer(ci).archetype) << ":"
                      << (race.racer(ci).finished ? fmt(race.racer(ci).classifiedTotalTime, 1) + "s" : "DNF");
        }
        std::cout << "], passes=" << racePasses << ", contacts=" << race.telemetry().totalCarContacts
                  << ", resets=" << raceResets << "\n";
        for (const auto& ev : race.eventLog()) {
            std::cout << "      Event: " << ev << "\n";
        }

        if (finishedCount == 4 && raceResets <= 2) ++cleanRaces;
    }

    check(!anyRaceNaN && cleanRaces == 5 && totalPassesAll >= 5,
          "5 full 4-car 2-lap races complete cleanly with live overtakes & zero NaN",
          "cleanRaces=" + std::to_string(cleanRaces) + "/5, totalPasses=" + std::to_string(totalPassesAll) +
          ", contacts=" + std::to_string(totalContactsAll) + ", resets=" + std::to_string(totalResetsAll));

    // Stalled player ahead test: place player stopped right on racing line 110m down start straight,
    // verify all 3 AI cars avoid or pass cleanly without piling up or deadlocking!
    RaceManager stallRace;
    stallRace.init(track, "");
    stallRace.startNewRace(track, GameMode::Race, 42ULL);
    // Skip countdown
    ControlInput holdBrake{}; holdBrake.brake = true;
    for (int t = 0; t < 400; ++t) stallRace.stepFixed(track, holdBrake);
    // Place stalled player on straight at s = 115 m, lateral = 0.0 m (right in path)
    TrackSample stallS = track.sampleAtS(115.0f);
    stallRace.playerCar().reset(stallS.pos, stallS.tangent, stallS.up);
    for (int t = 0; t < 120 * 14; ++t) {
        stallRace.stepFixed(track, holdBrake);
    }
    int aiPassedStalled = 0;
    for (int c = 1; c < 4; ++c) {
        if (stallRace.racer(c).trackS > 165.0f && stallRace.racer(c).trackS < 1500.0f) {
            ++aiPassedStalled;
        }
    }
    check(aiPassedStalled == 3,
          "All 3 AI skills pass a stalled player car cleanly without deadlock",
          "aiCleared=" + std::to_string(aiPassedStalled) + "/3, contacts=" +
          std::to_string(stallRace.telemetry().totalCarContacts));

    // Penalty rank-change verification: run race with player autopilot, apply a +3.0s reset right before finish or on Lap 1
    // and verify classification uses elapsed + penalty!
    RaceManager penRace;
    penRace.init(track, "");
    AiSkillProfile fastPlayer = aiProfileForArchetype(CarArchetype::BlueExpert);
    penRace.setPlayerAutopilot(true, &track, &fastPlayer, 42ULL);
    penRace.startNewRace(track, GameMode::Race, 42ULL);
    ControlInput dummy{};
    bool appliedPen = false;
    for (int t = 0; t < 120 * 210 && !penRace.allCarsSettled(); ++t) {
        penRace.stepFixed(track, dummy);
        if (!appliedPen && penRace.playerRacer().currentLap == 2 && penRace.playerRacer().gatesPassed >= 16) {
            // Apply manual R reset penalty (+3.0s) late in Lap 2
            penRace.triggerResetToTrack(track);
            appliedPen = true;
        }
    }
    bool classifiedIncludesPen = std::fabs((penRace.playerRacer().finishElapsedTime + penRace.playerRacer().totalPenalty) -
                                            penRace.playerRacer().classifiedTotalTime) < 1e-4;
    check(penRace.playerRacer().finished && appliedPen && penRace.playerRacer().totalPenalty >= 3.0 && classifiedIncludesPen,
          "Race classification includes +3.0s reset penalty in final finish time",
          "raw=" + fmt(penRace.playerRacer().finishElapsedTime, 2) + "s, pen=" +
          fmt(penRace.playerRacer().totalPenalty, 1) + "s, classified=" +
          fmt(penRace.playerRacer().classifiedTotalTime, 2) + "s, rank=P" +
          std::to_string(penRace.playerRacer().rank) + "/rawP" + std::to_string(penRace.playerRacer().rawFinishRank));
}

// ============================================================================
// 10. Fixed-Timestep FPS Independence (30 vs 60 vs 144 FPS) in 4-Car Race!
// ============================================================================
void testFpsIndependenceFourCars(const Track& track) {
    auto inputForTick = [](int tick) -> ControlInput {
        ControlInput in{};
        if (tick < 360) { in.throttle = true; }
        else if (tick < 480) { in.throttle = true; in.steerRight = true; }
        else if (tick < 540) { in.throttle = true; in.steerRight = true; in.handbrake = true; }
        else if (tick < 620) { in.throttle = true; in.steerLeft = true; }
        else { in.brake = true; }
        return in;
    };

    auto simulateAtFps = [&](double fps) -> std::array<Vec3, 4> {
        RaceManager race;
        race.init(track, "");
        race.startNewRace(track, GameMode::Race, 42ULL);
        ControlInput idle{};
        for (int i = 0; i < 400; ++i) race.stepFixed(track, idle);

        const double frameDt = 1.0 / fps;
        double acc = 0.0;
        int ticksDone = 0;
        while (ticksDone < 720) {
            acc += frameDt;
            while (acc >= static_cast<double>(VehiclePhysics::FIXED_DT) && ticksDone < 720) {
                race.stepFixed(track, inputForTick(ticksDone), VehiclePhysics::FIXED_DT);
                acc -= static_cast<double>(VehiclePhysics::FIXED_DT);
                ++ticksDone;
            }
        }
        return {race.car(0).position(), race.car(1).position(), race.car(2).position(), race.car(3).position()};
    };

    auto p30  = simulateAtFps(30.0);
    auto p60  = simulateAtFps(60.0);
    auto p144 = simulateAtFps(144.0);

    float diff30_60 = 0.0f, diff60_144 = 0.0f;
    for (int i = 0; i < 4; ++i) {
        diff30_60  += length(p30[static_cast<size_t>(i)] - p60[static_cast<size_t>(i)]);
        diff60_144 += length(p60[static_cast<size_t>(i)] - p144[static_cast<size_t>(i)]);
    }
    check(diff30_60 < 1e-4f && diff60_144 < 1e-4f,
          "4-car fixed-timestep determinism across 30 / 60 / 144 FPS",
          "diff(30v60)=" + fmt(diff30_60, 6) + ", diff(60v144)=" + fmt(diff60_144, 6));
}

// ============================================================================
// 11. Hardware RT Capability & Fallback Policy Resolver
// ============================================================================
void testRtPolicyResolver() {
    RtCapabilityInfo fullCaps{true, true, true, true, true, true, true, 128};
    RtCapabilityInfo noRayQuery{true, false, true, true, true, false, true, 128};

    auto rAutoOk   = resolveRtPolicy(RtModeRequest::Auto, fullCaps, false);
    auto rOnOk     = resolveRtPolicy(RtModeRequest::On,   fullCaps, false);
    auto rOffOk    = resolveRtPolicy(RtModeRequest::Off,  fullCaps, false);
    auto rAutoNoHw = resolveRtPolicy(RtModeRequest::Auto, noRayQuery, false);
    auto rOnNoHw   = resolveRtPolicy(RtModeRequest::On,   noRayQuery, false);
    auto rOnSim    = resolveRtPolicy(RtModeRequest::On,   fullCaps, true);

    check(rAutoOk.effective == RtEffectiveMode::HardwareRT && rAutoOk.enableRtDeviceFeatures &&
          rOnOk.effective == RtEffectiveMode::HardwareRT && rOnOk.enableRtDeviceFeatures &&
          rOffOk.effective == RtEffectiveMode::RasterFallback && !rOffOk.enableRtDeviceFeatures &&
          rAutoNoHw.effective == RtEffectiveMode::RasterFallback && !rAutoNoHw.enableRtDeviceFeatures && !rAutoNoHw.warnUserFallback &&
          rOnNoHw.effective == RtEffectiveMode::RasterFallback && !rOnNoHw.enableRtDeviceFeatures && rOnNoHw.warnUserFallback &&
          rOnSim.effective == RtEffectiveMode::RasterFallback && !rOnSim.enableRtDeviceFeatures && rOnSim.warnUserFallback,
          "RT mode & capability fallback policy (--rt auto|on|off & unsupported GPU)",
          "offReqExt=no, onMissingWarn=yes, simFallback=yes");
}

} // namespace

int main() {
    std::cout << "Running Solaris Corsa Round 2 automated headless test suite...\n\n";

    Track mainTrack;
    mainTrack.build();

    std::cout << "[1/11] Track spline, geometry & shared water-depth field\n";
    testTrackGeometry(mainTrack);

    std::cout << "[2/11] Car stability at rest & 4-car grid restraint\n";
    testCarStabilityAndGridHold(mainTrack);

    std::cout << "[3/11] Straight-line performance calibration (0-100, 100-0, top speed)\n";
    testPerformanceCalibration();

    std::cout << "[4/11] Wet asphalt braking, split-grip yaw, drying, 3-layer spray & 4-car pools\n";
    testWetPhysicsAndSpray();

    std::cout << "[5/11] Handbrake drift & countersteer recovery\n";
    testHandbrakeDriftAndRecovery();

    std::cout << "[6/11] Barrier & oriented car-to-car contacts (rear, pinch, 4-car pileup)\n";
    testBarrierAndCarContacts();

    std::cout << "[7/11] Checkpoints, shortcuts, pause, reset penalty & Time Trial mode\n";
    testCheckpointsPenaltiesAndModes(mainTrack);

    std::cout << "[8/11] AI skill ordering benchmark (Blue < Green < Yellow, 5 paired seeds)\n";
    testAiSkillOrderingFiveSeeds(mainTrack);

    std::cout << "[9/11] Five full 4-car races, stalled-player avoidance & penalty classification\n";
    testFourCarRacesAndAvoidance(mainTrack);

    std::cout << "[10/11] Fixed-timestep 4-car determinism (30 vs 60 vs 144 FPS)\n";
    testFpsIndependenceFourCars(mainTrack);

    std::cout << "[11/11] Hardware RT capability & fallback policy\n";
    testRtPolicyResolver();

    std::cout << "\nSummary: " << gPassed << " passed, " << gFailed << " failed.\n";
    return (gFailed == 0) ? 0 : 1;
}
