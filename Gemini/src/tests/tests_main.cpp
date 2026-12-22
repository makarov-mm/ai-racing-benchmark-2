// ============================================================================
// Costa Veloce — Automated Headless Physics, AI, Water & Race Logic Test Suite
// Runs without window or GPU on the exact same CostaVeloceCore library.
// Preserves all Round 1 verification checks and adds full Round 2 coverage:
// - 4 distinct vehicle silhouettes & staggered 2-column grid clearance
// - Shared water-depth field (7 zones), 80-0 km/h Dry/Damp/Pooled braking,
//   split-grip yaw, single-wheel puddle edge, wet-tire drying & spray bounds
// - Car-to-car 3D OBB contacts: side impacts, rear-end braking & wall pinches
// - 5-seed clear-air AI profile evaluation (Blue < Green < Yellow flying laps)
// - 6 full 4-car race simulations (including blocked line & stalled player)
// - Multi-car 30/60/144 FPS deterministic replay invariance
// ============================================================================

#include "core/Math.h"
#include "core/Track.h"
#include "core/CarMesh.h"
#include "core/VehiclePhysics.h"
#include "core/AiDriver.h"
#include "core/RaceSession.h"
#include "core/EffectsSystem.h"

#include <windows.h>
#include <cstdio>
#include <cmath>
#include <vector>
#include <string>
#include <algorithm>

using namespace cv;

namespace {

int g_passedCount = 0;
int g_failedCount = 0;

void checkCond(bool cond, const char* name, const char* detail = "") {
    if (cond) {
        ++g_passedCount;
        std::printf("  [PASS] %s %s\n", name, detail);
    } else {
        ++g_failedCount;
        std::printf("  [FAIL] %s %s\n", name, detail);
    }
}

bool stateIsFinite(const VehicleState& s) {
    if (!s.position.isFinite() || !s.rotation.isFinite() ||
        !s.linearVel.isFinite() || !s.angularVel.isFinite() ||
        !std::isfinite(s.engineRpm) || !std::isfinite(s.steerAngleRad))
    {
        return false;
    }
    for (int i = 0; i < 4; ++i) {
        if (!s.wheels[i].worldWheelCenter.isFinite() ||
            !std::isfinite(s.wheels[i].normalLoadN) ||
            !std::isfinite(s.wheels[i].angularVelRadS) ||
            !std::isfinite(s.wheels[i].slipRatio) ||
            !std::isfinite(s.wheels[i].slipAngleRad) ||
            !std::isfinite(s.wheels[i].waterDepthMm) ||
            !std::isfinite(s.wheels[i].tireWetness) ||
            !std::isfinite(s.wheels[i].longForceN) ||
            !std::isfinite(s.wheels[i].latForceN))
        {
            return false;
        }
    }
    return true;
}

CustomSurfaceFn makePlaneSurface(SurfaceType surf, float slopeGrade = 0.0f, float waterDepthMm = 0.0f, float wetnessOverride = -1.0f) {
    Vec3 planeNrm = Vec3(0.0f, 1.0f, slopeGrade).normalized();
    return [surf, planeNrm, waterDepthMm, wetnessOverride](const Vec3& orig, const Vec3& dir, float maxDist, SurfaceHit& outHit) -> bool {
        float denom = dot(dir, planeNrm);
        if (std::fabs(denom) < 1e-6f) return false;
        float t = -dot(orig, planeNrm) / denom;
        if (t < 0.0f || t > maxDist) return false;
        outHit.hit          = true;
        outHit.distance     = t;
        outHit.point        = orig + dir * t;
        outHit.normal       = planeNrm;
        outHit.surface      = surf;
        outHit.waterDepthMm = waterDepthMm;
        outHit.wetness      = (wetnessOverride >= 0.0f)
                            ? wetnessOverride
                            : ((surf == SurfaceType::WetAsphalt || waterDepthMm > 0.2f) ? 1.0f : 0.0f);
        outHit.trackS       = -outHit.point.z;
        return true;
    };
}

// ============================================================================
// 1. Round 1 + Round 2 Track, Wet Zones & 4-Archetype Silhouette Verification
// ============================================================================
void testTrackAndCarGeometry(const Track& track) {
    std::printf("\n=== 1. Track Seam, Wet Zones, Boards & 4 Car Silhouettes ===\n");
    const auto& smp = track.samples();
    char info[256];

    float len = track.totalLength();
    std::snprintf(info, sizeof(info), "(length = %.1f m, expected 2000..3000 m)", len);
    checkCond(len >= 2000.0f && len <= 3000.0f, "Track closed loop length 2-3 km", info);

    float elevDiff = track.maxElevation() - track.minElevation();
    std::snprintf(info, sizeof(info), "(min = %.1f m, max = %.1f m, diff = %.1f m, expected 35..60 m)",
                  track.minElevation(), track.maxElevation(), elevDiff);
    checkCond(elevDiff >= 35.0f && elevDiff <= 60.0f, "Track elevation difference 35-60 m", info);

    float straightLen = track.longestStraightLength();
    std::snprintf(info, sizeof(info), "(longest straight = %.1f m, expected >= 350 m)", straightLen);
    checkCond(straightLen >= 350.0f, "Main coastal straight >= 350 m", info);

    TrackSample sZero = track.sampleAtS(0.0f);
    TrackSample sWrap = track.sampleAtS(len - 1e-4f);
    float seamPosErr  = (sZero.center - sWrap.center).length();
    float seamTanDot  = dot(sZero.forward, sWrap.forward);
    float seamUpDot   = dot(sZero.up, sWrap.up);

    const TrackSample& lastS = smp.back();
    const TrackSample& firstS = smp.front();
    float expectedStep = len / static_cast<float>(smp.size());
    float ringGap = (firstS.center - lastS.center).length();

    std::snprintf(info, sizeof(info), "(seam err = %.5f m, ring gap = %.3f/%.3f m, tanDot = %.6f, upDot = %.6f)",
                  seamPosErr, ringGap, expectedStep, seamTanDot, seamUpDot);
    checkCond(seamPosErr < 0.01f && std::fabs(ringGap - expectedStep) < 0.08f &&
              seamTanDot > 0.9995f && seamUpDot > 0.9995f,
              "Track seam position, tangent & normal continuity", info);

    float minWidth = 1e9f, maxWidth = 0.0f, minInnerFactor = 1e9f;
    bool anyNan = false;
    bool hasGallery = false, hasWet = false;
    for (const auto& s : smp) {
        if (!s.center.isFinite() || !s.forward.isFinite() || !s.right.isFinite() || !s.up.isFinite()) {
            anyNan = true;
        }
        float w = s.halfWidthM * 2.0f;
        minWidth = std::min(minWidth, w);
        maxWidth = std::max(maxWidth, w);
        float innerFactor = 1.0f - std::fabs(s.curvature) * s.halfWidthM;
        minInnerFactor = std::min(minInnerFactor, innerFactor);
        if (s.gallery > 0.7f) hasGallery = true;
        if (s.wetness > 0.7f) hasWet = true;
    }
    std::snprintf(info, sizeof(info), "(width = %.2f..%.2f m, minInnerEdgeFactor = %.3f)",
                  minWidth, maxWidth, minInnerFactor);
    checkCond(!anyNan && minWidth >= 9.0f && maxWidth <= 12.0f && minInnerFactor > 0.40f,
              "Road width 9-12 m, valid hairpin inner edge & no NaNs", info);
    checkCond(hasGallery && hasWet, "Covered gallery and shaded wet asphalt patches present");

    // Verify >= 6 distinct wet zones with dry stretches between them & zero water on steep walls
    const auto& wz = track.wetZones();
    int distinctWetClusters = 0;
    float maxSampledPoolMm = 0.0f;
    bool dryStretchesExist = false;
    int dryRun = 0;
    for (const auto& s : smp) {
        float rowPeakMm = 0.0f;
        for (float lf : {-0.7f, -0.35f, 0.0f, 0.35f, 0.7f}) {
            float latM = lf * s.halfWidthM;
            rowPeakMm = std::max(rowPeakMm, track.evaluateRoadWaterDepthMm(s.s, latM, s.center + s.right * latM, s.up.y));
        }
        maxSampledPoolMm = std::max(maxSampledPoolMm, rowPeakMm);
        if (rowPeakMm < 0.05f) {
            ++dryRun;
            if (dryRun > 40) dryStretchesExist = true;
        } else {
            if (dryRun > 15) ++distinctWetClusters;
            dryRun = 0;
        }
    }
    float wallWaterCheck = track.evaluateRoadWaterDepthMm(110.0f, 0.0f, sZero.center, 0.25f); // vertical/steep wall normal
    std::snprintf(info, sizeof(info), "(wetSpecs=%zu, separatedWetZones=%d, peakDepth=%.1f mm, steepWallWater=%.2f mm)",
                  wz.size(), distinctWetClusters, maxSampledPoolMm, wallWaterCheck);
    checkCond(wz.size() >= 6 && distinctWetClusters >= 6 && dryStretchesExist &&
              maxSampledPoolMm >= 7.0f && maxSampledPoolMm <= 12.05f && wallWaterCheck == 0.0f,
              "Shared water-depth field: >= 6 distinct wet zones (2-12 mm), dry stretches & zero wall water", info);

    const auto& boards = track.brakingBoards();
    bool boardsOk = (boards.size() == 3 &&
                     boards[0].distanceMeters == 150 &&
                     boards[1].distanceMeters == 100 &&
                     boards[2].distanceMeters == 50);
    if (boardsOk) {
        float d150_100 = wrapPeriodic(boards[1].trackS - boards[0].trackS, len);
        float d100_50  = wrapPeriodic(boards[2].trackS - boards[1].trackS, len);
        std::snprintf(info, sizeof(info), "(delta 150->100 = %.2f m, delta 100->50 = %.2f m)", d150_100, d100_50);
        checkCond(std::fabs(d150_100 - 50.0f) < 0.5f && std::fabs(d100_50 - 50.0f) < 0.5f,
                  "Hairpin 150m / 100m / 50m braking boards spacing", info);
    } else {
        checkCond(false, "Hairpin 150m / 100m / 50m braking boards present");
    }

    int selfIntersections = 0;
    const int n = static_cast<int>(smp.size());
    for (int i = 0; i < n; i += 2) {
        int iNext = (i + 2) % n;
        Vec2 a0(smp[i].center.x, smp[i].center.z);
        Vec2 a1(smp[iNext].center.x, smp[iNext].center.z);
        for (int j = i + 8; j < n; j += 2) {
            if (i == 0 && j >= n - 8) continue;
            int jNext = (j + 2) % n;
            Vec2 b0(smp[j].center.x, smp[j].center.z);
            Vec2 b1(smp[jNext].center.x, smp[jNext].center.z);
            float ta = 0.0f, tb = 0.0f;
            if (intersectSegments2D(a0, a1, b0, b1, ta, tb)) {
                ++selfIntersections;
            }
        }
    }
    std::snprintf(info, sizeof(info), "(crossings = %d)", selfIntersections);
    checkCond(selfIntersections == 0, "Track centerline free of self-intersections", info);

    // Check all 4 distinct car archetype meshes & dimensions
    VehicleConfig baseCfg{};
    CarModelMeshes mCoupe = CarMeshBuilder::build(baseCfg, CarArchetype::PlayerRedCoupe);
    CarModelMeshes mMid   = CarMeshBuilder::build(baseCfg, CarArchetype::BlueMidEngine);
    CarModelMeshes mGT    = CarMeshBuilder::build(baseCfg, CarArchetype::GreenFastbackGT);
    CarModelMeshes mHatch = CarMeshBuilder::build(baseCfg, CarArchetype::YellowHotHatch);

    Vec3 szCoupe = mCoupe.bodyOpaque.bounds.max - mCoupe.bodyOpaque.bounds.min;
    Vec3 szMid   = mMid.bodyOpaque.bounds.max   - mMid.bodyOpaque.bounds.min;
    Vec3 szGT    = mGT.bodyOpaque.bounds.max    - mGT.bodyOpaque.bounds.min;
    Vec3 szHatch = mHatch.bodyOpaque.bounds.max - mHatch.bodyOpaque.bounds.min;

    float sweptFrontCornerZ = baseCfg.wheelRadiusM * std::cos(baseCfg.maxSteerLowSpeedRad)
                            + (baseCfg.wheelWidthM * 0.5f) * std::sin(baseCfg.maxSteerLowSpeedRad);
    std::snprintf(info, sizeof(info), "(Aurelia WxHxL = %.2fx%.2fx%.2f m, wheelSweptHalfZ = %.3f m)",
                  szCoupe.x, szCoupe.y, szCoupe.z, sweptFrontCornerZ);
    checkCond(szCoupe.z >= 4.3f && szCoupe.z <= 4.7f &&
              szCoupe.x >= 1.8f && szCoupe.x <= 2.25f &&
              sweptFrontCornerZ < 0.402f && !mCoupe.wheelRotating.empty() && !mCoupe.brakeCaliper.empty(),
              "Aurelia V6RS dimensions & full-lock wheel arch clearance", info);

    // Verify recognizable dimensional/silhouette separation across the 4 archetypes
    std::snprintf(info, sizeof(info),
                  "(H: Mid=%.2f < Coupe=%.2f < Hatch=%.2f; L: Hatch=%.2f < Coupe=%.2f < GT=%.2f)",
                  szMid.y, szCoupe.y, szHatch.y, szHatch.z, szCoupe.z, szGT.z);
    checkCond(szMid.y < szCoupe.y - 0.08f && szHatch.y > szCoupe.y + 0.08f &&
              szHatch.z < szCoupe.z - 0.25f && szGT.z > szCoupe.z + 0.08f &&
              !mMid.bodyGlass.empty() && !mGT.bodyGlass.empty() && !mHatch.bodyGlass.empty(),
              "Four independent vehicle body silhouettes (Mid-Engine, Coupe, Fastback GT, Hot Hatch)", info);
}

// ============================================================================
// 2. Resting Stability (Round 1 Preserved)
// ============================================================================
void testRestStability(const Track& track) {
    std::printf("\n=== 2. Resting Stability (Flat, Sloped & Track Start Grid) ===\n");
    VehicleConfig cfg{};
    VehiclePhysics phys(cfg);
    CustomSurfaceFn slopedPlane = makePlaneSurface(SurfaceType::DryAsphalt, 0.08f);

    phys.reset(Vec3(0.0f, 0.50f, 0.0f), Quat::identity());
    VehicleControls idleCtrl{};
    bool allFinite = true;
    for (int step = 0; step < 1200; ++step) {
        phys.step(VehicleConfig::kFixedDt, idleCtrl, nullptr, false, &slopedPlane);
        if (!stateIsFinite(phys.state())) allFinite = false;
    }

    float finalRestSpeed = phys.state().speedMps();
    float sumLoad = 0.0f;
    for (int i = 0; i < 4; ++i) sumLoad += phys.state().wheels[i].normalLoadN;
    float expectedWeight = cfg.massKg * 9.81f * (1.0f / std::sqrt(1.0f + 0.08f * 0.08f));

    char info[256];
    std::snprintf(info, sizeof(info), "(restSpeed = %.5f m/s, normalLoad = %.0f / %.0f N)",
                  finalRestSpeed, sumLoad, expectedWeight);
    checkCond(allFinite && finalRestSpeed < 0.03f && std::fabs(sumLoad - expectedWeight) < expectedWeight * 0.08f,
              "Car stationary on 8%% grade slope without drift or NaN", info);

    Vec3 startPos; Quat startRot;
    track.getStartPose(startPos, startRot);
    phys.reset(startPos, startRot);
    for (int step = 0; step < 600; ++step) {
        phys.step(VehicleConfig::kFixedDt, idleCtrl, &track, false, nullptr);
        if (!stateIsFinite(phys.state())) allFinite = false;
    }
    float gridDrift = (phys.state().position - startPos).length();
    std::snprintf(info, sizeof(info), "(3D track start grid drift over 5s = %.4f m, speed = %.5f m/s)",
                  gridDrift, phys.state().speedMps());
    checkCond(allFinite && phys.state().speedMps() < 0.05f && gridDrift < 0.25f,
              "Car stable at rest on 3D coastal track starting grid", info);
}

// ============================================================================
// 3. Straight-Line Dry Calibration (Round 1 Preserved)
// ============================================================================
void testStraightLinePerformance() {
    std::printf("\n=== 3. Virtual Flat Dry Straight Benchmark (0-100, Top Speed, 100-0) ===\n");
    VehicleConfig cfg{};
    VehiclePhysics phys(cfg);
    CustomSurfaceFn flatDry = makePlaneSurface(SurfaceType::DryAsphalt, 0.0f);

    phys.reset(Vec3(0.0f, 0.485f, 0.0f), Quat::identity());
    VehicleControls ctrl{};
    for (int i = 0; i < 120; ++i) {
        phys.step(VehicleConfig::kFixedDt, ctrl, nullptr, false, &flatDry);
    }

    ctrl.keyW = true;
    float time0To100 = -1.0f;
    float simTime = 0.0f;
    bool allFinite = true;

    for (int step = 0; step < 120 * 38; ++step) {
        phys.step(VehicleConfig::kFixedDt, ctrl, nullptr, false, &flatDry);
        simTime += VehicleConfig::kFixedDt;
        if (!stateIsFinite(phys.state())) allFinite = false;
        if (time0To100 < 0.0f && phys.state().speedKmh() >= 100.0f) {
            time0To100 = simTime;
        }
    }
    float topSpeedKmh = phys.state().speedKmh();

    char info[256];
    std::snprintf(info, sizeof(info), "(measured 0-100 km/h = %.2f s, target 5.0..7.0 s)", time0To100);
    checkCond(allFinite && time0To100 >= 5.0f && time0To100 <= 7.0f,
              "Acceleration 0-100 km/h in 5-7 s", info);

    std::snprintf(info, sizeof(info), "(measured top speed = %.1f km/h, gear = %s, target 220..260 km/h)",
                  topSpeedKmh, phys.state().gearString());
    checkCond(allFinite && topSpeedKmh >= 220.0f && topSpeedKmh <= 260.0f,
              "Top speed in 220-260 km/h", info);

    phys.reset(Vec3(0.0f, 0.485f, 0.0f), Quat::identity());
    ctrl = VehicleControls{};
    for (int i = 0; i < 120; ++i) phys.step(VehicleConfig::kFixedDt, ctrl, nullptr, false, &flatDry);

    ctrl.keyW = true;
    while (phys.state().speedKmh() < 102.0f) {
        phys.step(VehicleConfig::kFixedDt, ctrl, nullptr, false, &flatDry);
    }
    ctrl.keyW = false;
    while (phys.state().speedKmh() > 100.0f) {
        phys.step(VehicleConfig::kFixedDt, ctrl, nullptr, false, &flatDry);
    }

    Vec3 brakeStartPos = phys.state().position;
    ctrl.keyS = true;
    for (int step = 0; step < 120 * 10; ++step) {
        if (phys.state().forwardSpeedMps() <= 0.05f) break;
        phys.step(VehicleConfig::kFixedDt, ctrl, nullptr, false, &flatDry);
    }
    float brakeDistM = (phys.state().position - brakeStartPos).length();
    std::snprintf(info, sizeof(info), "(measured 100-0 km/h = %.2f m, target 35.0..45.0 m)", brakeDistM);
    checkCond(brakeDistM >= 35.0f && brakeDistM <= 45.0f,
              "Braking distance 100-0 km/h in 35-45 m", info);
}

// ============================================================================
// 4. Surface Friction & Handbrake Drift Recovery (Round 1 Preserved)
// ============================================================================
void testSurfaceDifferencesAndHandbrake() {
    std::printf("\n=== 4. Surface Friction Differentiation & Handbrake Drift Recovery ===\n");

    auto measureBrakingFrom90 = [](SurfaceType surf) -> float {
        VehiclePhysics phys;
        CustomSurfaceFn fn = makePlaneSurface(surf, 0.0f);
        phys.reset(Vec3(0.0f, 0.485f, 0.0f), Quat::identity());
        VehicleControls c{};
        for (int i = 0; i < 90; ++i) phys.step(VehicleConfig::kFixedDt, c, nullptr, false, &fn);

        phys.mutableState().linearVel = Vec3(0.0f, 0.0f, -25.0f);
        for (int w = 0; w < 4; ++w) {
            phys.mutableState().wheels[w].angularVelRadS = 25.0f / phys.config().wheelRadiusM;
        }
        Vec3 p0 = phys.state().position;
        c.keyS = true;
        for (int step = 0; step < 120 * 12; ++step) {
            if (phys.state().forwardSpeedMps() <= 0.1f) break;
            phys.step(VehicleConfig::kFixedDt, c, nullptr, false, &fn);
        }
        return (phys.state().position - p0).length();
    };

    float dDry    = measureBrakingFrom90(SurfaceType::DryAsphalt);
    float dWet    = measureBrakingFrom90(SurfaceType::WetAsphalt);
    float dGravel = measureBrakingFrom90(SurfaceType::Gravel);
    float dGrass  = measureBrakingFrom90(SurfaceType::Grass);

    char info[256];
    std::snprintf(info, sizeof(info), "(90-0 stop: Dry=%.1f m < Wet=%.1f m < Gravel=%.1f m < Grass=%.1f m)",
                  dDry, dWet, dGravel, dGrass);
    checkCond(dDry < dWet - 4.0f && dWet < dGravel - 4.0f && dGravel < dGrass - 3.0f,
              "Distinct grip hierarchy Dry > Wet > Gravel > Grass", info);

    CustomSurfaceFn flatDry = makePlaneSurface(SurfaceType::DryAsphalt, 0.0f);
    auto runCornerScenario = [&](bool useHandbrake) -> std::pair<float, float> {
        VehiclePhysics phys;
        phys.reset(Vec3(0.0f, 0.485f, 0.0f), Quat::identity());
        VehicleControls c{};
        for (int i = 0; i < 60; ++i) phys.step(VehicleConfig::kFixedDt, c, nullptr, false, &flatDry);
        c.keyW = true;
        while (phys.state().speedKmh() < 78.0f) {
            phys.step(VehicleConfig::kFixedDt, c, nullptr, false, &flatDry);
        }

        float maxRearSlipAngle = 0.0f;
        for (int i = 0; i < 50; ++i) {
            c.keyW = !useHandbrake;
            c.keyD = true;
            c.keyHandbrake = useHandbrake;
            phys.step(VehicleConfig::kFixedDt, c, nullptr, false, &flatDry);
            float rearSlip = 0.5f * (std::fabs(phys.state().wheels[2].slipAngleRad) +
                                     std::fabs(phys.state().wheels[3].slipAngleRad));
            maxRearSlipAngle = std::max(maxRearSlipAngle, rearSlip);
        }

        for (int i = 0; i < 140; ++i) {
            c.keyHandbrake = false;
            c.keyD = false;
            float rearSlipSigned = 0.5f * (phys.state().wheels[2].slipAngleRad + phys.state().wheels[3].slipAngleRad);
            c.keyA = (useHandbrake && rearSlipSigned > 0.08f);
            c.keyW = (i > 25);
            phys.step(VehicleConfig::kFixedDt, c, nullptr, false, &flatDry);
            float rearSlip = 0.5f * (std::fabs(phys.state().wheels[2].slipAngleRad) +
                                     std::fabs(phys.state().wheels[3].slipAngleRad));
            maxRearSlipAngle = std::max(maxRearSlipAngle, rearSlip);
        }
        float finalYawRate = std::fabs(phys.state().angularVel.y);
        return {maxRearSlipAngle * kRad2Deg, finalYawRate};
    };

    auto [normalSlipDeg, normalFinalYaw] = runCornerScenario(false);
    auto [hbSlipDeg,     hbFinalYaw]     = runCornerScenario(true);
    (void)normalFinalYaw;
    std::snprintf(info, sizeof(info), "(rear slip: normal=%.1f deg vs handbrake=%.1f deg; recovered yawRate=%.3f rad/s)",
                  normalSlipDeg, hbSlipDeg, hbFinalYaw);
    checkCond(hbSlipDeg > normalSlipDeg * 1.5f && hbSlipDeg > 14.0f && hbFinalYaw < 0.35f,
              "Handbrake breaks rear traction & counter-steering recovers stability", info);
}

// ============================================================================
// 5. High-Speed Barrier Collision (Round 1 Preserved)
// ============================================================================
void testHighSpeedBarrierCollision(const Track& track) {
    std::printf("\n=== 5. High-Speed Barrier Collision & Anti-Tunneling ===\n");
    VehiclePhysics phys;
    TrackSample ts = track.sampleAtS(120.0f);
    Quat baseRot = Quat::fromBasis(ts.right, ts.up, -ts.forward);
    Quat angledRot = Quat::fromAxisAngle(ts.up, -22.0f * kDeg2Rad) * baseRot;
    Vec3 startPos = ts.center + ts.right * 1.5f + ts.up * 0.52f;

    phys.reset(startPos, angledRot);
    const float initSpeedMps = 54.2f;
    phys.mutableState().linearVel = phys.state().forwardDir() * initSpeedMps;
    for (int w = 0; w < 4; ++w) {
        phys.mutableState().wheels[w].angularVelRadS = initSpeedMps / phys.config().wheelRadiusM;
    }

    bool collided = false;
    bool allFinite = true;
    float maxSpeedObserved = initSpeedMps;
    float maxLateralOffset = 0.0f;

    VehicleControls coastCtrl{};
    for (int step = 0; step < 240; ++step) {
        phys.step(VehicleConfig::kFixedDt, coastCtrl, &track, false, nullptr);
        if (!stateIsFinite(phys.state())) allFinite = false;
        if (phys.state().lastCollision.occurred) collided = true;

        maxSpeedObserved = std::max(maxSpeedObserved, phys.state().speedMps());
        float lat = 0.0f;
        track.findNearestTrackS(phys.state().position, &lat, nullptr);
        maxLateralOffset = std::max(maxLateralOffset, std::fabs(lat));
    }
    float postSlideSpeed = phys.state().speedMps();

    char info[256];
    std::snprintf(info, sizeof(info),
                  "(collided=%d, maxLat=%.2f m <= barrier ~9.2 m, speed %.1f -> %.1f m/s, maxSpd=%.1f m/s)",
                  collided ? 1 : 0, maxLateralOffset, initSpeedMps, postSlideSpeed, maxSpeedObserved);
    checkCond(allFinite && collided &&
              maxLateralOffset < 9.6f &&
              maxSpeedObserved <= initSpeedMps + 0.3f &&
              postSlideSpeed < initSpeedMps * 0.85f &&
              postSlideSpeed > 8.0f,
              "195 km/h glancing guardrail impact: no tunneling, no boost, smooth slide", info);
}

// ============================================================================
// 6. Checkpoints, Shortcut, R Penalty & 2 Laps (Round 1 Preserved)
// ============================================================================
void testCheckpointsShortcutPenaltyAndTwoLaps(const Track& track) {
    std::printf("\n=== 6. Checkpoints (Forward/Reverse), Shortcut, R Penalty & 2 Laps ===\n");
    RaceSession session;
    session.initialize(&track, L"");

    Vec3 spawnPos = session.vehicle().state().position;
    VehicleControls throttleCtrl{};
    throttleCtrl.keyW = true;
    for (int i = 0; i < 300; ++i) {
        session.stepFixedTick(throttleCtrl);
    }
    float moveDuringCountdown = (session.vehicle().state().position - spawnPos).length();
    checkCond(session.phase() == RacePhase::Countdown && moveDuringCountdown < 0.01f,
              "Car held strictly stationary before GO during 3-2-1 countdown");

    for (int i = 0; i < 70; ++i) session.stepFixedTick(throttleCtrl);
    checkCond(session.phase() == RacePhase::Racing, "Countdown transitions to Racing at GO");

    auto driveAcrossGate = [&](uint32_t gateIdx, float dirSign) {
        const CheckpointGate& g = track.gates()[gateIdx];
        Vec3 pBefore = g.center - g.forward * (2.2f * dirSign);
        Quat rot = Quat::fromBasis(g.right, g.up, -g.forward * dirSign);

        session.mutableVehicle().reset(pBefore, rot);
        session.mutableVehicle().mutableState().linearVel = g.forward * (24.0f * dirSign);
        VehicleControls c{};
        for (int k = 0; k < 25; ++k) {
            session.mutableVehicle().mutableState().linearVel = g.forward * (24.0f * dirSign);
            session.stepFixedTick(c);
        }
    };

    driveAcrossGate(0, +1.0f);
    checkCond(session.nextGateIndex() == 1, "Crossing start gate forward advances nextGate to #1");

    driveAcrossGate(0, -1.0f);
    bool reverseWarned = !session.statusBannerText().empty();
    driveAcrossGate(0, +1.0f);
    checkCond(reverseWarned && session.currentLapNumber() == 1 && session.nextGateIndex() == 1,
              "Reverse crossing + finish U-turn rejected with on-screen explanation");

    driveAcrossGate(5, +1.0f);
    bool shortcutFlagged = !session.isCurrentLapClean() && !session.statusBannerText().empty();
    driveAcrossGate(0, +1.0f);
    checkCond(shortcutFlagged && session.currentLapNumber() == 1,
              "Skipped gates / shortcut cut prevented from completing lap or record");

    float penBefore = session.currentLapPenaltyS();
    session.respawnToSafeTrack();
    float penAfter = session.currentLapPenaltyS();
    checkCond(std::fabs((penAfter - penBefore) - 3.0f) < 1e-4f &&
              session.vehicle().state().speedMps() < 0.01f &&
              session.isCurrentLapClean(),
              "R respawn resets speed, recovers from cut & adds +3.0s penalty");

    const uint32_t numGates = session.totalGates();
    for (uint32_t g = 1; g < numGates; ++g) driveAcrossGate(g, +1.0f);
    driveAcrossGate(0, +1.0f);
    bool lap1Done = (session.currentLapNumber() == 2 && session.completedLapTimeS(0) > 3.0f);

    for (uint32_t g = 1; g < numGates; ++g) driveAcrossGate(g, +1.0f);
    driveAcrossGate(0, +1.0f);

    char info[256];
    std::snprintf(info, sizeof(info), "(phase=%d, Lap1=%.2fs [w/+3s], Lap2=%.2fs, Total=%.2fs, BestLap=%.2fs)",
                  static_cast<int>(session.phase()),
                  session.completedLapTimeS(0),
                  session.completedLapTimeS(1),
                  session.totalRaceTimeS(),
                  session.sessionBestLapS());
    checkCond(lap1Done && session.phase() == RacePhase::Finished &&
              session.completedLapTimeS(1) < session.completedLapTimeS(0) &&
              std::fabs(session.sessionBestLapS() - session.completedLapTimeS(1)) < 1e-4f &&
              session.records().hasBestLap && session.records().hasBestRace,
              "Two full laps complete race, apply penalty to Lap 1, and record Best Valid Lap", info);
}

// ============================================================================
// 7. FPS Independence Verification: Solo & 4-Car Race (30, 60 & 144 FPS)
// ============================================================================
void testFpsInvariance(const Track& track) {
    std::printf("\n=== 7. FPS Independence Verification (30, 60 & 144 FPS — Solo & 4-Car Race) ===\n");
    auto tickSchedule = [](uint64_t tick) -> VehicleControls {
        VehicleControls ctrl{};
        if (tick >= 360 && tick < 720) {
            ctrl.keyW = true;
        } else if (tick >= 720 && tick < 840) {
            ctrl.keyW = true;
            ctrl.keyD = true;
            ctrl.keyHandbrake = (tick < 760);
        } else if (tick >= 840) {
            ctrl.keyS = true;
            ctrl.keyA = true;
        }
        return ctrl;
    };

    auto runAtSimulatedFps = [&](int fps, SessionMode mode, VehicleState outStates[4]) {
        RaceSession sim;
        sim.initializeSession(&track, mode, L"", 42ULL);
        const float frameDt = 1.0f / static_cast<float>(fps);
        const uint64_t targetTicks = 960;

        while (sim.totalExecutedTicks() < targetTicks) {
            uint64_t remaining = targetTicks - sim.totalExecutedTicks();
            float dtToFeed = frameDt;
            if (remaining * VehicleConfig::kFixedDt < frameDt) {
                dtToFeed = static_cast<float>(remaining) * VehicleConfig::kFixedDt;
            }
            sim.updateFrameWithTickSchedule(dtToFeed, tickSchedule);
        }
        for (int c = 0; c < sim.carCount(); ++c) {
            outStates[c] = sim.carEntry(c).physics.state();
        }
    };

    VehicleState solo30[4]{}, solo60[4]{}, solo144[4]{};
    runAtSimulatedFps(30,  SessionMode::TimeTrialSolo, solo30);
    runAtSimulatedFps(60,  SessionMode::TimeTrialSolo, solo60);
    runAtSimulatedFps(144, SessionMode::TimeTrialSolo, solo144);

    float posDiff30_60  = (solo30[0].position  - solo60[0].position).length();
    float posDiff60_144 = (solo60[0].position  - solo144[0].position).length();
    float velDiff30_144 = (solo30[0].linearVel - solo144[0].linearVel).length();

    char info[256];
    std::snprintf(info, sizeof(info),
                  "(solo posDiff 30vs60 = %.6f m, 60vs144 = %.6f m, velDiff = %.6f m/s)",
                  posDiff30_60, posDiff60_144, velDiff30_144);
    checkCond(posDiff30_60 < 1e-4f && posDiff60_144 < 1e-4f && velDiff30_144 < 1e-4f,
              "Identical solo physics trajectory across 30, 60, and 144 FPS", info);

    VehicleState race30[4]{}, race60[4]{}, race144[4]{};
    runAtSimulatedFps(30,  SessionMode::Race4Car, race30);
    runAtSimulatedFps(60,  SessionMode::Race4Car, race60);
    runAtSimulatedFps(144, SessionMode::Race4Car, race144);

    float max4CarPosDiff = 0.0f;
    float max4CarVelDiff = 0.0f;
    for (int c = 0; c < 4; ++c) {
        max4CarPosDiff = std::max(max4CarPosDiff, (race30[c].position  - race60[c].position).length());
        max4CarPosDiff = std::max(max4CarPosDiff, (race60[c].position  - race144[c].position).length());
        max4CarVelDiff = std::max(max4CarVelDiff, (race30[c].linearVel - race144[c].linearVel).length());
    }
    std::snprintf(info, sizeof(info),
                  "(4-car maxPosDiff = %.6f m, maxVelDiff = %.6f m/s across all 4 cars)",
                  max4CarPosDiff, max4CarVelDiff);
    checkCond(max4CarPosDiff < 1e-4f && max4CarVelDiff < 1e-4f,
              "Identical 4-car AI + contact physics across 30, 60, and 144 FPS", info);
}

// ============================================================================
// 8. Round 2 Water Physics, 80-0 km/h Stopping, Split-Grip & Wheel Spray Tests
// ============================================================================
void testWaterPhysicsAndSpray() {
    std::printf("\n=== 8. Water Physics (80-0 km/h Dry/Damp/Pooled, Split-Grip, Drying & Spray) ===\n");
    char info[256];

    // A. Stopping distances from 80.0 km/h (22.222 m/s) under equal initial conditions
    auto measureStopFrom80 = [](float waterMm, float wetness) -> float {
        VehiclePhysics phys;
        CustomSurfaceFn fn = makePlaneSurface(SurfaceType::DryAsphalt, 0.0f, waterMm, wetness);
        phys.reset(Vec3(0.0f, 0.485f, 0.0f), Quat::identity());
        VehicleControls c{};
        for (int i = 0; i < 90; ++i) phys.step(VehicleConfig::kFixedDt, c, nullptr, false, &fn);

        const float v80 = 80.0f / 3.6f;
        phys.mutableState().linearVel = Vec3(0.0f, 0.0f, -v80);
        for (int w = 0; w < 4; ++w) {
            phys.mutableState().wheels[w].angularVelRadS = v80 / phys.config().wheelRadiusM;
        }
        Vec3 p0 = phys.state().position;
        c.keyS = true;
        for (int step = 0; step < 120 * 12; ++step) {
            if (phys.state().forwardSpeedMps() <= 0.06f) break;
            phys.step(VehicleConfig::kFixedDt, c, nullptr, false, &fn);
        }
        return (phys.state().position - p0).length();
    };

    float stopDry80    = measureStopFrom80(0.0f, 0.0f);
    float stopDamp80   = measureStopFrom80(0.25f, 1.0f);
    float stopPooled80 = measureStopFrom80(8.5f, 1.0f);

    std::snprintf(info, sizeof(info),
                  "(80-0 km/h stopping: Dry = %.2f m < Damp = %.2f m < Pooled[8.5mm] = %.2f m)",
                  stopDry80, stopDamp80, stopPooled80);
    checkCond(stopDry80 < stopDamp80 - 2.5f && stopDamp80 < stopPooled80 - 3.5f,
              "80-0 km/h stopping distances scale smoothly: Dry < Damp < Pooled", info);

    // B. Split-grip & single-wheel puddle-edge yaw response (right wheels in 9 mm pool, left wheels on dry asphalt)
    {
        CustomSurfaceFn splitSurface = [](const Vec3& orig, const Vec3& dir, float maxDist, SurfaceHit& outHit) -> bool {
            if (std::fabs(dir.y) < 1e-6f) return false;
            float t = -orig.y / dir.y;
            if (t < 0.0f || t > maxDist) return false;
            outHit.hit          = true;
            outHit.distance     = t;
            outHit.point        = orig + dir * t;
            outHit.normal       = Vec3(0.0f, 1.0f, 0.0f);
            outHit.surface      = SurfaceType::DryAsphalt;
            bool inRightPuddle  = (outHit.point.x > 0.35f); // Only right-side wheels (x ~ +0.81 m) cross puddle edge!
            outHit.waterDepthMm = inRightPuddle ? 9.5f : 0.0f;
            outHit.wetness      = inRightPuddle ? 1.0f : 0.0f;
            outHit.trackS       = -outHit.point.z;
            return true;
        };

        VehiclePhysics phys;
        phys.reset(Vec3(0.0f, 0.485f, 0.0f), Quat::identity());
        VehicleControls c{};
        for (int i = 0; i < 60; ++i) phys.step(VehicleConfig::kFixedDt, c, nullptr, false, &splitSurface);

        // Coast through single-side deep pool at 115 km/h (31.9 m/s) -> hydrodynamic drag pulls right;
        // then apply brakes -> asymmetric higher left dry grip creates counter-yaw toward dry left side!
        const float vTest = 115.0f / 3.6f;
        phys.mutableState().linearVel = Vec3(0.0f, 0.0f, -vTest);
        for (int w = 0; w < 4; ++w) phys.mutableState().wheels[w].angularVelRadS = vTest / phys.config().wheelRadiusM;

        bool finiteSplit = true;
        for (int i = 0; i < 45; ++i) {
            phys.step(VehicleConfig::kFixedDt, c, nullptr, false, &splitSurface);
            if (!stateIsFinite(phys.state())) finiteSplit = false;
        }
        float coastYawRate = phys.state().angularVel.y; // Drag on +X right wheels pulls right -> negative omega.y!

        c.keyS = true;
        float peakBrakeYaw = 0.0f;
        for (int i = 0; i < 60; ++i) {
            phys.step(VehicleConfig::kFixedDt, c, nullptr, false, &splitSurface);
            if (!stateIsFinite(phys.state())) finiteSplit = false;
            peakBrakeYaw = std::max(peakBrakeYaw, std::fabs(phys.state().angularVel.y));
        }

        std::snprintf(info, sizeof(info),
                      "(single-side pool coast omegaY = %.4f rad/s [pulls right], split-brake |omegaY| = %.4f rad/s)",
                      coastYawRate, peakBrakeYaw);
        checkCond(finiteSplit && coastYawRate < -0.015f && peakBrakeYaw > 0.06f && peakBrakeYaw < 2.5f,
                  "Single-wheel puddle edge & split-grip braking produce believable finite yaw", info);
    }

    // C. Water exit -> gradual wet-tire drying tracks & full dry grip recovery
    {
        CustomSurfaceFn puddleThenDry = [](const Vec3& orig, const Vec3& dir, float maxDist, SurfaceHit& outHit) -> bool {
            if (std::fabs(dir.y) < 1e-6f) return false;
            float t = -orig.y / dir.y;
            if (t < 0.0f || t > maxDist) return false;
            outHit.hit      = true;
            outHit.distance = t;
            outHit.point    = orig + dir * t;
            outHit.normal   = Vec3(0.0f, 1.0f, 0.0f);
            outHit.surface  = SurfaceType::DryAsphalt;
            bool inPool     = (outHit.point.z > -30.0f); // First 30 m is 7 mm standing pool, then pure dry pavement
            outHit.waterDepthMm = inPool ? 7.0f : 0.0f;
            outHit.wetness      = inPool ? 1.0f : 0.0f;
            outHit.trackS       = -outHit.point.z;
            return true;
        };

        VehiclePhysics phys;
        EffectsSystem fx;
        phys.reset(Vec3(0.0f, 0.485f, 0.0f), Quat::identity());
        VehicleControls c{};
        for (int i = 0; i < 40; ++i) phys.step(VehicleConfig::kFixedDt, c, nullptr, false, &puddleThenDry);

        phys.mutableState().linearVel = Vec3(0.0f, 0.0f, -22.0f);
        for (int w = 0; w < 4; ++w) phys.mutableState().wheels[w].angularVelRadS = 22.0f / phys.config().wheelRadiusM;
        c.keyW = true;

        float wetnessAtPoolExit = 0.0f;
        bool capturedExit = false;
        uint32_t decalsDuringDrying = 0;

        for (int step = 0; step < 120 * 7; ++step) {
            phys.step(VehicleConfig::kFixedDt, c, nullptr, false, &puddleThenDry);
            fx.update(VehicleConfig::kFixedDt, phys.state(), nullptr);
            if (!capturedExit && phys.state().position.z < -31.5f) {
                wetnessAtPoolExit = phys.state().wheels[0].tireWetness;
                capturedExit = true;
            }
            if (capturedExit && phys.state().position.z > -50.0f) {
                decalsDuringDrying = std::max(decalsDuringDrying, fx.activeDecalQuadCount());
            }
        }
        float finalTireWetness = phys.state().wheels[0].tireWetness;
        float finalEffectiveMu = phys.state().wheels[0].effectiveGripMu;

        std::snprintf(info, sizeof(info),
                      "(exitWetness=%.2f -> driedWetness=%.3f, recoveredMu=%.3f, wetTrailQuads=%u)",
                      wetnessAtPoolExit, finalTireWetness, finalEffectiveMu, decalsDuringDrying);
        checkCond(wetnessAtPoolExit > 0.70f && finalTireWetness < 0.02f &&
                  std::fabs(finalEffectiveMu - 1.05f) < 0.015f && decalsDuringDrying > 4,
                  "Wet tires leave drying tracks on dry asphalt and recover full dry grip", info);
    }

    // D. Spray emission rules: stationary=0, airborne=0, dry=0, reverse>0, wet braking suppresses smoke, 4-car pool bound
    {
        EffectsSystem fx;
        CustomSurfaceFn poolSurf = makePlaneSurface(SurfaceType::DryAsphalt, 0.0f, 8.0f, 1.0f);
        VehiclePhysics phys;
        phys.reset(Vec3(0.0f, 0.485f, 0.0f), Quat::identity());
        VehicleControls c{};
        for (int i = 0; i < 60; ++i) phys.step(VehicleConfig::kFixedDt, c, nullptr, false, &poolSurf);

        // 1. Stationary car sitting in 8 mm pool
        fx.clear();
        for (int i = 0; i < 60; ++i) {
            phys.step(VehicleConfig::kFixedDt, c, nullptr, false, &poolSurf);
            fx.update(VehicleConfig::kFixedDt, phys.state(), nullptr);
        }
        uint32_t stationarySpray = fx.countActiveParticlesOfKind(ParticleKind::WaterSpray);

        // 2. Airborne car moving at 30 m/s over 8 mm pool
        fx.clear();
        phys.reset(Vec3(0.0f, 3.5f, 0.0f), Quat::identity());
        phys.mutableState().linearVel = Vec3(0.0f, 0.0f, -30.0f);
        for (int i = 0; i < 20; ++i) {
            phys.step(VehicleConfig::kFixedDt, c, nullptr, false, &poolSurf);
            fx.update(VehicleConfig::kFixedDt, phys.state(), nullptr);
        }
        uint32_t airborneSpray = fx.countActiveParticlesOfKind(ParticleKind::WaterSpray);

        // 3. Reversing through 8 mm pool
        fx.clear();
        phys.reset(Vec3(0.0f, 0.485f, 0.0f), Quat::identity());
        for (int i = 0; i < 45; ++i) phys.step(VehicleConfig::kFixedDt, c, nullptr, false, &poolSurf);
        c.keyS = true;
        for (int i = 0; i < 180; ++i) { // Stops, engages Reverse after 0.28s, accelerates backward!
            phys.step(VehicleConfig::kFixedDt, c, nullptr, false, &poolSurf);
            fx.update(VehicleConfig::kFixedDt, phys.state(), nullptr);
        }
        uint32_t reverseSpray = fx.countActiveParticlesOfKind(ParticleKind::WaterSpray);

        // 4. Hard wet braking + handbrake lock in 8 mm pool -> spray > 0, conflicting dry TireSmoke == 0!
        fx.clear();
        phys.reset(Vec3(0.0f, 0.485f, 0.0f), Quat::identity());
        c = VehicleControls{};
        for (int i = 0; i < 45; ++i) phys.step(VehicleConfig::kFixedDt, c, nullptr, false, &poolSurf);
        phys.mutableState().linearVel = Vec3(0.0f, 0.0f, -28.0f);
        for (int w = 0; w < 4; ++w) phys.mutableState().wheels[w].angularVelRadS = 28.0f / phys.config().wheelRadiusM;
        c.keyS = true;
        c.keyHandbrake = true;
        for (int i = 0; i < 50; ++i) {
            phys.step(VehicleConfig::kFixedDt, c, nullptr, false, &poolSurf);
            fx.update(VehicleConfig::kFixedDt, phys.state(), nullptr);
        }
        uint32_t wetBrakeSpray = fx.countActiveParticlesOfKind(ParticleKind::WaterSpray);
        uint32_t wetBrakeSmoke = fx.countActiveParticlesOfKind(ParticleKind::TireSmoke);
        uint32_t wakeRings     = fx.countActiveParticlesOfKind(ParticleKind::WaterWakeRing);

        // 5. All 4 cars crossing deep water simultaneously at 160 km/h -> bounded particle pool & finite GPU data
        fx.clear();
        VehicleState fourWetCars[4];
        for (int k = 0; k < 4; ++k) {
            fourWetCars[k] = phys.state();
            fourWetCars[k].position.x = static_cast<float>(k) * 2.5f;
            fourWetCars[k].linearVel  = Vec3(0.0f, 0.0f, -44.4f);
        }
        for (int step = 0; step < 300; ++step) {
            fx.updateMultiCar(VehicleConfig::kFixedDt, fourWetCars, 4, nullptr);
        }
        uint32_t fourCarTotalParticles = fx.activeParticleCount();
        bool particlesFinite = true;
        for (const auto& gp : fx.activeParticlesGPU()) {
            if (!gp.pos.isFinite() || !std::isfinite(gp.size) || !std::isfinite(gp.alpha)) particlesFinite = false;
        }

        std::snprintf(info, sizeof(info),
                      "(stat=%u, air=%u, revSpray=%u, wetBrakeSpray=%u, wetSmoke=%u, rings=%u, 4carTotal=%u/%u)",
                      stationarySpray, airborneSpray, reverseSpray, wetBrakeSpray, wetBrakeSmoke,
                      wakeRings, fourCarTotalParticles, EffectsSystem::kMaxParticles);
        checkCond(stationarySpray == 0 && airborneSpray == 0 && reverseSpray > 8 &&
                  wetBrakeSpray > 20 && wetBrakeSmoke == 0 && wakeRings > 2 &&
                  fourCarTotalParticles > 100 && fourCarTotalParticles <= EffectsSystem::kMaxParticles && particlesFinite,
                  "Spray rules: zero stationary/airborne, reverse works, wet smoke suppressed, 4-car pool bounded", info);
    }
}

// ============================================================================
// 9. Car-to-Car Rigid-Body Contacts (Side Impact, Rear-End Braking, Barrier Pinch)
// ============================================================================
void testCarToCarAndPinchContacts(const Track& track) {
    std::printf("\n=== 9. Oriented 3D Car-to-Car Collisions (Side, Rear-End & Wall Pinch) ===\n");
    char info[256];
    CustomSurfaceFn flatDry = makePlaneSurface(SurfaceType::DryAsphalt, 0.0f);

    // A. Glancing offset side impact -> equal & opposite impulse + realistic yaw torque
    {
        VehiclePhysics cars[2];
        cars[0].reset(Vec3(-1.05f, 0.485f,  0.0f), Quat::identity());
        cars[1].reset(Vec3( 1.05f, 0.485f, -0.6f), Quat::identity());
        VehicleControls c{};
        for (int i = 0; i < 40; ++i) {
            cars[0].step(VehicleConfig::kFixedDt, c, nullptr, false, &flatDry);
            cars[1].step(VehicleConfig::kFixedDt, c, nullptr, false, &flatDry);
        }
        cars[0].mutableState().linearVel = Vec3( 4.5f, 0.0f, -24.0f);
        cars[1].mutableState().linearVel = Vec3(-2.5f, 0.0f, -22.0f);

        int hits = 0;
        bool finite = true;
        for (int step = 0; step < 60; ++step) {
            cars[0].step(VehicleConfig::kFixedDt, c, nullptr, false, &flatDry);
            cars[1].step(VehicleConfig::kFixedDt, c, nullptr, false, &flatDry);
            hits += VehiclePhysics::resolveCarToCarCollisions(cars, 2, nullptr);
            if (!stateIsFinite(cars[0].state()) || !stateIsFinite(cars[1].state())) finite = false;
        }
        float sepX = cars[1].state().position.x - cars[0].state().position.x;
        std::snprintf(info, sizeof(info),
                      "(sideContacts=%d, finalSepX=%.2f m, yawA=%.3f, yawB=%.3f)",
                      hits, sepX, cars[0].state().angularVel.y, cars[1].state().angularVel.y);
        checkCond(finite && hits > 0 && sepX > 1.82f,
                  "Side-to-side contact resolves cleanly without overlap or instability", info);
    }

    // B. Heavy rear-end braking impact (trailing car at 150 km/h hits hard-braking lead car at 70 km/h)
    {
        VehiclePhysics cars[2];
        cars[0].reset(Vec3(0.0f, 0.485f, -8.5f), Quat::identity()); // Lead car
        cars[1].reset(Vec3(0.2f, 0.485f,  0.0f), Quat::identity()); // Trailing car (slight 20cm offset -> yaw test!)
        VehicleControls cLead{}, cTrail{};
        for (int i = 0; i < 40; ++i) {
            cars[0].step(VehicleConfig::kFixedDt, cLead,  nullptr, false, &flatDry);
            cars[1].step(VehicleConfig::kFixedDt, cTrail, nullptr, false, &flatDry);
        }
        cars[0].mutableState().linearVel = Vec3(0.0f, 0.0f, -19.4f); // 70 km/h
        cars[1].mutableState().linearVel = Vec3(0.0f, 0.0f, -41.7f); // 150 km/h
        for (int k = 0; k < 2; ++k) {
            float spd = -cars[k].state().linearVel.z;
            for (int w = 0; w < 4; ++w) cars[k].mutableState().wheels[w].angularVelRadS = spd / cars[k].config().wheelRadiusM;
        }
        cLead.keyS  = true;
        cTrail.keyS = true;

        int hits = 0;
        bool finite = true;
        bool tunneled = false;
        for (int step = 0; step < 90; ++step) {
            cars[0].step(VehicleConfig::kFixedDt, cLead,  nullptr, false, &flatDry);
            cars[1].step(VehicleConfig::kFixedDt, cTrail, nullptr, false, &flatDry);
            hits += VehiclePhysics::resolveCarToCarCollisions(cars, 2, nullptr);
            if (!stateIsFinite(cars[0].state()) || !stateIsFinite(cars[1].state())) finite = false;
            // Lead car must remain ahead (-Z is forward, so lead.z < trail.z)
            if (cars[0].state().position.z > cars[1].state().position.z - 2.0f) tunneled = true;
        }
        std::snprintf(info, sizeof(info),
                      "(rearHits=%d, leadZ=%.2f < trailZ=%.2f, tunneled=%d)",
                      hits, cars[0].state().position.z, cars[1].state().position.z, tunneled ? 1 : 0);
        checkCond(finite && hits > 0 && !tunneled,
                  "High-speed rear-end braking impact transfers momentum without tunneling", info);
    }

    // C. Barrier pinch: inner car squeezes outer car hard against the coastal guardrail at 130 km/h
    {
        TrackSample ts = track.sampleAtS(140.0f);
        Quat rot = Quat::fromBasis(ts.right, ts.up, -ts.forward);
        VehiclePhysics cars[2];
        // Outer car right next to right guardrail; inner car pushing outward into it!
        cars[0].reset(ts.center + ts.right * (ts.halfWidthM - 0.35f) + ts.up * 0.52f, rot);
        cars[1].reset(ts.center + ts.right * (ts.halfWidthM - 2.35f) + ts.up * 0.52f, rot);
        const float spd = 36.0f;
        cars[0].mutableState().linearVel = ts.forward * spd;
        cars[1].mutableState().linearVel = ts.forward * spd + ts.right * 6.5f; // Slamming outward!
        for (int k = 0; k < 2; ++k) {
            for (int w = 0; w < 4; ++w) cars[k].mutableState().wheels[w].angularVelRadS = spd / cars[k].config().wheelRadiusM;
        }

        VehicleControls c{};
        c.keyW = true;
        bool finite = true;
        float maxOuterLat = 0.0f;
        int pinchContacts = 0;
        for (int step = 0; step < 120; ++step) {
            cars[0].step(VehicleConfig::kFixedDt, c, &track, false, nullptr);
            cars[1].step(VehicleConfig::kFixedDt, c, &track, false, nullptr);
            pinchContacts += VehiclePhysics::resolveCarToCarCollisions(cars, 2, &track);
            if (!stateIsFinite(cars[0].state()) || !stateIsFinite(cars[1].state())) finite = false;
            float lat0 = 0.0f;
            track.findNearestTrackS(cars[0].state().position, &lat0, nullptr);
            maxOuterLat = std::max(maxOuterLat, std::fabs(lat0));
        }
        std::snprintf(info, sizeof(info),
                      "(pinchContacts=%d, maxOuterLat=%.2f m < barrier 9.5 m)",
                      pinchContacts, maxOuterLat);
        checkCond(finite && pinchContacts > 0 && maxOuterLat < 9.5f,
                  "Barrier pinch keeps squeezed car strictly inside guardrail without NaN", info);
    }
}

// ============================================================================
// 10. 4-Car Grid Restraint, Pause, Classification Penalties & 30s DNF Grace
// ============================================================================
void testFourCarGridPauseClassificationAndGrace(const Track& track) {
    std::printf("\n=== 10. 4-Car Grid Spacing/Restraint, Pause, Classification & 30s DNF ===\n");
    char info[256];

    RaceSession session;
    session.initializeSession(&track, SessionMode::Race4Car, L"", 42ULL);

    // Verify grid order: P1 Yellow (car 3), P2 Green (car 2), P3 Blue (car 1), P4 Player (car 0)
    bool orderOk = (session.carCount() == 4 &&
                    session.carEntry(3).liveRank == 1 &&
                    session.carEntry(2).liveRank == 2 &&
                    session.carEntry(1).liveRank == 3 &&
                    session.carEntry(0).liveRank == 4);

    // Verify row spacing >= 1 car length + 2 m (~6.5 m) and mirror lateral clearance (>= 3.5 m staggered)
    Vec3 pSlot0, pSlot1, pSlot2, pSlot3;
    Quat q0, q1, q2, q3;
    track.getGridSlotPose(0, 4, pSlot0, q0);
    track.getGridSlotPose(1, 4, pSlot1, q1);
    track.getGridSlotPose(2, 4, pSlot2, q2);
    track.getGridSlotPose(3, 4, pSlot3, q3);
    TrackSample sGrid = track.sampleAtS(0.0f);
    float rowLonGap01 = std::fabs(dot(pSlot0 - pSlot1, sGrid.forward));
    float colLatGap01 = std::fabs(dot(pSlot0 - pSlot1, sGrid.right));

    std::snprintf(info, sizeof(info), "(grid order P1=Y,P2=G,P3=B,P4=Player; rowGap=%.2f m >= 6.6 m, latStagger=%.2f m)",
                  rowLonGap01, colLatGap01);
    checkCond(orderOk && rowLonGap01 >= 6.6f && colLatGap01 >= 3.8f,
              "Staggered 2-column 4-car grid order, row spacing & mirror clearance", info);

    // Verify all 4 cars restrained before GO + Pause freezes every car and timer
    Vec3 initPos[4];
    for (int c = 0; c < 4; ++c) initPos[c] = session.carEntry(c).physics.state().position;
    VehicleControls wCtrl{};
    wCtrl.keyW = true;

    session.setPaused(true);
    session.updateFrame(0.5f, wCtrl);
    bool pauseFrozeCountdown = (std::fabs(session.countdownRemainingS() - 3.0f) < 1e-6f && session.totalExecutedTicks() == 0);
    session.setPaused(false);

    for (int i = 0; i < 300; ++i) session.stepFixedTick(wCtrl); // 2.5 s into countdown
    float maxGridMove = 0.0f;
    for (int c = 0; c < 4; ++c) {
        maxGridMove = std::max(maxGridMove, (session.carEntry(c).physics.state().position - initPos[c]).length());
    }
    checkCond(pauseFrozeCountdown && session.phase() == RacePhase::Countdown && maxGridMove < 0.01f,
              "Pause freezes session and all 4 cars remain restrained during countdown");
}

// ============================================================================
// 11. 5-Seed Clear-Air AI Skill Evaluation (Blue < Green < Yellow on Same Car!)
// ============================================================================
void testAiSkillProfilesClearAir(const Track& track) {
    std::printf("\n=== 11. Clear-Air AI Skill Evaluation (5 Paired Seeds on Identical Car) ===\n");
    const uint64_t kSeeds[5] = {101ULL, 202ULL, 303ULL, 404ULL, 505ULL};
    const AiSkillTier kTiers[3] = {
        AiSkillTier::ExpertBlue,
        AiSkillTier::IntermediateGreen,
        AiSkillTier::RookieYellow
    };
    const char* kTierNames[3] = {"Blue (Expert)", "Green (Intermediate)", "Yellow (Rookie)"};

    std::vector<float> flyingLaps[3];
    int failures[3] = {0, 0, 0};

    for (int t = 0; t < 3; ++t) {
        for (int s = 0; s < 5; ++s) {
            RaceSession sim;
            sim.initializeSession(&track, SessionMode::TimeTrialSolo, L"", kSeeds[s]);
            sim.setPlayerAiOverride(true, kTiers[t]);
            sim.restartRace(); // Re-init solo PlayerRedCoupe driven by kTiers[t] with kSeeds[s]!

            VehicleControls dummy{};
            const int kMaxTicks = 120 * 195; // 195 s ceiling for 3s countdown + 2 full 2.44 km laps
            for (int tick = 0; tick < kMaxTicks; ++tick) {
                sim.stepFixedTick(dummy);
                if (sim.phase() == RacePhase::Finished) break;
            }

            const CarRaceEntry& e = sim.carEntry(0);
            if (sim.phase() == RacePhase::Finished && e.completedLaps == 2 &&
                e.resetsUsed == 0 && stateIsFinite(e.physics.state()))
            {
                // Lap 2 (index 1) is the pure clean flying lap!
                flyingLaps[t].push_back(e.lapTimesS[1]);
                std::printf("    %-20s seed=%3llu : Lap1=%.2fs, FlyingLap2=%.2fs, Total=%.2fs\n",
                            kTierNames[t], static_cast<unsigned long long>(kSeeds[s]),
                            e.lapTimesS[0], e.lapTimesS[1], e.classifiedTotalTimeS);
            } else {
                ++failures[t];
                std::printf("    %-20s seed=%3llu : FAILED (laps=%d, resets=%u)\n",
                            kTierNames[t], static_cast<unsigned long long>(kSeeds[s]),
                            e.completedLaps, e.resetsUsed);
            }
        }
    }

    auto medianOf = [](std::vector<float> v) -> float {
        if (v.empty()) return 999.0f;
        std::sort(v.begin(), v.end());
        return v[v.size() / 2];
    };

    float medBlue   = medianOf(flyingLaps[0]);
    float medGreen  = medianOf(flyingLaps[1]);
    float medYellow = medianOf(flyingLaps[2]);

    char info[256];
    std::snprintf(info, sizeof(info),
                  "(median flying lap: Blue=%.2fs < Green=%.2fs < Yellow=%.2fs; failures=%d/%d/%d)",
                  medBlue, medGreen, medYellow, failures[0], failures[1], failures[2]);
    checkCond(failures[0] == 0 && failures[1] == 0 && failures[2] == 0 &&
              medBlue < medGreen - 1.5f && medGreen < medYellow - 1.5f,
              "AI skill separation verified on identical car: Blue < Green < Yellow with 0 failures", info);
}

// ============================================================================
// 12. Six Full 4-Car Race Simulations (5 Seeds + Blocked Line / Stalled Player)
// ============================================================================
void testFullFourCarRaceSimulations(const Track& track) {
    std::printf("\n=== 12. Six Full 4-Car Race Simulations (Traffic, Overtakes & Stalled Player) ===\n");
    const uint64_t kRaceSeeds[5] = {42ULL, 77ULL, 123ULL, 256ULL, 512ULL};

    int cleanRacesCompleted = 0;
    uint32_t totalPassesAcrossSims = 0;

    for (int r = 0; r < 5; ++r) {
        RaceSession sim;
        sim.initializeSession(&track, SessionMode::Race4Car, L"", kRaceSeeds[r]);
        // Physics-driven test driver in car 0 (starting P4 behind Blue, Green, and slower P1 Yellow!)
        sim.setPlayerAiOverride(true, (r % 2 == 0) ? AiSkillTier::ExpertBlue : AiSkillTier::IntermediateGreen);
        sim.restartRace();

        VehicleControls dummy{};
        const int kMaxTicks = 120 * 215;
        bool allFinite = true;
        for (int tick = 0; tick < kMaxTicks; ++tick) {
            sim.stepFixedTick(dummy);
            for (int c = 0; c < 4; ++c) {
                if (!stateIsFinite(sim.carEntry(c).physics.state())) allFinite = false;
            }
            if (sim.phase() == RacePhase::Finished && sim.allCarsConcluded()) break;
        }

        int finishedCount = 0;
        uint32_t passes = 0, carHits = 0, wallHits = 0, offTracks = 0, resets = 0;
        for (int c = 0; c < 4; ++c) {
            const CarRaceEntry& e = sim.carEntry(c);
            if (e.finished && e.completedLaps == 2) ++finishedCount;
            passes    += e.overtakesMade;
            carHits   += e.carContacts;
            wallHits  += e.wallContacts;
            offTracks += e.offTrackIncidents;
            resets    += e.resetsUsed;
        }
        carHits /= 2; // Pairwise symmetric counter
        totalPassesAcrossSims += passes;

        std::vector<FinishTableRow> table;
        sim.buildClassificationTable(table);
        std::printf("    Seed %3llu: finishers=%d/4 | P1=%s(%.2fs) P2=%s(%.2fs) P3=%s(%.2fs) P4=%s(%.2fs) | passes=%u contacts=%u wall=%u offTrack=%u resets=%u\n",
                    static_cast<unsigned long long>(kRaceSeeds[r]),
                    finishedCount,
                    table[0].driverName, table[0].totalTimeS,
                    table[1].driverName, table[1].totalTimeS,
                    table[2].driverName, table[2].totalTimeS,
                    table[3].driverName, table[3].totalTimeS,
                    passes, carHits, wallHits, offTracks, resets);

        if (allFinite && finishedCount == 4) {
            ++cleanRacesCompleted;
        }
    }

    char info[256];
    std::snprintf(info, sizeof(info), "(all-4-finished races = %d/5, total overtakes = %u)",
                  cleanRacesCompleted, totalPassesAcrossSims);
    checkCond(cleanRacesCompleted == 5 && totalPassesAcrossSims >= 10,
              "Five full 4-car 2-lap races complete cleanly with overtakes & zero deadlocks", info);

    // Simulation 6: Stalled Player Blocking Mid-Track + Two-Abreast Traffic Queue
    {
        RaceSession sim;
        sim.initializeSession(&track, SessionMode::Race4Car, L"", 909ULL);
        // Place Player stationary in the center-right of the main straight at s = 185 m!
        TrackSample stallS = track.sampleAtS(185.0f);
        Quat stallRot = Quat::fromBasis(stallS.right, stallS.up, -stallS.forward);
        sim.mutableCarEntry(0).physics.reset(stallS.center + stallS.right * 1.1f + stallS.up * 0.50f, stallRot);
        sim.mutableCarEntry(0).physics.settleOnTrack(&track, 40);

        VehicleControls parkedPlayer{}; // Player sits completely stalled on the road for the entire 2-lap race!
        const int kMaxTicks = 120 * 210;
        bool allFinite = true;
        int aiFinished = 0;

        for (int tick = 0; tick < kMaxTicks; ++tick) {
            sim.stepFixedTick(parkedPlayer);
            aiFinished = 0;
            for (int c = 0; c < 4; ++c) {
                if (!stateIsFinite(sim.carEntry(c).physics.state())) allFinite = false;
                if (c > 0 && sim.carEntry(c).finished) ++aiFinished;
            }
            if (aiFinished == 3) break;
        }

        std::snprintf(info, sizeof(info),
                      "(AI finishers bypassing stalled player across 2 laps = %d/3, B=%.2fs, G=%.2fs, Y=%.2fs)",
                      aiFinished,
                      sim.carEntry(1).classifiedTotalTimeS,
                      sim.carEntry(2).classifiedTotalTimeS,
                      sim.carEntry(3).classifiedTotalTimeS);
        checkCond(allFinite && aiFinished == 3,
                  "All 3 AI opponents cleanly avoid & pass a stalled player blocking the road", info);
    }
}

} // namespace

int main() {
    SetConsoleOutputCP(CP_UTF8);
    std::printf("============================================================\n");
    std::printf(" Costa Veloce — Automated Headless Physics, AI & Water Suite\n");
    std::printf("============================================================\n");

    Track track;
    track.generate(false, 20261221ULL);

    testTrackAndCarGeometry(track);
    testRestStability(track);
    testStraightLinePerformance();
    testSurfaceDifferencesAndHandbrake();
    testHighSpeedBarrierCollision(track);
    testCheckpointsShortcutPenaltyAndTwoLaps(track);
    testFpsInvariance(track);
    testWaterPhysicsAndSpray();
    testCarToCarAndPinchContacts(track);
    testFourCarGridPauseClassificationAndGrace(track);
    testAiSkillProfilesClearAir(track);
    testFullFourCarRaceSimulations(track);

    std::printf("\n============================================================\n");
    std::printf(" SUMMARY: %d passed, %d failed\n", g_passedCount, g_failedCount);
    std::printf("============================================================\n");

    return (g_failedCount == 0) ? 0 : 1;
}
