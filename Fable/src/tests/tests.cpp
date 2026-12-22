// Head-less automatic checks: no window, no GPU. They run the very same track, physics and
// race-rule code as the game. Every check prints its measurements; the process returns a
// non-zero exit code if anything fails.
#include <cstdarg>
#include <cstdio>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <functional>
#include <vector>

#include "../app/effects.h"
#include "../core/game.h"
#include "../gen/car_gen.h"
#include "../gen/textures.h"
#include "../gen/world_gen.h"
#include "../render/rt_caps.h"

using namespace hr;

namespace {

int g_failed = 0, g_checks = 0;

void check(bool ok, const char* fmt, ...) {
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    std::vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    std::printf("  [%s] %s\n", ok ? " OK " : "FAIL", buf);
    ++g_checks;
    if (!ok) ++g_failed;
}
void section(const char* name) { std::printf("\n== %s\n", name); }
double D(float v) { return static_cast<double>(v); }

Quat faceX() { return Quat{}; }

// Simple keyboard-style driver used to complete laps with the real physics.
struct KeyDriver {
    float aLat = 7.2f, aBrake = 4.5f, vMax = 75.0f;
    DriverInput drive(const Track& t, const Vehicle& car) const {
        DriverInput in;
        float s, d;
        t.locate(car.pos, car.trackHint, s, d);
        float v = car.speed();
        float look = 7.0f + 0.45f * v;
        TrackSample tf = t.frameAt(s + look);
        Vec3 target = tf.pos + tf.right * (tf.lineOffset * 0.5f);
        Vec3 local = rotateInv(car.rot, target - car.pos);
        float err = std::atan2(local.z, local.x);
        float want = std::atan(2.0f * car.P.wheelbase * std::sin(err) / look);
        if (want > car.steer + 0.012f) in.right = true;
        else if (want < car.steer - 0.012f) in.left = true;
        float allowed = vMax;
        for (int a = 0; a < 240; a += 3) {
            float k = std::fabs(t.sample(car.trackHint + a).curvature);
            float vc = std::sqrt(aLat / std::max(k, 1e-4f));
            allowed = std::min(allowed, std::sqrt(vc * vc + 2.0f * aBrake * static_cast<float>(a)));
        }
        if (std::fabs(err) > 0.6f) allowed = std::min(allowed, 9.0f);
        if (v < allowed - 0.5f) in.gas = true;
        else if (v > allowed + 1.0f) in.brake = true;
        return in;
    }
};

void settle(Vehicle& v, const IGround& g, int ticks = 240) {
    DriverInput in;
    for (int i = 0; i < ticks; ++i) v.step(g, in, kPhysicsDt, false);
}

// ---------------------------------------------------------------------------------------
void testTrack(const Track& t) {
    section("1. Track geometry and seam");
    TrackReport r = t.report();
    check(r.length >= 2000.0f && r.length <= 3000.0f, "length %.1f m (2000..3000)", D(r.length));
    check(r.minWidth >= 9.0f && r.maxWidth <= 12.0f, "width %.2f..%.2f m (9..12)", D(r.minWidth), D(r.maxWidth));
    check(r.elevationRange >= 35.0f && r.elevationRange <= 60.0f, "elevation range %.1f m (35..60)", D(r.elevationRange));
    check(r.longestStraight >= 350.0f, "longest straight %.1f m (>= 350)", D(r.longestStraight));
    check(r.galleryLength >= 60.0f, "gallery length %.1f m", D(r.galleryLength));
    check(r.minRadius >= 15.0f && r.minRadius < 30.0f, "tightest radius %.1f m (hairpin)", D(r.minRadius));
    check(r.maxGrade < 0.12f, "max grade %.1f %%", D(r.maxGrade * 100.0f));
    check(std::fabs(r.seamPosGap - t.spacing()) < 0.01f, "seam: gap last->first %.4f m, sample spacing %.4f m", D(r.seamPosGap), D(t.spacing()));
    check(r.seamTangentDot > 0.9999f, "seam: tangent dot %.6f", D(r.seamTangentDot));
    check(r.seamCurvatureJump < 0.002f, "seam: curvature jump %.6f 1/m", D(r.seamCurvatureJump));
    check(r.minInnerEdgeMargin > 3.0f, "inner edge: min (radius - inner wall offset) %.2f m (> 3)", D(r.minInnerEdgeMargin));
    check(r.minFrameDot > 0.999f, "no twist: min dot of consecutive normals %.6f", D(r.minFrameDot));
    check(r.selfIntersections == 0, "self intersections: %d", r.selfIntersections);
    check(r.minLegSeparation > 30.0f, "min distance between separate legs %.1f m (> 30)", D(r.minLegSeparation));
    // surface continuity across the start line and along the whole lap
    int miss = 0;
    float maxStep = 0.0f, prevY = 0.0f;
    for (int i = -40; i <= t.count() + 40; ++i) {
        float s = t.wrapS(static_cast<float>(i) * 0.5f);
        Vec3 p = t.pointAt(s, 0.7f);
        SurfaceHit h;
        if (!t.raycast(p + Vec3{0, 2, 0}, {0, -1, 0}, 4.0f, h)) { ++miss; continue; }
        if (i > -40) maxStep = std::max(maxStep, std::fabs(h.pos.y - prevY));
        prevY = h.pos.y;
    }
    check(miss == 0, "surface ray casts along the lap: %d misses", miss);
    check(maxStep < 0.08f, "max height step between 0.5 m samples across the seam %.4f m", D(maxStep));
    float s150 = t.hairpinS() - 150.0f;
    check(s150 > 0.0f && std::fabs(t.frameAt(s150).curvature) < 0.004f, "150 m board position s=%.1f lies on the braking straight", D(s150));
}

void testRest(const Track& t) {
    section("2. Car at rest");
    FlatGround g;
    Vehicle v;
    v.resetAt({0, v.P.cgHeight, 0}, faceX());
    settle(v, g, 600);
    float drift = length(v.pos - Vec3{0, v.P.cgHeight, 0});
    check(drift < 0.01f && v.speed() < 0.002f, "flat ground, no input, 5 s: drift %.5f m, speed %.5f m/s", D(drift), D(v.speed()));
    check(std::fabs(v.wheel[0].load + v.wheel[1].load + v.wheel[2].load + v.wheel[3].load - v.P.mass * 9.81f) < 30.0f,
          "wheel loads sum %.0f N (weight %.0f N)", D(v.wheel[0].load + v.wheel[1].load + v.wheel[2].load + v.wheel[3].load), D(v.P.mass * 9.81f));
    // on the sloped, banked real track with the brake held
    Vehicle w;
    w.reset(t, t.hairpin2S() + 120.0f, 0.0f);
    Vec3 p0 = w.pos;
    DriverInput in;
    in.handbrake = true;
    float maxSpeed = 0.0f;
    for (int i = 0; i < 1200; ++i) { w.step(t, in, kPhysicsDt, false); if (i > 240) maxSpeed = std::max(maxSpeed, w.speed()); }
    check(length(w.pos - p0) < 0.12f && maxSpeed < 0.03f, "6 %% slope, handbrake, 10 s: moved %.4f m, max speed %.4f m/s", D(length(w.pos - p0)), D(maxSpeed));
    check(!v.fault && !w.fault, "no non-finite values");
}

struct Perf { float t100 = -1, brakeDist = -1, top = 0; };

float brakeDistance(Surface surf, float fromKmh) {
    FlatGround g;
    g.surface = Surface::Asphalt;
    Vehicle v;
    v.resetAt({0, v.P.cgHeight, 0}, faceX());
    DriverInput in;
    in.gas = true;
    for (int i = 0; i < 120 * 40 && v.speed() * 3.6f < fromKmh + 0.5f; ++i) v.step(g, in, kPhysicsDt, false);
    in.gas = false;
    for (int i = 0; i < 2000 && v.speed() * 3.6f > fromKmh; ++i) v.step(g, in, kPhysicsDt, false);
    g.surface = surf;
    in.brake = true;
    float x0 = v.pos.x;
    for (int i = 0; i < 120 * 30 && v.speed() > 0.1f; ++i) v.step(g, in, kPhysicsDt, false);
    return v.pos.x - x0;
}

void testPerformance() {
    section("3. Acceleration, braking, top speed (virtual flat dry straight)");
    FlatGround g;
    Vehicle v;
    v.resetAt({0, v.P.cgHeight, 0}, faceX());
    settle(v, g);
    DriverInput in;
    in.gas = true;
    float t = 0.0f, t100 = -1.0f;
    for (int i = 0; i < 120 * 70; ++i) {
        v.step(g, in, kPhysicsDt, false);
        t += kPhysicsDt;
        if (t100 < 0.0f && v.speed() * 3.6f >= 100.0f) t100 = t;
    }
    float top = v.speed() * 3.6f;
    float bd = brakeDistance(Surface::Asphalt, 100.0f);
    check(t100 >= 5.0f && t100 <= 7.0f, "0-100 km/h: %.2f s (5..7)", D(t100));
    check(bd >= 35.0f && bd <= 45.0f, "100-0 km/h: %.2f m (35..45)", D(bd));
    check(top >= 220.0f && top <= 260.0f, "top speed: %.1f km/h (220..260), gear %d, %.0f rpm", D(top), v.gear, D(v.rpm));
    check(std::fabs(v.pos.z) < 0.5f, "straight-line stability: lateral drift %.3f m over the run", D(v.pos.z));
    check(!v.fault, "no non-finite values");
}

float cornerGrip(Surface surf) {   // best lateral acceleration found while slowly tightening a turn at 20 m/s
    FlatGround g;
    g.surface = surf;
    Vehicle v;
    v.resetAt({0, v.P.cgHeight, 0}, faceX());
    DriverInput in;
    float best = 0.0f, filt = 0.0f;
    for (int i = 0; i < 120 * 30; ++i) {
        in.gas = v.speed() < 20.0f;
        float want = 0.004f * static_cast<float>(std::max(0, i - 360)) * kPhysicsDt * 10.0f;   // rad, ramps up slowly
        in.right = i > 360 && v.steer < want;
        Vec3 before = v.vel;
        v.step(g, in, kPhysicsDt, false);
        if (i > 480) {
            Vec3 acc = (v.vel - before) * (1.0f / kPhysicsDt);
            filt = filt * 0.97f + std::fabs(dot(acc, v.right())) * 0.03f;
            best = std::max(best, filt);
        }
    }
    return best;
}

void testSurfaces() {
    section("4. Surfaces");
    float dry = brakeDistance(Surface::Asphalt, 80.0f), wet = brakeDistance(Surface::WetAsphalt, 80.0f);
    float gravel = brakeDistance(Surface::Gravel, 80.0f), grass = brakeDistance(Surface::Grass, 80.0f);
    check(dry < wet && wet < gravel && gravel < grass, "braking 80-0: dry %.1f m < wet %.1f m < gravel %.1f m < grass %.1f m", D(dry), D(wet), D(gravel), D(grass));
    check(wet > dry * 1.2f, "wet asphalt is at least 20 %% longer than dry (%.0f %%)", D((wet / dry - 1.0f) * 100.0f));
    float gd = cornerGrip(Surface::Asphalt), gw = cornerGrip(Surface::WetAsphalt), gg = cornerGrip(Surface::Grass);
    check(gd > gw && gw > gg, "cornering on a skid pad: dry %.2f g, wet %.2f g, grass %.2f g", D(gd / 9.81f), D(gw / 9.81f), D(gg / 9.81f));
    check(gd > 0.9f * 9.81f && gd < 1.35f * 9.81f, "dry cornering limit %.2f g is plausible for a road sports car (0.9..1.35)", D(gd / 9.81f));
}

void testHandbrake() {
    section("5. Handbrake and recovery");
    FlatGround g;
    Vehicle v;
    v.resetAt({0, v.P.cgHeight, 0}, faceX());
    DriverInput in;
    in.gas = true;
    while (v.speed() * 3.6f < 85.0f) v.step(g, in, kPhysicsDt, false);
    // turn in, then pull the handbrake while still steering and on the throttle (three keys together)
    in = DriverInput{};
    in.right = true;
    for (int i = 0; i < 24; ++i) v.step(g, in, kPhysicsDt, false);
    in.handbrake = true;
    in.gas = true;
    auto bodySlip = [&]() { return std::atan2(dot(v.vel, v.right()), std::max(dot(v.vel, v.forward()), 0.1f)); };
    float minRearRoll = 1e9f, maxRearSlip = 0.0f, minFrontRoll = 1e9f;
    for (int i = 0; i < 48; ++i) {
        v.step(g, in, kPhysicsDt, false);
        if (i > 12) {
            minRearRoll = std::min(minRearRoll, std::fabs(v.wheel[kRL].angVel) * v.P.wheelRadius / std::max(v.speed(), 1.0f));
            for (int w = 0; w < 2; ++w) {
                float ground = std::fabs(dot(v.wheel[w].contactVel, v.wheel[w].rollDir));
                minFrontRoll = std::min(minFrontRoll, std::fabs(v.wheel[w].angVel) * v.P.wheelRadius / std::max(ground, 1.0f));
            }
        }
        maxRearSlip = std::max(maxRearSlip, v.wheel[kRR].slipNorm);
    }
    float betaRelease = bodySlip();
    check(minRearRoll < 0.1f, "rear wheels lock under the handbrake: rolling ratio %.3f", D(minRearRoll));
    check(minFrontRoll > 0.6f, "front wheels keep rolling, the car can still be steered: ratio %.2f", D(minFrontRoll));
    check(maxRearSlip > 1.5f, "rear axle is past the friction peak: normalised slip %.2f", D(maxRearSlip));
    // release the handbrake and counter-steer like a keyboard driver would
    in = DriverInput{};
    float t = 0.0f, tRecover = -1.0f, betaPeak = std::fabs(betaRelease), rearRollAfter = 0.0f;
    for (int i = 0; i < 120 * 6; ++i) {
        float beta = bodySlip();
        betaPeak = std::max(betaPeak, std::fabs(beta));
        float predicted = beta + 0.25f * dot(v.angVel, v.up());
        in.left = predicted < -0.04f;    // nose points right of the motion -> steer left
        in.right = predicted > 0.04f;
        v.step(g, in, kPhysicsDt, false);
        t += kPhysicsDt;
        if (i == 30) rearRollAfter = std::fabs(v.wheel[kRL].angVel) * v.P.wheelRadius / std::max(std::fabs(dot(v.wheel[kRL].contactVel, v.wheel[kRL].rollDir)), 1.0f);
        float yaw = std::fabs(dot(v.angVel, v.up()));
        bool calm = std::fabs(beta) < 0.05f && yaw < 0.15f && v.wheel[kRL].slipNorm < 1.0f && v.wheel[kRR].slipNorm < 1.0f;
        if (calm && tRecover < 0.0f) tRecover = t;
        if (!calm && i < 120 * 4) tRecover = -1.0f;
    }
    check(std::fabs(betaRelease) > 0.15f, "the rear steps out: body slip angle %.1f deg at release, peak %.1f deg", D(std::fabs(betaRelease) * kRad2Deg), D(betaPeak * kRad2Deg));
    check(rearRollAfter > 0.8f, "rear wheels spin up again 0.25 s after release: rolling ratio %.2f", D(rearRollAfter));
    check(tRecover > 0.0f && tRecover < 4.0f, "release + counter-steer: grip regained and car straight after %.2f s", D(tRecover));
    check(betaPeak < 1.2f && dot(v.vel, v.forward()) > 0.0f && v.up().y > 0.95f, "no spin: car keeps pointing along its motion, upright");
    check(!v.fault, "no non-finite values");
}

void testCollision(const Track& t) {
    section("6. Body collisions");
    for (float kmh : {120.0f, 250.0f}) {   // head-on into a thin wall
        FlatGround g;
        Vehicle v;
        v.resetAt({0, v.P.cgHeight, 0}, faceX());
        DriverInput in;
        in.gas = true;
        while (v.speed() * 3.6f < kmh - 0.5f) v.step(g, in, kPhysicsDt, false);
        g.hasWall = true;
        g.wallPoint = {v.pos.x + 40.0f, 0, 0};
        float maxPen = 0.0f, vBefore = v.speed(), maxSpeedAfter = 0.0f;
        bool hit = false;
        for (int i = 0; i < 120 * 4; ++i) {
            v.step(g, in, kPhysicsDt, false);
            float nose = v.pos.x + 2.3f;
            maxPen = std::max(maxPen, nose - g.wallPoint.x);
            if (v.impact.valid) hit = true;
            if (hit) maxSpeedAfter = std::max(maxSpeedAfter, v.speed());
        }
        check(hit && maxPen < 0.75f, "head-on %.0f km/h: stopped by the wall, max penetration %.2f m", D(kmh), D(maxPen));
        check(maxSpeedAfter < vBefore * 0.5f, "head-on %.0f km/h: no energy gain (max speed after %.1f m/s, before %.1f m/s)", D(kmh), D(maxSpeedAfter), D(vBefore));
        check(!v.fault, "no non-finite values");
    }
    {   // glancing blow: slides along the wall and loses some speed
        FlatGround g;
        Vehicle v;
        v.resetAt({0, v.P.cgHeight, 0}, faceX());
        DriverInput in;
        in.gas = true;
        while (v.speed() * 3.6f < 140.0f) v.step(g, in, kPhysicsDt, false);
        float ang = 12.0f * kDeg2Rad;
        g.hasWall = true;
        g.wallNormal = normalize(Vec3{-std::sin(ang), 0.0f, -std::cos(ang)});   // wall on the right, closing in
        g.wallPoint = v.pos + Vec3{25.0f, 0.0f, 25.0f * std::tan(ang) + 1.2f};
        in.gas = false;
        float vBefore = v.speed(), minDist = 1e9f, maxSpd = 0.0f;
        Vec3 along = normalize(cross(Vec3{0, 1, 0}, g.wallNormal));
        if (dot(along, v.vel) < 0.0f) along = -along;
        int contactSteps = 0;
        for (int i = 0; i < 120 * 3; ++i) {
            float pre = v.speed();
            v.step(g, in, kPhysicsDt, false);
            minDist = std::min(minDist, dot(v.pos - g.wallPoint, g.wallNormal));
            if (v.impact.valid) { if (contactSteps == 0) vBefore = pre; ++contactSteps; }
            if (contactSteps > 0) maxSpd = std::max(maxSpd, v.speed());
        }
        float vAlong = dot(v.vel, along);
        check(minDist > 0.3f, "glancing 12 deg at 140 km/h: car centre stays on the track side (%.2f m)", D(minDist));
        check(vAlong > vBefore * 0.55f && vAlong < vBefore * 0.99f, "slides along the wall and loses speed: %.1f -> %.1f m/s", D(vBefore), D(vAlong));
        check(maxSpd <= vBefore + 0.01f, "no speed gained from penetration correction (max %.2f m/s)", D(maxSpd));
        check(contactSteps > 0 && contactSteps < 200, "contact without jitter: %d steps with impulses", contactSteps);
    }
    {   // real track: flat out into the first corner without steering
        Vehicle v;
        v.reset(t, t.gridS(), 0.0f);
        DriverInput in;
        in.gas = true;
        float maxOut = -1e9f, topSpeed = 0.0f;
        bool hit = false;
        for (int i = 0; i < 120 * 25; ++i) {
            v.step(t, in, kPhysicsDt, false);
            topSpeed = std::max(topSpeed, v.speed());
            if (v.impact.valid) hit = true;
            float s, d;
            t.locate(v.pos, v.trackHint, s, d);
            const TrackSample& f = t.sample(v.trackHint);
            maxOut = std::max(maxOut, std::max(d - f.wallR, -d - f.wallL));
        }
        check(hit, "no steering: the car reaches a barrier (top speed %.0f km/h)", D(topSpeed * 3.6f));
        check(maxOut < 0.5f, "car centre never leaves the barriers (max %.2f m beyond the wall line)", D(maxOut));
        check(!v.fault, "no non-finite values");
    }
}

void testNoNaN(const Track& t) {
    section("7. Random input soak (fixed seed)");
    Vehicle v;
    v.reset(t, t.gridS(), 0.0f);
    Rng rng(20261221);
    DriverInput in;
    float maxOut = -1e9f, minY = 1e9f, maxY = -1e9f;
    int flips = 0;
    for (int i = 0; i < 120 * 180; ++i) {
        if (i % 37 == 0) {
            in.gas = rng.uniform() < 0.75f;
            in.brake = rng.uniform() < 0.15f;
            in.left = rng.uniform() < 0.3f;
            in.right = rng.uniform() < 0.3f;
            in.handbrake = rng.uniform() < 0.12f;
        }
        v.step(t, in, kPhysicsDt, false);
        float s, d;
        t.locate(v.pos, v.trackHint, s, d);
        const TrackSample& f = t.sample(v.trackHint);
        maxOut = std::max(maxOut, std::max(d - f.wallR, -d - f.wallL));
        minY = std::min(minY, v.pos.y - f.pos.y);
        maxY = std::max(maxY, v.pos.y - f.pos.y);
        if (v.up().y < 0.0f) ++flips;
    }
    check(!v.fault && isFinite(v.pos) && isFinite(v.vel), "180 s of random keys: all values finite");
    check(maxOut < 0.8f, "stays inside the barriers (max %.2f m beyond the wall line)", D(maxOut));
    check(minY > -0.3f && maxY < 2.5f, "height above the road stays sane: %.2f .. %.2f m (upside-down steps: %d)", D(minY), D(maxY), flips);
}

// Moves a point through gate g by 2 m in the given direction and feeds it to the rule code.
void passGate(Game& gm, int g, bool forward, float lateral = 0.0f, float lift = 0.0f) {
    const Gate& gt = gm.track.gates()[static_cast<size_t>(g)];
    Vec3 c = gt.center + gt.right * lateral + gt.up * lift;
    Vec3 a = c - gt.forward, b = c + gt.forward;
    gm.race.raceTime += 1.0;
    if (forward) gm.processMovement(a, b); else gm.processMovement(b, a);
}

void testGates(Game& gm) {
    section("8. Gates in both directions / 9. Short cuts / laps");
    const Track& t = gm.track;
    const int G = static_cast<int>(t.gates().size());
    const Gate& g5 = t.gates()[5];
    Vec3 a = g5.center - g5.forward * 2.0f, b = g5.center + g5.forward * 2.0f;
    check(t.crossGate(5, a, b) == 1, "forward crossing detected (+1)");
    check(t.crossGate(5, b, a) == -1, "backward crossing detected (-1)");
    check(t.crossGate(5, a + g5.right * 60.0f, b + g5.right * 60.0f) == 0, "segment beside the gate is ignored");
    check(t.crossGate(5, a + g5.up * 12.0f, b + g5.up * 12.0f) == 0, "segment 12 m above the gate is ignored (height check)");
    check(t.crossGate(5, a, a + g5.forward * 0.5f) == 0, "segment that stops before the gate is ignored");

    auto fresh = [&]() { gm.restart(); gm.race.phase = RacePhase::Racing; gm.race.countdownTicks = 0; gm.me.lapRunning = true; };
    // (a) a clean race: all gates in order, twice
    fresh();
    for (int lap = 0; lap < kLapsPerRace; ++lap)
        for (int g = 0; g < G; ++g) passGate(gm, g, true);
    check(gm.me.lapsDone == kLapsPerRace - 1 && gm.race.phase == RacePhase::Racing, "gates 0..%d twice: %d lap(s) so far, race still running", G - 1, gm.me.lapsDone);
    passGate(gm, 0, true);
    check(gm.me.lapsDone == kLapsPerRace && gm.race.phase == RacePhase::Finished, "final crossing of the line: %d laps, finished", gm.me.lapsDone);
    check(std::fabs(gm.me.totalTime - (gm.me.lapTimes[0] + gm.me.lapTimes[1])) < 1e-3f, "total %.3f s = lap1 %.3f + lap2 %.3f", D(gm.me.totalTime), D(gm.me.lapTimes[0]), D(gm.me.lapTimes[1]));
    // (b) driving the whole lap backwards
    fresh();
    passGate(gm, 0, true);
    passGate(gm, 0, false);
    for (int g = G - 1; g >= 0; --g) passGate(gm, g, false);
    passGate(gm, 0, true);
    check(gm.me.lapsDone == 0, "a lap driven backwards gives no lap (laps %d, seq %d)", gm.me.lapsDone, gm.me.seq);
    // (c) U-turn at the finish line
    fresh();
    for (int g = 0; g < G; ++g) passGate(gm, g, true);
    passGate(gm, 0, true);
    int lapsAfterOne = gm.me.lapsDone;
    for (int k = 0; k < 5; ++k) { passGate(gm, 0, false); passGate(gm, 0, true); }
    check(lapsAfterOne == 1 && gm.me.lapsDone == 1, "U-turns over the finish line do not add laps (laps %d)", gm.me.lapsDone);
    // (d) missed gate
    fresh();
    for (int g = 0; g < 7; ++g) passGate(gm, g, true);
    passGate(gm, 8, true);
    bool flagged = gm.me.missedGate && gm.me.missedGateIndex == 7;
    for (int g = 9; g < G; ++g) passGate(gm, g, true);
    passGate(gm, 0, true);
    check(flagged && gm.me.lapsDone == 0, "skipping gate 7 is reported and the lap is not counted (laps %d)", gm.me.lapsDone);
    passGate(gm, 7, true);
    check(!gm.me.missedGate && gm.expectedGate() == 8, "returning through gate 7 clears the notice, next gate %d", gm.expectedGate());
    // (e) short cut through a neighbouring section
    fresh();
    for (int g = 0; g < 3; ++g) passGate(gm, g, true);
    for (int g = 20; g < G; ++g) passGate(gm, g, true);
    passGate(gm, 0, true);
    check(gm.me.lapsDone == 0 && gm.me.missedGate, "short cut from gate 2 to gate 20: no lap, notice shown");
    check(gm.records.bestLap <= 0.0f || gm.records.bestLap > 1.0f, "records untouched by invalid laps");
}

void testPenalty(Game& gm) {
    section("10. Respawn penalty");
    gm.restart();
    KeyDriver ai;
    for (int i = 0; i < 3 * kPhysicsHz + 120 * 9; ++i) gm.tick(ai.drive(gm.track, gm.car));
    float before = gm.currentLapTime();
    float sBefore, dBefore;
    gm.track.locate(gm.car.pos, gm.car.trackHint, sBefore, dBefore);
    gm.respawn();
    float after = gm.currentLapTime();
    float sAfter, dAfter;
    gm.track.locate(gm.car.pos, gm.car.trackHint, sAfter, dAfter);
    check(std::fabs(after - before - kRespawnPenalty) < 1e-4f, "R adds exactly %.1f s to the current lap: %.3f -> %.3f", D(kRespawnPenalty), D(before), D(after));
    check(gm.car.speed() < 1e-4f && length(gm.car.angVel) < 1e-4f, "velocities are reset");
    float back = gm.track.deltaS(sBefore, sAfter);
    check(back >= 0.0f && back < 60.0f, "car returned %.1f m back along the track, onto the road (d = %.2f m)", D(back), D(dAfter));
    check(dot(gm.car.forward(), gm.track.frameAt(sAfter).tangent) > 0.99f, "car faces the direction of travel");
    check(gm.me.lapPenalties == 1 && gm.me.penaltiesTotal == 1, "penalty counters: lap %d, total %d", gm.me.lapPenalties, gm.me.penaltiesTotal);
}

void testTwoLaps(Game& gm) {
    section("11. Two full laps with the real physics (keyboard-style AI driver)");
    gm.restart();
    gm.records = Records{};
    KeyDriver ai;
    float held = 0.0f;
    int ticks = 0;
    float topSpeed = 0.0f;
    uint32_t wallBefore = gm.car.wallContacts;
    int stuck = 0;
    for (; ticks < 120 * 420 && gm.race.phase != RacePhase::Finished; ++ticks) {
        Vec3 p = gm.car.pos;
        gm.tick(ai.drive(gm.track, gm.car));
        if (gm.race.phase == RacePhase::Countdown) held = std::max(held, length(gm.car.pos - p));
        topSpeed = std::max(topSpeed, gm.car.speed());
        stuck = (gm.race.phase == RacePhase::Racing && gm.car.speed() < 1.0f) ? stuck + 1 : 0;
        if (stuck > 360) { gm.respawn(); stuck = 0; }   // the driver uses R like a player would
    }
    check(held < 1e-6f, "car is held still during the 3-2-1 countdown (moved %.6f m)", D(held));
    check(gm.race.phase == RacePhase::Finished, "race finished after %.1f s of simulation", D(static_cast<float>(ticks) * kPhysicsDt));
    check(gm.me.lapsDone == kLapsPerRace, "laps counted: %d", gm.me.lapsDone);
    char a[32], b[32], c[32];
    formatTime(gm.me.lapTimes[0], a, sizeof(a));
    formatTime(gm.me.lapTimes[1], b, sizeof(b));
    formatTime(gm.me.totalTime, c, sizeof(c));
    check(gm.me.lapTimes[0] > 40.0f && gm.me.lapTimes[1] > 40.0f, "lap 1 %s (standing start), lap 2 %s, total %s, top speed %.0f km/h", a, b, c, D(topSpeed * 3.6f));
    check(std::fabs(gm.me.totalTime - gm.me.lapTimes[0] - gm.me.lapTimes[1]) < 1e-3f, "total time equals the sum of the laps");
    check(gm.records.bestLap > 0.0f && std::fabs(gm.records.bestLap - std::min(gm.me.lapTimes[0], gm.me.lapTimes[1])) < 1e-4f && gm.race.newRaceRecord, "best lap and race record stored");
    check(!gm.car.fault, "no non-finite values; wall contact steps during the race: %u, respawns: %d", gm.car.wallContacts - wallBefore, gm.me.penaltiesTotal);
    // the record must survive a restart of the program (file round trip)
    Records saved = gm.records;
    gm.records = Records{};
    bool loaded = gm.loadRecords();
    check(loaded && std::fabs(gm.records.bestLap - saved.bestLap) < 0.002f && std::fabs(gm.records.bestRace - saved.bestRace) < 0.002f,
          "record file round trip: best lap %.3f s, best race %.3f s", D(gm.records.bestLap), D(gm.records.bestRace));
    // restart keeps the record and clears the race state
    gm.restart();
    check(gm.me.lapsDone == 0 && gm.me.penaltiesTotal == 0 && gm.race.phase == RacePhase::Countdown && gm.records.bestLap > 0.0f, "restart clears the race state and keeps the record");
}

void testFrameRates(Game& gm) {
    section("12. Fixed step: same per-tick input at 30 / 60 / 144 FPS");
    // inputs are a pure function of the physics tick index
    auto script = [](uint32_t tick) {
        DriverInput in;
        float t = static_cast<float>(tick) * kPhysicsDt;
        in.gas = t > 3.0f && !(t > 9.0f && t < 10.2f);
        in.brake = t > 9.0f && t < 10.0f;
        in.right = (t > 6.0f && t < 6.5f) || (t > 11.5f && t < 13.0f);
        in.left = t > 7.2f && t < 7.6f;
        in.handbrake = t > 12.0f && t < 12.6f;
        return in;
    };
    const uint32_t stop = 120 * 16;
    VehiclePose ref;
    Vec3 refVel;
    bool same = true;
    float maxPosDiff = 0.0f;
    const double fps[3] = {30.0, 60.0, 144.0};
    for (int k = 0; k < 3; ++k) {
        gm.restart();
        int frames = 0, maxSteps = 0;
        while (gm.race.tick < stop && frames < 100000) {
            int n = gm.advance(1.0 / fps[k], script, stop);
            maxSteps = std::max(maxSteps, n);
            ++frames;
        }
        VehiclePose p = gm.car.pose();
        if (k == 0) { ref = p; refVel = gm.car.vel; }
        float diff = length(p.pos - ref.pos);
        maxPosDiff = std::max(maxPosDiff, diff);
        bool identical = std::memcmp(&p.pos, &ref.pos, sizeof(Vec3)) == 0 && std::memcmp(&p.rot, &ref.rot, sizeof(Quat)) == 0 &&
                         std::memcmp(&gm.car.vel, &refVel, sizeof(Vec3)) == 0;
        same = same && identical;
        std::printf("  %5.0f FPS: %5d frames, max %d steps/frame, tick %u, pos (%.4f, %.4f, %.4f), speed %.4f m/s%s\n", fps[k], frames, maxSteps,
                    gm.race.tick, D(p.pos.x), D(p.pos.y), D(p.pos.z), D(gm.car.speed()), identical ? "" : "  <-- differs");
    }
    check(same, "state after %u ticks is bit-identical at 30, 60 and 144 FPS (max position difference %.7f m)", stop, D(maxPosDiff));
    // a long hitch must be clamped and reported instead of exploding the simulation
    gm.restart();
    gm.advance(2.0, script);
    check(gm.stepsLastFrame() == kMaxStepsPerFrame && gm.lostSteps() > 200, "2 s hitch: %d steps simulated, %u steps reported as lost", gm.stepsLastFrame(), gm.lostSteps());
}

}  // namespace

uint64_t hashBytes(const void* data, size_t size) {
    const uint8_t* p = static_cast<const uint8_t*>(data);
    uint64_t h = 1469598103934665603ull;
    for (size_t i = 0; i < size; ++i) { h ^= p[i]; h *= 1099511628211ull; }
    return h;
}

// The car body, the world and the textures are generated by code; they have to fit the physics
// set-up and come out identical on every run (fixed seeds).
void testContent(const Track& t) {
    section("13. Generated content: car dimensions, wheel clearance, reproducibility");
    VehicleParams P;
    CarModel car;
    buildCar(car);
    const CarShape& sh = car.shape;
    Vec3 size = car.bounds.hi - car.bounds.lo;
    check(size.x > 4.35f && size.x < 4.65f && sh.width > 1.85f && sh.width < 1.95f && size.y > 1.1f && car.bounds.hi.y < 1.36f,
          "coupe body %.3f x %.3f x %.3f m (length x width without mirrors x height), %zu triangles", D(size.x), D(sh.width), D(car.bounds.hi.y), car.mesh.i.size() / 3);
    check(std::fabs(sh.wheelbase - P.wheelbase) < 1e-3f && std::fabs(sh.trackFront - P.trackFront) < 1e-3f && std::fabs(sh.trackRear - P.trackRear) < 1e-3f &&
              std::fabs(sh.wheelRadius - P.wheelRadius) < 1e-3f,
          "model and physics agree: wheelbase %.3f m, tracks %.3f / %.3f m, wheel radius %.3f m", D(sh.wheelbase), D(sh.trackFront), D(sh.trackRear), D(sh.wheelRadius));
    ClearanceReport c0 = wheelClearance(sh, P.steerLock, 0.0f), c1 = wheelClearance(sh, P.steerLock, 0.06f);
    check(c0.radial > 0.02f && c0.inner > 0.02f, "front wheel at full lock (%.1f deg), ride height: %.0f mm to the arch, %.0f mm to the inner wall", D(P.steerLock * kRad2Deg),
          D(c0.radial * 1000.0f), D(c0.inner * 1000.0f));
    check(c1.radial >= 0.0f && c1.inner >= 0.0f, "front wheel at full lock, 60 mm bump (visual travel limit): %.0f mm to the arch, %.0f mm to the inner wall", D(c1.radial * 1000.0f),
          D(c1.inner * 1000.0f));
    check(car.body.indexCount > 0 && car.glass.indexCount > 0 && car.wheel.indexCount > 0 && car.caliper.indexCount > 0 && car.steering.indexCount > 0,
          "separate parts: body %u, glass %u, wheel %u, caliper %u, steering wheel %u triangles", car.body.indexCount / 3, car.glass.indexCount / 3, car.wheel.indexCount / 3,
          car.caliper.indexCount / 3, car.steering.indexCount / 3);
    World w1, w2;
    buildWorld(w1, t, 20260u);
    buildWorld(w2, t, 20260u);
    uint64_t h1 = hashBytes(w1.mesh.v.data(), w1.mesh.v.size() * sizeof(Vertex)) ^ hashBytes(w1.trees.data(), w1.trees.size() * sizeof(TreeInstance));
    uint64_t h2 = hashBytes(w2.mesh.v.data(), w2.mesh.v.size() * sizeof(Vertex)) ^ hashBytes(w2.trees.data(), w2.trees.size() * sizeof(TreeInstance));
    check(h1 == h2 && w1.mesh.i == w2.mesh.i && !w1.mesh.v.empty(), "world generated twice from the same seed is identical: %zu vertices, %zu triangles, %zu trees, hash %016llx",
          w1.mesh.v.size(), w1.mesh.i.size() / 3, w1.trees.size(), static_cast<unsigned long long>(h1));
    float worst = -1e9f;
    for (int i = 0; i < t.count(); i += 2) {   // the terrain never pokes through the asphalt
        const TrackSample& sm = t.sample(i);
        for (float d = -sm.halfWidth; d <= sm.halfWidth; d += sm.halfWidth) {
            Vec3 p = sm.pos + sm.right * d + sm.up * Track::profileHeight(sm, d);
            worst = std::max(worst, w1.heightAt(p.x, p.z) - p.y);
        }
    }
    check(worst < -0.05f, "terrain stays below the road surface everywhere on the asphalt (closest %.2f m below)", D(-worst));
    TextureSet a, b;
    generateTextures(a, 128, 7u);
    generateTextures(b, 128, 7u);
    check(!a.albedo.empty() && a.albedo == b.albedo && a.normal == b.normal && a.noise == b.noise, "textures generated twice from the same seed are identical (%d layers, %d mip levels)",
          a.layers, a.mips);
}

// =========================================================================================
// Round 2: four-car race, AI drivers, car-to-car contacts, water
// =========================================================================================
namespace {

double median(std::vector<float> v) {
    std::sort(v.begin(), v.end());
    return v.empty() ? 0.0 : D(v[v.size() / 2]);
}

// Moves the reference point of one car through gate g by 2 m and feeds it to the rule code.
void passGateCar(Game& gm, int car, int g, double time, float fromBack = 1.0f, float toFront = 1.0f) {
    const Gate& gt = gm.track.gates()[static_cast<size_t>(g)];
    gm.race.raceTime = time;
    gm.processMovement(car, gt.center - gt.forward * fromBack, gt.center + gt.forward * toFront);
}

void startSynthetic(Game& gm) {
    gm.restart();
    gm.race.phase = RacePhase::Racing;
    gm.race.countdownTicks = 0;
    gm.race.raceTime = 0.0;
}

void testGrid(Game& gr) {
    section("14. Race grid: order, spacing, alignment, restraint during 3-2-1");
    gr.playerAutopilot = false;
    gr.restart();
    const Track& t = gr.track;
    check(gr.carCount == 4 && gr.race.mode == RaceMode::Race && gr.race.phase == RacePhase::Countdown, "race mode: %d cars on the grid, countdown running", gr.carCount);
    // order: P1 yellow, P2 green, P3 blue, P4 player
    check(gr.cars[kCarYellow].st.position == 1 && gr.cars[kCarGreen].st.position == 2 && gr.cars[kCarBlue].st.position == 3 && gr.cars[kCarPlayer].st.position == 4,
          "grid order P1 %s, P2 %s, P3 %s, P4 %s", driverName(gr.race.order[0]), driverName(gr.race.order[1]), driverName(gr.race.order[2]), driverName(gr.race.order[3]));
    float minRowGap = 1e9f, minSide = 1e9f, maxYaw = 0.0f, minUp = 1.0f, maxNose = -1e9f, maxSpeed = 0.0f, worstLoad = 0.0f;
    float sC[4], dC[4];
    for (int i = 0; i < 4; ++i) {
        const Vehicle& v = gr.cars[i].car;
        Vec3 mid = v.boxCenter();
        int hint = v.trackHint;
        t.locate(mid, hint, sC[i], dC[i]);
        TrackSample f = t.frameAt(sC[i]);
        maxYaw = std::max(maxYaw, std::acos(clampf(dot(v.forward(), f.tangent), -1.0f, 1.0f)));
        minUp = std::min(minUp, dot(v.up(), f.up));
        maxNose = std::max(maxNose, t.deltaS(sC[i], 0.0f) + v.P.halfLength);     // nose relative to the start line (negative = behind it)
        maxSpeed = std::max(maxSpeed, v.speed());
        float load = v.wheel[0].load + v.wheel[1].load + v.wheel[2].load + v.wheel[3].load;
        worstLoad = std::max(worstLoad, std::fabs(load / (v.P.mass * 9.81f) - 1.0f));
    }
    for (int a = 0; a < 4; ++a)
        for (int b = 0; b < 4; ++b) {
            if (a == b) continue;
            float ds = t.deltaS(sC[a], sC[b]);    // a ahead of b by ds
            if (ds <= 0.0f) continue;
            const VehicleParams &A = gr.cars[a].car.P, &B = gr.cars[b].car.P;
            float along = ds - A.halfLength - B.halfLength;                         // tail of a to nose of b
            float side = std::fabs(dC[a] - dC[b]) - A.halfWidth - B.halfWidth - 0.26f;   // 0.13 m per door mirror
            if (std::fabs(dC[a] - dC[b]) < 1.0f) minRowGap = std::min(minRowGap, along + A.halfLength * 2.0f - A.halfLength * 2.0f);
            if (along < 0.0f) minSide = std::min(minSide, side);
            else if (std::fabs(dC[a] - dC[b]) > 1.0f) minSide = std::min(minSide, side);
        }
    // rows: slot lines are kGridRowPitch apart; the longest car is 4.70 m
    float longest = 0.0f;
    for (int i = 0; i < 4; ++i) longest = std::max(longest, gr.cars[i].car.P.halfLength * 2.0f);
    check(kGridRowPitch >= longest + 2.0f, "row pitch %.2f m >= longest car %.2f m + 2 m", D(kGridRowPitch), D(longest));
    float rowStep = 1e9f;
    for (int k = 0; k + 1 < 4; ++k) rowStep = std::min(rowStep, t.deltaS(sC[gr.race.order[k]], sC[gr.race.order[k + 1]]) + gr.cars[gr.race.order[k]].car.P.halfLength - gr.cars[gr.race.order[k + 1]].car.P.halfLength);
    check(std::fabs(rowStep - kGridRowPitch) < 0.05f, "staggered two-column grid: nose-to-nose distance between consecutive places %.2f m", D(rowStep));
    check(minSide > 0.8f, "lateral clearance between the columns incl. door mirrors: %.2f m", D(minSide));
    check(maxNose < -0.5f, "all four cars start behind the line (closest nose %.2f m before it)", D(-maxNose));
    check(maxYaw < 0.02f && minUp > 0.9995f, "cars aligned with the local road: max heading error %.2f deg, min up-vector agreement %.5f", D(maxYaw * kRad2Deg), D(minUp));
    check(maxSpeed < 0.02f && worstLoad < 0.05f, "suspension settled before the countdown: max speed %.4f m/s, wheel loads within %.1f %% of the weight", D(maxSpeed), D(worstLoad * 100.0f));
    // restraint: full throttle from the player during 3-2-1, nobody moves
    Vec3 p0[4];
    for (int i = 0; i < 4; ++i) p0[i] = gr.cars[i].car.pos;
    DriverInput in;
    in.gas = true;
    float moved = 0.0f;
    int ticks = 0;
    while (gr.race.phase == RacePhase::Countdown && ticks < 1000) {
        gr.tick(in);
        ++ticks;
        if (gr.race.phase == RacePhase::Countdown)
            for (int i = 0; i < 4; ++i) moved = std::max(moved, length(gr.cars[i].car.pos - p0[i]));
    }
    check(ticks == 3 * kPhysicsHz + 1 || ticks == 3 * kPhysicsHz, "countdown lasts 3 s (%d ticks)", ticks);
    check(moved < 2e-3f, "every car is restrained during 3-2-1 (max movement %.5f m with the player's throttle held)", D(moved));
    for (int i = 0; i < kPhysicsHz * 2; ++i) gr.tick(in);
    float least = 1e9f;
    for (int i = 0; i < 4; ++i) least = std::min(least, length(gr.cars[i].car.pos - p0[i]));
    check(least > 3.0f, "all four cars leave the grid after GO (least distance after 2 s: %.1f m)", D(least));
    bool lapClock = true;
    for (int i = 0; i < 4; ++i) lapClock = lapClock && !gr.cars[i].st.lapRunning && gr.cars[i].st.lapsDone == 0;
    check(lapClock, "the lap clock of every driver waits for the first crossing of the line");
    gr.playerAutopilot = true;
}

void testRaceRules(Game& gr) {
    section("15. Race rules for four cars: per-car gates, seam ranking, classification, penalties, close finish, DNF");
    const Track& t = gr.track;
    const int G = static_cast<int>(t.gates().size());
    const float L = t.totalLength();
    // (a) independent bookkeeping, first crossing starts lap 1 (interpolated inside the step)
    startSynthetic(gr);
    for (int g = 0; g < 6; ++g) passGateCar(gr, kCarBlue, g, 10.0 + g);
    check(gr.cars[kCarBlue].st.seq == 6 && gr.cars[kCarGreen].st.seq == 0 && gr.me.seq == 0, "gates are counted per car: BLUE %d, GREEN %d, YOU %d", gr.cars[kCarBlue].st.seq, gr.cars[kCarGreen].st.seq, gr.me.seq);
    check(gr.cars[kCarBlue].st.lapRunning && std::fabs(gr.cars[kCarBlue].st.lapStart - (10.0 - 0.5 * static_cast<double>(kPhysicsDt))) < 1e-6 && gr.cars[kCarBlue].st.lapsDone == 0,
          "first crossing after the grid starts lap 1 at the interpolated time %.5f s", gr.cars[kCarBlue].st.lapStart);
    // (b) skipped gate, reverse crossing and short cut for an AI car
    passGateCar(gr, kCarBlue, 7, 20.0);
    check(gr.cars[kCarBlue].st.missedGate && gr.cars[kCarBlue].st.missedGateIndex == 6 && gr.cars[kCarBlue].st.seq == 6, "AI car skipping gate 6 is flagged and gains nothing");
    {
        const Gate& g5 = t.gates()[5];
        gr.processMovement(kCarBlue, g5.center + g5.forward, g5.center - g5.forward);      // back over the last counted gate
        check(gr.cars[kCarBlue].st.seq == 5, "reverse crossing takes the gate away again (seq %d)", gr.cars[kCarBlue].st.seq);
    }
    for (int g = 20; g < G; ++g) passGateCar(gr, kCarGreen, g, 30.0 + g);
    passGateCar(gr, kCarGreen, 0, 70.0);
    check(gr.cars[kCarGreen].st.lapsDone == 0 && gr.cars[kCarGreen].st.seq <= 1, "a cut from the grid to gate 20 gives no lap (seq %d)", gr.cars[kCarGreen].st.seq);
    // (c) two complete laps for every driver; classification by elapsed time plus penalties
    startSynthetic(gr);
    gr.respawn(kCarBlue);                                    // one reset: +3 s for BLUE
    const double base[4] = {0.5, 0.0, 1.0, 4.0};             // BLUE is first on the road, then YOU, GREEN, YELLOW
    for (int lap = 0; lap <= kLapsPerRace; ++lap)
        for (int g = 0; g < G; ++g) {
            if (lap == kLapsPerRace && g > 0) break;
            for (int c = 0; c < 4; ++c) passGateCar(gr, c, g, 20.0 + base[c] + (lap * G + g) * 2.0);
        }
    bool allFinished = true;
    for (int c = 0; c < 4; ++c) allFinished = allFinished && gr.cars[c].st.finished && gr.cars[c].st.lapsDone == kLapsPerRace;
    check(allFinished, "every driver completes %d laps through the ordered gates", kLapsPerRace);
    ResultRow rows[kMaxCars];
    gr.classification(rows);
    check(rows[0].car == kCarPlayer && rows[1].car == kCarGreen && rows[2].car == kCarBlue && rows[3].car == kCarYellow,
          "classification by time + penalties: %s, %s, %s, %s", driverName(rows[0].car), driverName(rows[1].car), driverName(rows[2].car), driverName(rows[3].car));
    check(rows[2].roadOrder == 1 && rows[2].penalties == 1 && rows[2].place == 3, "BLUE crossed the line first but its +3 s penalty drops it to P%d (road order %d, %d penalty)", rows[2].place, rows[2].roadOrder,
          rows[2].penalties);
    check(std::fabs(rows[1].gap - 0.5f) < 2e-3f && std::fabs(rows[2].gap - 2.5f) < 2e-3f && std::fabs(rows[3].gap - 3.5f) < 2e-3f, "gaps to the winner: +%.3f, +%.3f, +%.3f s", D(rows[1].gap), D(rows[2].gap), D(rows[3].gap));
    check(std::fabs(rows[0].bestLap - static_cast<float>(G) * 2.0f) < 2e-3f && gr.race.phase == RacePhase::Finished, "best lap %.3f s reported, phase 'finished' after the player's flag", D(rows[0].bestLap));
    // (d) close finish: two cars cross the line inside the same physics step
    startSynthetic(gr);
    for (int lap = 0; lap <= kLapsPerRace; ++lap)
        for (int g = 0; g < G; ++g) {
            if (lap == kLapsPerRace && g > 0) break;
            bool last = lap == kLapsPerRace;
            passGateCar(gr, kCarBlue, g, 20.0 + (lap * G + g) * 2.0, last ? 1.5f : 1.0f, last ? 0.5f : 1.0f);    // crosses at 75 % of the step
            passGateCar(gr, kCarGreen, g, 20.0 + (lap * G + g) * 2.0, last ? 0.5f : 1.0f, last ? 1.5f : 1.0f);   // crosses at 25 % of the step
        }
    double dtFinish = gr.cars[kCarBlue].st.finishClock - gr.cars[kCarGreen].st.finishClock;
    gr.classification(rows);
    check(std::fabs(dtFinish - 0.5 * static_cast<double>(kPhysicsDt)) < 1e-6 && rows[0].car == kCarGreen && rows[1].car == kCarBlue,
          "same-tick finish separated by the interpolated crossing time: GREEN ahead by %.5f s (half a physics step)", dtFinish);
    // (e) finish seam and neighbouring sections: ranking from laps, gates and progress on the active segment
    startSynthetic(gr);
    for (int g = 0; g < G; ++g) { passGateCar(gr, kCarBlue, g, 5.0); passGateCar(gr, kCarGreen, g, 5.0); passGateCar(gr, kCarPlayer, g, 5.0); }
    passGateCar(gr, kCarGreen, 0, 6.0);                     // GREEN has started lap 2
    passGateCar(gr, kCarYellow, 0, 6.0);                    // YELLOW is a lap down, at the same place on the road
    gr.cars[kCarBlue].car.reset(t, L - 5.0f, -1.5f);        // 5 m before the line
    gr.cars[kCarPlayer].car.reset(t, L - 15.0f, 1.5f);
    gr.cars[kCarGreen].car.reset(t, 5.0f, -1.5f);           // 5 m after the line
    gr.cars[kCarYellow].car.reset(t, 6.0f, 1.5f);
    for (int c = 0; c < 4; ++c) gr.cars[c].parked = true;
    gr.tick(DriverInput{});
    check(gr.cars[kCarGreen].st.position == 1 && gr.cars[kCarBlue].st.position == 2 && gr.me.position == 3 && gr.cars[kCarYellow].st.position == 4,
          "across the finish seam: GREEN (lap 2, +5 m) P%d, BLUE (lap 1, -5 m) P%d, YOU (-15 m) P%d, lapped YELLOW P%d", gr.cars[kCarGreen].st.position, gr.cars[kCarBlue].st.position, gr.me.position,
          gr.cars[kCarYellow].st.position);
    check(std::fabs(gr.cars[kCarGreen].st.progress - gr.cars[kCarBlue].st.progress - 10.0f) < 0.3f, "progress is continuous over the line: GREEN leads BLUE by %.2f m", D(gr.cars[kCarGreen].st.progress - gr.cars[kCarBlue].st.progress));
    {   // two different legs of the track that run close to each other must not be confused
        int bi = 0, bj = 0;
        float best = 1e9f;
        for (int i = 0; i < t.count(); i += 4)
            for (int j = i + 400; j < t.count(); j += 4) {
                if (t.count() - j + i < 400) continue;
                float dd = length(t.sample(i).pos - t.sample(j).pos);
                if (dd < best) { best = dd; bi = i; bj = j; }
            }
        float si = static_cast<float>(bi) * t.spacing(), sj = static_cast<float>(bj) * t.spacing();
        startSynthetic(gr);
        for (int g = 0; g < G; ++g) {
            if (t.gates()[static_cast<size_t>(g)].s <= si) passGateCar(gr, kCarBlue, g, 5.0);
            if (t.gates()[static_cast<size_t>(g)].s <= sj) passGateCar(gr, kCarGreen, g, 5.0);
        }
        gr.cars[kCarBlue].car.reset(t, si, 0.0f);
        gr.cars[kCarGreen].car.reset(t, sj, 0.0f);
        for (int c = 0; c < 4; ++c) gr.cars[c].parked = true;
        gr.tick(DriverInput{});
        float lead = gr.cars[kCarGreen].st.progress - gr.cars[kCarBlue].st.progress;
        check(std::fabs(lead - (sj - si)) < 1.0f, "neighbouring sections %.0f m apart (s = %.0f m and %.0f m): progress difference %.1f m equals the distance along the track", D(best), D(si), D(sj), D(lead));
    }
    // (f) after the player's finish the others get kFinishGrace seconds, then they are classified DNF
    startSynthetic(gr);
    for (int c = 0; c < 4; ++c) gr.cars[c].parked = false;
    for (int lap = 0; lap <= kLapsPerRace; ++lap)
        for (int g = 0; g < G; ++g) {
            if (lap == kLapsPerRace && g > 0) break;
            passGateCar(gr, kCarPlayer, g, 1.0 + (lap * G + g) * 0.5);
        }
    check(gr.race.phase == RacePhase::Finished && !gr.race.complete && std::fabs(gr.race.graceLeft - kFinishGrace) < 1e-3f, "player finished: results are live, the others have %.0f s left", D(gr.race.graceLeft));
    int ticksToComplete = 0;
    while (!gr.race.complete && ticksToComplete < kPhysicsHz * 60) { gr.tick(DriverInput{}); ++ticksToComplete; }
    gr.classification(rows);
    check(gr.race.complete && std::fabs(static_cast<float>(ticksToComplete) * kPhysicsDt - kFinishGrace) < 0.1f, "race closed %.2f s after the player's finish", D(static_cast<float>(ticksToComplete) * kPhysicsDt));
    check(rows[0].car == kCarPlayer && rows[0].finished && rows[1].dnf && rows[2].dnf && rows[3].dnf, "table: P1 YOU, then DNF %s, %s, %s ordered by distance covered", driverName(rows[1].car), driverName(rows[2].car),
          driverName(rows[3].car));
    check(gr.cars[rows[1].car].st.progress >= gr.cars[rows[2].car].st.progress && gr.cars[rows[2].car].st.progress >= gr.cars[rows[3].car].st.progress, "DNF cars keep the order of their progress");
}

struct RaceStats {
    bool allFinished = true;
    int order[4] = {0, 1, 2, 3};
    uint32_t passes = 0, contacts = 0, offTrack = 0, resets = 0, wallSteps = 0;
    float maxPen = 0.0f, hardestContact = 0.0f, simTime = 0.0f;
    uint64_t hash = 0;
};

RaceStats runRace(Game& gr, uint64_t seed, const std::function<void(Game&, int)>& hook = nullptr, float limit = 420.0f) {
    gr.setSeed(seed);
    gr.restart();
    RaceStats r;
    uint32_t wall0[4];
    for (int i = 0; i < 4; ++i) wall0[i] = gr.cars[i].car.wallContacts;
    int ticks = 0;
    for (; ticks < static_cast<int>(limit * static_cast<float>(kPhysicsHz)) && !gr.race.complete; ++ticks) {
        if (hook) hook(gr, ticks);
        gr.tick(DriverInput{});
        for (const RaceEvent& e : gr.events)
            if (e.type == RaceEvent::Contact) r.hardestContact = std::max(r.hardestContact, e.value);
        gr.events.clear();
    }
    r.simTime = static_cast<float>(ticks) * kPhysicsDt;
    for (int i = 0; i < 4; ++i) {
        const DriverState& st = gr.cars[i].st;
        r.allFinished = r.allFinished && st.finished;
        r.order[st.position - 1] = i;
        r.passes += st.passesMade;
        r.contacts += st.contacts;
        r.offTrack += st.offTrack;
        r.resets += st.resets;
        r.wallSteps += gr.cars[i].car.wallContacts - wall0[i];
    }
    r.contacts /= 2;   // every contact is counted for both cars
    r.maxPen = gr.maxPenetration();
    r.hash = gr.stateHash();
    return r;
}

void testFullRaces(Game& gr) {
    section("16. Five full four-car races (physics-driven test driver in the player's car, seeds 42..46)");
    gr.playerAutopilot = true;
    RaceStats first;
    int finished = 0, wins[4] = {0, 0, 0, 0};
    uint32_t passes = 0, contacts = 0, off = 0, resets = 0;
    float maxPen = 0.0f, hardest = 0.0f;
    for (int k = 0; k < 5; ++k) {
        RaceStats r = runRace(gr, 42u + static_cast<uint64_t>(k));
        if (k == 0) first = r;
        ResultRow rows[kMaxCars];
        gr.classification(rows);
        char tt[4][32];
        for (int i = 0; i < 4; ++i) formatTime(rows[i].total, tt[i], sizeof(tt[i]));
        std::printf("  seed %d: %s %s | %s %s | %s %s | %s %s | passes %u, contacts %u (hardest %.1f m/s, max overlap %.0f mm), off-track %u, resets %u, barrier steps %u, %.0f s\n", 42 + k,
                    driverName(rows[0].car), tt[0], driverName(rows[1].car), tt[1], driverName(rows[2].car), tt[2], driverName(rows[3].car), tt[3], r.passes, r.contacts, D(r.hardestContact),
                    D(r.maxPen * 1000.0f), r.offTrack, r.resets, r.wallSteps, D(r.simTime));
        finished += r.allFinished ? 1 : 0;
        ++wins[rows[0].car];
        passes += r.passes; contacts += r.contacts; off += r.offTrack; resets += r.resets;
        maxPen = std::max(maxPen, r.maxPen);
        hardest = std::max(hardest, r.hardestContact);
    }
    check(finished == 5, "all four cars finish both laps in %d of 5 races (no DNF, no deadlock)", finished);
    check(passes >= 10, "overtakes happen: %u position changes on the road in 5 races", passes);
    check(resets <= 2, "resets to the track in 5 races: %u", resets);
    check(maxPen < 0.12f && hardest < 9.0f, "contacts stay light: %u in total, hardest closing speed %.1f m/s, deepest overlap %.0f mm", contacts, D(hardest), D(maxPen * 1000.0f));
    check(off <= 12, "off-track excursions in 5 races: %u", off);
    std::printf("  winners (not prescribed): YOU %d, BLUE %d, GREEN %d, YELLOW %d\n", wins[0], wins[1], wins[2], wins[3]);
    RaceStats again = runRace(gr, 42u);
    check(again.hash == first.hash, "same seed, same race: state hash %016llx reproduced", static_cast<unsigned long long>(again.hash));
    RaceStats other = runRace(gr, 43u);
    check(other.hash != first.hash, "another seed gives another race (driving stream is seeded)");
}

void testTraffic(Game& gr) {
    section("17. Traffic situations: stalled player on the line, blocked apex, spin and rejoin");
    const Track& t = gr.track;
    {   // the player's car stands on the racing line on the main straight
        gr.playerAutopilot = false;
        float sPark = 300.0f;
        auto hook = [&](Game& g, int tick) {
            if (tick == 0) {
                g.cars[0].car.reset(t, sPark, g.line(kCarBlue).offsetAt(sPark));
                g.cars[0].parked = true;
            }
        };
        gr.setSeed(42);
        gr.restart();
        uint32_t hits = 0;
        float hardest = 0.0f;
        int ticks = 0;
        bool done = false;
        for (; ticks < kPhysicsHz * 300 && !done; ++ticks) {
            hook(gr, ticks);
            gr.tick(DriverInput{});
            for (const RaceEvent& e : gr.events)
                if (e.type == RaceEvent::Contact && (e.car == 0 || e.other == 0)) { ++hits; hardest = std::max(hardest, e.value); }
            gr.events.clear();
            done = gr.cars[1].st.finished && gr.cars[2].st.finished && gr.cars[3].st.finished;
        }
        uint32_t resets = gr.cars[1].st.resets + gr.cars[2].st.resets + gr.cars[3].st.resets;
        check(done, "stalled car on the racing line (s = %.0f m): all three AI cars pass it twice and finish (%.0f s)", D(sPark), D(static_cast<float>(ticks) * kPhysicsDt));
        check(hits <= 2 && hardest < 6.0f && resets == 0, "they drive around it: %u touches (hardest %.1f m/s), %u resets", hits, D(hardest), resets);
        gr.cars[0].parked = false;
    }
    {   // the player's car blocks the apex of the hairpin
        float sPark = t.hairpinS() + 22.0f;
        gr.setSeed(43);
        gr.restart();
        gr.cars[0].car.reset(t, sPark, gr.line(kCarBlue).offsetAt(sPark));
        gr.cars[0].parked = true;
        uint32_t hits = 0;
        float hardest = 0.0f;
        int ticks = 0;
        bool done = false;
        for (; ticks < kPhysicsHz * 300 && !done; ++ticks) {
            gr.tick(DriverInput{});
            for (const RaceEvent& e : gr.events)
                if (e.type == RaceEvent::Contact && (e.car == 0 || e.other == 0)) { ++hits; hardest = std::max(hardest, e.value); }
            gr.events.clear();
            done = gr.cars[1].st.finished && gr.cars[2].st.finished && gr.cars[3].st.finished;
        }
        uint32_t resets = gr.cars[1].st.resets + gr.cars[2].st.resets + gr.cars[3].st.resets;
        check(done, "car parked on the apex of the hairpin (s = %.0f m): the AI cars re-plan and finish (%.0f s)", D(sPark), D(static_cast<float>(ticks) * kPhysicsDt));
        check(hits <= 3 && hardest < 6.0f && resets <= 1, "blocked apex: %u touches (hardest %.1f m/s), %u resets", hits, D(hardest), resets);
        gr.cars[0].parked = false;
    }
    {   // a car is spun round in the middle of the pack and has to rejoin
        gr.playerAutopilot = true;
        bool spun = false;
        float spinS = 0.0f;
        auto hook = [&](Game& g, int tick) {
            if (tick == kPhysicsHz * 3 + kPhysicsHz * 14) {
                Vehicle& v = g.cars[kCarGreen].car;
                v.angVel = v.angVel + v.up() * 5.5f;        // a hit on the rear corner
                float d;
                int hint = v.trackHint;
                t.locate(v.pos, hint, spinS, d);
                spun = true;
            }
        };
        RaceStats r = runRace(gr, 44u, hook);
        check(spun && r.allFinished, "GREEN spun at s = %.0f m in traffic: it rejoins and all four cars finish", D(spinS));
        check(r.resets <= 1 && r.hardestContact < 9.0f, "recovery without drama: resets %u, hardest contact %.1f m/s, AI reversing manoeuvres %d", r.resets, D(r.hardestContact), gr.cars[kCarGreen].ai.reverses);
    }
}

void testRaceControl(Game& gr) {
    section("18. Pause, restart, recovery and penalties in the race");
    gr.playerAutopilot = true;
    gr.setSeed(42);
    gr.restart();
    auto noInput = [](uint32_t) { return DriverInput{}; };
    for (int i = 0; i < 600; ++i) gr.advance(1.0 / 60.0, noInput);
    // pause: everything stops together, nothing is owed afterwards
    uint64_t h0 = gr.stateHash();
    uint32_t tick0 = gr.race.tick;
    double clock0 = gr.race.raceTime;
    gr.paused = true;
    for (int i = 0; i < 300; ++i) gr.advance(1.0 / 60.0, noInput);
    check(gr.stateHash() == h0 && gr.race.tick == tick0 && gr.race.raceTime == clock0, "5 s paused: no car moved, race clock %.3f s and tick %u unchanged", clock0, tick0);
    gr.paused = false;
    int steps = gr.advance(1.0 / 60.0, noInput);
    check(steps >= 1 && steps <= 2, "resume: %d physics step(s) in the first 1/60 s frame (no catch-up burst)", steps);
    // player recovery in traffic: clear spot behind the last valid progress, +3 s shown as pending penalty
    for (int i = 0; i < 600; ++i) gr.advance(1.0 / 60.0, noInput);
    float before = gr.me.progress;
    float clockBefore = gr.totalTimeNow(0);
    gr.respawn(0);
    gr.tick(DriverInput{});
    float nearest = 1e9f;
    for (int i = 1; i < 4; ++i) nearest = std::min(nearest, length(gr.cars[i].car.pos - gr.car.pos));
    check(gr.me.penaltiesTotal == 1 && std::fabs(gr.totalTimeNow(0) - clockBefore - kRespawnPenalty - kPhysicsDt) < 1e-3f, "R: +%.0f s on the player's clock at once (%.3f -> %.3f s)", D(kRespawnPenalty), D(clockBefore), D(gr.totalTimeNow(0)));
    check(gr.me.progress <= before + 0.5f && before - gr.me.progress < 80.0f, "R never advances the car: progress %.1f -> %.1f m", D(before), D(gr.me.progress));
    check(nearest > 5.0f, "the reset spot is clear of traffic (nearest car %.1f m away)", D(nearest));
    float p1 = gr.me.progress;
    for (int k = 0; k < 4; ++k) { gr.respawn(0); gr.tick(DriverInput{}); }
    check(gr.me.progress <= p1 + 0.5f && gr.me.penaltiesTotal == 5, "repeated resets cannot be used to gain ground: progress %.1f m, %d penalties", D(gr.me.progress), gr.me.penaltiesTotal);
    // an AI car nose-first in the barrier backs out under control
    gr.restart();
    for (int i = 0; i < kPhysicsHz * 3 + 5; ++i) gr.tick(DriverInput{});
    {
        Driver& b = gr.cars[kCarBlue];
        float s = 420.0f;
        TrackSample f = gr.track.frameAt(s);
        float dWall = f.wallR;
        Vec3 pos = gr.track.pointAt(s, dWall - b.car.P.halfLength - 0.25f, b.car.P.cgHeight + 0.05f);
        Vec3 fwd = normalize(f.right * 0.995f + f.tangent * 0.10f);      // nose against the right-hand barrier
        b.car.resetAt(pos, quatFromBasis(fwd, f.up));
        b.car.trackHint = gr.track.nearestSample(pos, 0, gr.track.count());
        int ticks = 0;
        float sNow = s, dNow = 0.0f;
        bool away = false;
        for (; ticks < kPhysicsHz * 25 && !away; ++ticks) {
            gr.tick(DriverInput{});
            int hint = b.car.trackHint;
            gr.track.locate(b.car.pos, hint, sNow, dNow);
            away = gr.track.deltaS(sNow, s) > 40.0f && b.car.forwardSpeed() > 8.0f;
        }
        check(away && b.ai.reverses >= 1 && b.st.resets == 0, "AI car facing the barrier: reverses %d time(s) and drives on after %.1f s without a reset", b.ai.reverses, D(static_cast<float>(ticks) * kPhysicsDt));
    }
    // an AI car that cannot drive (on its roof) is reset behind its last valid progress with the same penalty
    // (the last car on the road is used: nobody is close behind it who could knock it back onto its wheels)
    {
        int last = 1;
        for (int i = 2; i < gr.carCount; ++i)
            if (gr.cars[i].st.progress < gr.cars[last].st.progress) last = i;
        Driver& g = gr.cars[last];
        float progBefore = g.st.progress;
        int penBefore = g.st.penaltiesTotal;
        Vec3 pos = g.car.pos + g.car.up() * 0.75f;
        g.car.resetAt(pos, g.car.rot * quatAxisAngle({1, 0, 0}, kPi));      // upside down, at rest
        bool reset = false, logged = false;
        int ticks = 0;
        for (; ticks < kPhysicsHz * 40 && !reset; ++ticks) {
            progBefore = g.st.progress;
            gr.tick(DriverInput{});
            for (const RaceEvent& e : gr.events)
                if (e.type == RaceEvent::Reset && e.car == last) logged = true;
            gr.events.clear();
            reset = g.st.resets > 0;
        }
        gr.tick(DriverInput{});
        check(reset && logged && g.st.penaltiesTotal == penBefore + 1, "AI car on its roof: reset after %.1f s, logged, +%.0f s penalty like the player's", D(static_cast<float>(ticks) * kPhysicsDt), D(kRespawnPenalty));
        check(g.st.progress <= progBefore + 0.5f && g.car.up().y > 0.9f, "the reset does not advance the car (progress %.1f -> %.1f m) and puts it on its wheels", D(progBefore), D(g.st.progress));
    }
    // restart clears the whole race state
    Vec3 gridPos[4];
    gr.restart();
    for (int i = 0; i < 4; ++i) gridPos[i] = gr.cars[i].car.pos;
    uint32_t respawnBefore = gr.me.respawnCount;
    for (int i = 0; i < kPhysicsHz * 20; ++i) gr.tick(DriverInput{});
    gr.respawn(0);
    gr.restart();
    bool clean = gr.race.tick == 0 && gr.race.phase == RacePhase::Countdown && gr.events.empty() && gr.race.raceTime == 0.0 && !gr.race.complete;
    float drift = 0.0f;
    for (int i = 0; i < 4; ++i) {
        const DriverState& st = gr.cars[i].st;
        clean = clean && st.seq == 0 && st.lapsDone == 0 && st.penaltiesTotal == 0 && st.contacts == 0 && st.resets == 0 && !st.finished && !st.dnf && !st.lapRunning && gr.cars[i].car.speed() < 0.02f;
        drift = std::max(drift, length(gr.cars[i].car.pos - gridPos[i]));
    }
    check(clean && drift < 1e-4f, "restart: clocks, laps, gates, penalties and statistics cleared, cars back on their grid slots (%.6f m)", D(drift));
    check(gr.me.respawnCount > respawnBefore, "restart bumps the teleport counter (%u -> %u) that makes the game drop wheel tracks, particles, wet trails and reflection history", respawnBefore, gr.me.respawnCount);
}

void testRaceFrameRates(Game& gr) {
    section("19. Four cars: same per-tick input at 30 / 60 / 144 FPS");
    gr.playerAutopilot = false;
    auto script = [](uint32_t tick) {
        DriverInput in;
        float t = static_cast<float>(tick) * kPhysicsDt;
        in.gas = t > 3.0f && !(t > 13.0f && t < 15.0f);
        in.brake = t > 13.0f && t < 14.2f;
        in.right = (t > 7.0f && t < 7.3f) || (t > 16.0f && t < 16.5f);
        in.left = (t > 9.0f && t < 9.3f) || (t > 18.0f && t < 18.4f);
        return in;
    };
    const uint32_t stop = static_cast<uint32_t>(kPhysicsHz) * 24u;
    const double fps[3] = {30.0, 60.0, 144.0};
    uint64_t ref = 0;
    bool same = true;
    for (int k = 0; k < 3; ++k) {
        gr.setSeed(42);
        gr.restart();
        int frames = 0;
        while (gr.race.tick < stop && frames < 100000) { gr.advance(1.0 / fps[k], script, stop); ++frames; }
        uint64_t h = gr.stateHash();
        if (k == 0) ref = h;
        same = same && h == ref;
        std::printf("  %5.0f FPS: %5d frames, tick %u, order %s %s %s %s, hash %016llx\n", fps[k], frames, gr.race.tick, driverName(gr.race.order[0]), driverName(gr.race.order[1]), driverName(gr.race.order[2]),
                    driverName(gr.race.order[3]), static_cast<unsigned long long>(h));
    }
    check(same, "poses, velocities, gates and standings of all four cars are bit-identical at 30, 60 and 144 FPS (tolerance: none)");
    gr.playerAutopilot = true;
}

// One driver profile alone on the track in the given car: flying lap time and incidents.
struct SoloResult { float flying = 0.0f; int wallSteps = 0, offTicks = 0; bool ok = false; };

SoloResult soloLap(const Track& t, int profileId, int carId, uint64_t seed) {
    SoloResult r;
    VehicleParams P = vehicleParams(carId);
    DriverProfile dp = driverProfile(profileId);
    RacingLine line;
    SpeedProfile prof;
    line.build(t, P.halfWidth, 1.6f / std::pow(dp.waterWeight, 1.5f));
    prof.build(line, P, dp);
    AiDriver ai;
    ai.init(&t, &line, &prof, dp, P, seed, 0);
    Vehicle v;
    v.P = P;
    v.reset(t, t.gridS(), t.gridD());
    CarObservation obs[kMaxCars];
    int crossings = 0;
    float clock = 0.0f, lapStart = 0.0f;
    uint32_t wall0 = v.wallContacts;
    for (int i = 0; i < kPhysicsHz * 260 && crossings < 3; ++i) {
        obs[0] = observeCar(t, v);
        DriverInput in = ai.update(v, obs, 1, true, false, kPhysicsDt);
        Vec3 p0 = v.pos;
        v.step(t, in, kPhysicsDt, false);
        clock += kPhysicsDt;
        float frac = 1.0f;
        if (t.crossGate(0, p0, v.pos, &frac) > 0) {
            float tc = clock - kPhysicsDt * (1.0f - frac);
            if (crossings == 2) r.flying = tc - lapStart;      // second full lap = flying lap
            lapStart = tc;
            ++crossings;
        }
        int off = 0;
        for (const WheelState& w : v.wheel)
            if (w.contact && (w.surface == Surface::Gravel || w.surface == Surface::Grass)) ++off;
        if (off >= 3) ++r.offTicks;
    }
    r.wallSteps = static_cast<int>(v.wallContacts - wall0);
    r.ok = crossings >= 3 && !v.fault;
    return r;
}

void testAiProfiles(const Track& t) {
    section("20. AI profiles in clear air: same car, five paired seeds, clean flying laps");
    const int profiles[3] = {kCarBlue, kCarGreen, kCarYellow};
    const char* names[3] = {"Blue / expert", "Green / intermediate", "Yellow / rookie"};
    double med[3] = {0, 0, 0};
    int failures[3] = {0, 0, 0}, walls = 0;
    for (int p = 0; p < 3; ++p) {
        std::vector<float> laps;
        std::printf("  %-22s", names[p]);
        for (uint64_t seed = 1; seed <= 5; ++seed) {
            SoloResult r = soloLap(t, profiles[p], kCarPlayer, seed);
            bool clean = r.ok && r.wallSteps == 0 && r.offTicks == 0;
            if (!clean) ++failures[p];
            walls += r.wallSteps;
            if (r.ok) laps.push_back(r.flying);
            std::printf(" %.3f%s", D(r.flying), clean ? "" : "*");
        }
        med[p] = median(laps);
        std::printf("  -> median %.3f s, %d of 5 not clean\n", med[p], failures[p]);
    }
    check(med[0] > 60.0 && med[0] < med[1] - 1.0 && med[1] < med[2] - 1.0, "median flying laps on the same car: Blue %.3f s < Green %.3f s < Yellow %.3f s (gaps %.2f s and %.2f s)", med[0], med[1], med[2],
          med[1] - med[0], med[2] - med[1]);
    check(failures[0] == 0 && failures[1] == 0, "Blue and Green: no barrier contact and no off-track excursion in 10 runs");
    check(walls == 0 && failures[2] <= 2, "Yellow: recoverable line errors only (%d of 5 runs leave the asphalt, barrier contacts %d)", failures[2], walls);
    // each driver in its own car (the cars are comparable, not identical)
    std::printf("  own cars, seed 1:");
    for (int p = 0; p < 3; ++p) {
        SoloResult r = soloLap(t, profiles[p], profiles[p], 1);
        std::printf(" %s %.3f s%s", driverName(profiles[p]), D(r.flying), r.ok && r.wallSteps == 0 ? "" : "*");
    }
    std::printf("\n");
    // documented starting parameters
    const DriverProfile &b = driverProfile(kCarBlue), &g = driverProfile(kCarGreen), &y = driverProfile(kCarYellow);
    check(b.cornerSpeed == 0.97f && g.cornerSpeed == 0.91f && y.cornerSpeed == 0.84f && b.brakeMargin == 2.0f && g.brakeMargin == 7.0f && y.brakeMargin == 14.0f && b.latency == 0.10f && g.latency == 0.20f &&
              y.latency == 0.32f && b.lineVariation == 0.08f && g.lineVariation == 0.20f && y.lineVariation == 0.38f,
          "profile table: corner speed 0.97 / 0.91 / 0.84, braking margin 2 / 7 / 14 m, latency 0.10 / 0.20 / 0.32 s, line variation 0.08 / 0.20 / 0.38 m");
    // same physical limits for everybody: engine and tyres
    VehicleParams P0 = vehicleParams(kCarPlayer);
    float worstPw = 0.0f;
    for (int c = 1; c < kCarCount; ++c) {
        VehicleParams P = vehicleParams(c);
        float pw = (P.torqueNm[3] / P.mass) / (P0.torqueNm[3] / P0.mass);
        worstPw = std::max(worstPw, std::fabs(pw - 1.0f));
        (void)P;
    }
    check(worstPw < 0.03f, "engine torque per kilogram of the three AI cars within %.1f %% of the player's car; tyre friction table is shared", D(worstPw * 100.0f));
}

// ---- car-to-car contact solver on flat ground
struct Pair {
    FlatGround g;
    Vehicle a, b;
    Vehicle* list[2];
    Pair() { list[0] = &a; list[1] = &b; }
    // one step for both cars + contact solve; returns the events of the step
    int step(const DriverInput& ia, const DriverInput& ib, ContactEvent* ev, int maxEv, double* momentumError = nullptr) {
        Vec3 prev[2] = {a.pos, b.pos};
        a.step(g, ia, kPhysicsDt, false);
        b.step(g, ib, kPhysicsDt, false);
        Vec3 pBefore = a.vel * a.P.mass + b.vel * b.P.mass;
        int n = solveCarContacts(list, 2, prev, kPhysicsDt, ev, maxEv);
        Vec3 pAfter = a.vel * a.P.mass + b.vel * b.P.mass;
        if (momentumError && n > 0) *momentumError = std::max(*momentumError, static_cast<double>(length(pAfter - pBefore) / std::max(length(pBefore), 1.0f)));
        return n;
    }
};

float overlapOf(const Vehicle& a, const Vehicle& b) {
    Vec2 n, pt;
    float depth = 0.0f;
    return boxOverlap(carBox(a), carBox(b), n, depth, pt) ? depth : 0.0f;
}

void testCarContacts() {
    section("21. Car-to-car contacts: glancing touch, rear-end under braking, swept test, squeeze at a wall, pile-up");
    ContactEvent ev[8];
    {   // glancing side touch at 30 m/s
        Pair p;
        p.a.resetAt({0, p.a.P.cgHeight, 0}, faceX());
        p.b.P = vehicleParams(kCarGreen);
        p.b.resetAt({0.5f, p.b.P.cgHeight, 2.25f}, faceX());
        p.a.vel = {30, 0, 0};
        p.b.vel = {30, 0, -0.8f};
        DriverInput in;
        double momErr = 0.0;
        int events = 0;
        float maxPen = 0.0f, hardest = 0.0f;
        for (int i = 0; i < kPhysicsHz * 2; ++i) {
            int n = p.step(in, in, ev, 8, &momErr);
            events += n;
            for (int k = 0; k < n; ++k) hardest = std::max(hardest, ev[k].closingSpeed);
            maxPen = std::max(maxPen, overlapOf(p.a, p.b));
        }
        check(events > 0 && hardest < 1.2f, "glancing touch at 108 km/h: %d contact steps, closing speed %.2f m/s", events, D(hardest));
        Vehicle ref;                                    // the same coast-down without a neighbour
        ref.resetAt({0, ref.P.cgHeight, 0}, faceX());
        ref.vel = {30, 0, 0};
        FlatGround gRef;
        for (int i = 0; i < kPhysicsHz * 2; ++i) ref.step(gRef, in, kPhysicsDt, false);
        check(maxPen < 0.03f && p.a.speed() > ref.speed() - 0.8f && p.b.speed() > ref.speed() - 0.8f && !p.a.fault && !p.b.fault,
              "both cars stay separate (max overlap %.0f mm) and keep going (%.1f / %.1f m/s, free coast-down %.1f m/s)", D(maxPen * 1000.0f), D(p.a.speed()), D(p.b.speed()), D(ref.speed()));
        check(momErr < 1e-4, "impulses are equal and opposite: momentum changed by %.2e (relative) inside the solver", momErr);
        check(std::fabs(dot(p.a.angVel, p.a.up())) < 0.6f && std::fabs(dot(p.b.angVel, p.b.up())) < 0.6f, "no spin from the touch (yaw rates %.2f / %.2f rad/s)", D(dot(p.a.angVel, p.a.up())), D(dot(p.b.angVel, p.b.up())));
    }
    {   // rear-end: the car ahead brakes hard, the follower does not
        Pair p;
        p.a.resetAt({14.0f, p.a.P.cgHeight, 0}, faceX());       // leader
        p.b.P = vehicleParams(kCarYellow);
        p.b.resetAt({0, p.b.P.cgHeight, 0.15f}, faceX());       // follower
        p.a.vel = {40, 0, 0};
        p.b.vel = {46, 0, 0};
        DriverInput brake, coast;
        brake.brake = true;
        int events = 0;
        float firstClosing = 0.0f, sepAfter = -1e9f, maxPen = 0.0f, keBefore = 0.0f, keAfter = 0.0f;
        bool passedThrough = false;
        for (int i = 0; i < kPhysicsHz * 3; ++i) {
            float ke0 = 0.5f * p.a.P.mass * lengthSq(p.a.vel) + 0.5f * p.b.P.mass * lengthSq(p.b.vel);
            Vec3 prev[2] = {p.a.pos, p.b.pos};
            p.a.step(p.g, brake, kPhysicsDt, false);
            p.b.step(p.g, coast, kPhysicsDt, false);
            float keMid = 0.5f * p.a.P.mass * lengthSq(p.a.vel) + 0.5f * p.b.P.mass * lengthSq(p.b.vel);
            int n = solveCarContacts(p.list, 2, prev, kPhysicsDt, ev, 8);
            float ke1 = 0.5f * p.a.P.mass * lengthSq(p.a.vel) + 0.5f * p.b.P.mass * lengthSq(p.b.vel);
            if (n > 0 && events == 0) { firstClosing = ev[0].closingSpeed; sepAfter = p.a.vel.x - p.b.vel.x; keBefore = keMid; keAfter = ke1; }
            events += n;
            maxPen = std::max(maxPen, overlapOf(p.a, p.b));
            if (p.b.pos.x > p.a.pos.x) passedThrough = true;
            (void)ke0;
        }
        check(events > 0 && firstClosing > 3.0f, "rear-end under braking: first impact at %.1f m/s closing speed", D(firstClosing));
        check(!passedThrough && maxPen < 0.12f, "the follower stays behind the leader (max overlap %.0f mm)", D(maxPen * 1000.0f));
        check(sepAfter >= -0.05f && sepAfter < 0.25f * firstClosing, "low restitution: separation speed %.2f m/s after a %.1f m/s impact", D(sepAfter), D(firstClosing));
        check(keAfter <= keBefore + 1.0f, "the impact removes energy (%.0f J -> %.0f J)", D(keBefore), D(keAfter));
    }
    {   // swept test: relative movement per step larger than the car is wide
        Pair p;
        p.a.resetAt({0, p.a.P.cgHeight, 0}, faceX());
        p.b.resetAt({0.3f, p.b.P.cgHeight, 6.9f}, faceX());
        p.b.vel = {0, 0, -540.0f};                                   // 4.5 m per step sideways: from z = +2.4 m to -2.1 m, never overlapping at a step end
        Vec3 prev[2] = {p.a.pos, p.b.pos};
        bool hit = false, swept = false;
        float zMin = 1e9f;
        for (int i = 0; i < 12 && !hit; ++i) {
            prev[0] = p.a.pos; prev[1] = p.b.pos;
            p.b.pos = p.b.pos + p.b.vel * kPhysicsDt;                // free flight, no tyres involved
            int n = solveCarContacts(p.list, 2, prev, kPhysicsDt, ev, 8);
            for (int k = 0; k < n; ++k) { hit = true; swept = swept || ev[k].swept; }
            zMin = std::min(zMin, p.b.pos.z);
        }
        check(hit && swept && zMin > 0.5f, "a car moving 4.5 m per step sideways cannot tunnel through a 1.9 m wide car: caught by the swept test, stopped at z = %.2f m", D(zMin));
        check(p.b.vel.z > -300.0f && p.a.vel.z < -1.0f, "the impulse is shared: struck car %.0f m/s, striker %.0f m/s", D(p.a.vel.z), D(p.b.vel.z));
    }
    {   // squeeze: car A between a wall and car B that steers into it
        Pair p;
        p.g.hasWall = true;
        p.g.wallNormal = {0, 0, 1};
        p.g.wallPoint = {0, 0, -1.2f};                              // wall on the left of A
        p.a.resetAt({0, p.a.P.cgHeight, 0}, faceX());
        p.b.P = vehicleParams(kCarBlue);
        p.b.resetAt({-0.3f, p.b.P.cgHeight, 2.3f}, faceX());
        p.a.vel = {25, 0, 0};
        p.b.vel = {25, 0, 0};
        DriverInput ia, ib;
        ib.left = true;                                             // B turns left into A for a moment
        float maxPen = 0.0f, minWall = 1e9f, maxSpeed = 0.0f;
        int contactSteps = 0;
        for (int i = 0; i < kPhysicsHz * 3; ++i) {
            ib.left = i < 70;
            int n = p.step(ia, ib, ev, 8);
            contactSteps += n > 0 ? 1 : 0;
            maxPen = std::max(maxPen, overlapOf(p.a, p.b));
            minWall = std::min(minWall, p.a.pos.z - p.a.P.halfWidth - p.g.wallPoint.z);
            maxSpeed = std::max(maxSpeed, std::max(p.a.speed(), p.b.speed()));
        }
        check(contactSteps > 0 && maxPen < 0.10f, "squeezed against a wall: car-to-car overlap stays below %.0f mm (%d contact steps)", D(maxPen * 1000.0f), contactSteps);
        check(minWall > -0.25f && maxSpeed < 25.5f && !p.a.fault && !p.b.fault, "the pinned car is not pushed through the wall (%.0f mm) and nobody gains speed (max %.1f m/s)", D(minWall * 1000.0f), D(maxSpeed));
    }
    {   // pile-up: three cars run into a stopped one
        FlatGround g;
        Vehicle cars[4];
        Vehicle* list[4];
        const float speed[4] = {0.0f, 18.0f, 24.0f, 30.0f};
        for (int i = 0; i < 4; ++i) {
            cars[i].P = vehicleParams(i);
            cars[i].resetAt({-static_cast<float>(i) * 9.0f, cars[i].P.cgHeight, 0.2f * static_cast<float>(i % 2)}, faceX());
            cars[i].vel = {speed[i], 0, 0};
            list[i] = &cars[i];
        }
        DriverInput in;
        float maxPen = 0.0f, maxSpeed = 0.0f, lateEnergyGain = 0.0f;
        int events = 0;
        bool finite = true, orderKept = true;
        for (int s = 0; s < kPhysicsHz * 5; ++s) {
            Vec3 prev[4];
            for (int i = 0; i < 4; ++i) { prev[i] = cars[i].pos; cars[i].step(g, in, kPhysicsDt, false); }
            float keMid = 0.0f, keEnd = 0.0f;
            for (int i = 0; i < 4; ++i) keMid += 0.5f * cars[i].P.mass * lengthSq(cars[i].vel);
            events += solveCarContacts(list, 4, prev, kPhysicsDt, ev, 8);
            for (int i = 0; i < 4; ++i) keEnd += 0.5f * cars[i].P.mass * lengthSq(cars[i].vel);
            lateEnergyGain = std::max(lateEnergyGain, keEnd - keMid);
            for (int i = 0; i < 4; ++i) {
                finite = finite && !cars[i].fault && isFinite(cars[i].pos) && isFinite(cars[i].vel);
                maxSpeed = std::max(maxSpeed, cars[i].speed());
                for (int j = i + 1; j < 4; ++j) maxPen = std::max(maxPen, overlapOf(cars[i], cars[j]));
            }
            for (int i = 0; i + 1 < 4; ++i) orderKept = orderKept && cars[i].pos.x > cars[i + 1].pos.x;
        }
        float rest = 0.0f;
        for (int i = 0; i < 4; ++i)
            for (int j = i + 1; j < 4; ++j) rest = std::max(rest, overlapOf(cars[i], cars[j]));
        check(events >= 3 && finite && maxSpeed < 30.5f, "four-car pile-up: %d contact events, all values finite, no car faster than before (%.1f m/s)", events, D(maxSpeed));
        check(maxPen < 0.25f && rest < 0.02f && orderKept, "nobody passes through anybody: max overlap %.0f mm during the crash, %.0f mm at rest", D(maxPen * 1000.0f), D(rest * 1000.0f));
        check(lateEnergyGain < 30.0f, "the solver never adds energy (largest gain in one step %.1f J)", D(lateEnergyGain));
    }
}

// ---- water
float waterBrake(float damp, float mm, float fromKmh) {
    FlatGround g;
    Vehicle v;
    v.resetAt({0, v.P.cgHeight, 0}, faceX());
    DriverInput in;
    in.gas = true;
    for (int i = 0; i < 120 * 40 && v.speed() * 3.6f < fromKmh + 0.5f; ++i) v.step(g, in, kPhysicsDt, false);
    in.gas = false;
    for (int i = 0; i < 2000 && v.speed() * 3.6f > fromKmh; ++i) v.step(g, in, kPhysicsDt, false);
    g.damp = damp;
    g.waterMm = mm;
    in.brake = true;
    float x0 = v.pos.x;
    for (int i = 0; i < 120 * 30 && v.speed() > 0.1f; ++i) v.step(g, in, kPhysicsDt, false);
    return v.pos.x - x0;
}

void testWater(Game& gr) {
    section("22. Water: zones, one shared depth field, braking, split grip, edges, reversing, drying, airborne wheels");
    const Track& t = gr.track;
    const WaterField& w = t.water();
    // ---- zones
    const std::vector<WetZone>& zones = w.zones();
    int separated = 0, pools = 0, films = 0;
    float minCorridor = 1e9f, minDepth = 1e9f, maxDepth = 0.0f, minDry = 1e9f, maxFilm = 0.0f;
    for (size_t i = 0; i < zones.size(); ++i) {
        const WetZone& z = zones[i];
        const WetZone& next = zones[(i + 1) % zones.size()];
        float gap = t.deltaS(next.s0, z.s1);
        if (gap < 0.0f) gap += t.totalLength();
        if (gap >= 40.0f) ++separated;
        minDry = std::min(minDry, gap);
        if (z.maxDepthMm >= 2.0f) {              // a zone with a pool: depth range and a dry way round it are required
            ++pools;
            minCorridor = std::min(minCorridor, z.dryCorridor);
            minDepth = std::min(minDepth, z.maxDepthMm);
            maxDepth = std::max(maxDepth, z.maxDepthMm);
        } else {                                  // a shallow film (the patch after the start line): crossed, not avoided
            ++films;
            maxFilm = std::max(maxFilm, z.maxDepthMm);
        }
        std::printf("  %-22s s %7.1f..%7.1f m  d %+5.1f..%+5.1f m  deepest %4.1f mm  pooled %5.1f m2  dry passage %4.1f m  (%s)\n", z.name, D(z.s0), D(z.s1), D(z.d0), D(z.d1), D(z.maxDepthMm), D(z.pooledArea),
                    D(z.dryCorridor), z.where);
    }
    check(zones.size() >= 6 && separated >= 6, "%zu wet zones per lap, %d of them followed by at least 40 m of dry road (shortest dry gap %.0f m inside the pair on the straight)", zones.size(), separated, D(minDry));
    check(pools >= 6 && minDepth >= 2.0f && maxDepth <= 12.0f, "%d zones hold pools, %.1f .. %.1f mm deep at their deepest point (required range 2..12 mm)", pools, D(minDepth), D(maxDepth));
    check(films >= 1 && maxFilm < 2.0f, "%d zone(s) are shallow films without a pool: at most %.1f mm of water", films, D(maxFilm));
    check(minCorridor >= 2.6f, "a dry passage of at least %.1f m (a car is 1.9 m wide) exists beside every pool", D(minCorridor));
    {   // the film may lie across the whole road because it is harmless: grip in it stays close to damp asphalt
        float worst = 1.0f;
        for (float v = 20.0f; v <= 70.0f; v += 10.0f) worst = std::min(worst, wetGripFactor(1.0f, maxFilm, v, 1.0f, 0.0f));
        check(worst > 0.78f, "the deepest film (%.1f mm) leaves at least %.0f %% of the dry grip at any speed up to 250 km/h", D(maxFilm), D(worst * 100.0f));
    }
    // ---- one field for rendering, tyres, AI and effects
    {
        Rng rng(4242);
        float maxTex = 0.0f, maxTyre = 0.0f;
        int wetHits = 0;
        const std::vector<uint8_t>& tex = w.texels();
        for (int k = 0; k < 4000; ++k) {
            const WetZone& z = zones[static_cast<size_t>(k) % zones.size()];
            float s = lerpf(z.s0, z.s1, rng.uniform()), d = lerpf(z.d0, z.d1, rng.uniform());
            // what the GPU sampler returns: bilinear filter over the same 8-bit texels (repeat in s, clamp in d)
            float fu = t.wrapS(s) / t.totalLength() * static_cast<float>(WaterField::kNs) - 0.5f;
            float fv = (d - WaterField::kDMin) / (WaterField::kDMax - WaterField::kDMin) * static_cast<float>(WaterField::kNd) - 0.5f;
            int u0 = static_cast<int>(std::floor(fu)), v0 = static_cast<int>(std::floor(fv));
            float au = fu - static_cast<float>(u0), av = fv - static_cast<float>(v0);
            auto at = [&](int u, int v) {
                u = ((u % WaterField::kNs) + WaterField::kNs) % WaterField::kNs;
                v = std::clamp(v, 0, WaterField::kNd - 1);
                return WaterField::decode(tex[static_cast<size_t>(v) * WaterField::kNs + static_cast<size_t>(u)]);
            };
            float gpu = lerpf(lerpf(at(u0, v0), at(u0 + 1, v0), au), lerpf(at(u0, v0 + 1), at(u0 + 1, v0 + 1), au), av);
            maxTex = std::max(maxTex, std::fabs(gpu - w.sampleMm(s, d)));
            // what a tyre contact reports at the same place
            Vec3 p = t.pointAt(s, d, 0.5f);
            SurfaceHit h;
            if (t.raycast(p, -t.frameAt(s).up, 2.0f, h)) {
                maxTyre = std::max(maxTyre, std::fabs(h.waterMm - w.depthMm(h.s, h.d)));
                if (h.waterMm > 0.0f) ++wetHits;
            }
        }
        check(tex.size() == static_cast<size_t>(WaterField::kNs) * WaterField::kNd && maxTex < 1e-3f, "renderer texture (%d x %d, 8 bit) and physics sampler agree: max difference %.5f mm over 4000 points", WaterField::kNs,
              WaterField::kNd, D(maxTex));
        check(maxTyre < 1e-4f && wetHits > 500, "tyre contact ray casts read the same field: max difference %.5f mm (%d wet hits)", D(maxTyre), wetHits);
        // the AI plan carries the depth under its wheel tracks from the same field
        const RacingLine& ln = gr.line(kCarGreen);
        float maxAi = 0.0f;
        for (int i = 0; i < ln.n; i += 7) {
            float s = static_cast<float>(i) * ln.ds, d = ln.offset[static_cast<size_t>(i)];
            float direct = std::max(w.depthMm(s, d - 0.8f), w.depthMm(s, d + 0.8f));
            maxAi = std::max(maxAi, std::fabs(direct - ln.waterMm[static_cast<size_t>(i)]));
        }
        check(maxAi < 0.35f, "AI racing line stores the water depth under its wheel tracks from the same field (max difference %.2f mm)", D(maxAi));
    }
    // ---- braking distances from 80 km/h
    float dry = waterBrake(0.0f, 0.0f, 80.0f), damp = waterBrake(1.0f, 0.0f, 80.0f), film = waterBrake(1.0f, 2.0f, 80.0f), pool = waterBrake(1.0f, 7.0f, 80.0f);
    check(dry < damp && damp < film && film < pool, "braking 80-0 km/h: dry %.1f m < damp %.1f m < 2 mm film %.1f m < 7 mm pool %.1f m", D(dry), D(damp), D(film), D(pool));
    check(damp > dry * 1.08f && pool > dry * 1.25f && pool < dry * 2.2f, "damp asphalt +%.0f %%, pooled +%.0f %% (no ice rink, no binary switch)", D((damp / dry - 1.0f) * 100.0f), D((pool / dry - 1.0f) * 100.0f));
    // grip falls smoothly with depth and speed
    {
        float prev = 2.0f, maxStep = 0.0f;
        bool monotone = true;
        for (float mm = 0.0f; mm <= 12.0f; mm += 0.25f) {
            float f = wetGripFactor(1.0f, mm, 30.0f, 1.0f, 1.0f);
            if (prev < 1.5f) { maxStep = std::max(maxStep, prev - f); monotone = monotone && f <= prev + 1e-5f; }
            prev = f;
        }
        float slow = wetGripFactor(1.0f, 8.0f, 10.0f, 1.0f, 1.0f), fast = wetGripFactor(1.0f, 8.0f, 45.0f, 1.0f, 1.0f);
        check(monotone && maxStep < 0.06f, "grip factor at 108 km/h falls monotonically with depth, largest step per 0.25 mm: %.3f", D(maxStep));
        check(slow > fast + 0.2f && fast > 0.2f, "partial hydroplaning grows with speed in 8 mm of water: grip factor %.2f at 36 km/h, %.2f at 162 km/h (never zero)", D(slow), D(fast));
    }
    // ---- split grip: left wheels in 8 mm of water, hard braking from 30 m/s
    {
        FlatGround g;
        g.damp = 1.0f;
        g.waterMm = 8.0f;
        g.waterMin = {-1e9f, -1e9f};
        g.waterMax = {1e9f, -0.2f};                  // water on the left half only (z < -0.2)
        Vehicle v;
        v.resetAt({0, v.P.cgHeight, 0}, faceX());
        v.vel = {30, 0, 0};
        for (WheelState& ws : v.wheel) ws.angVel = 30.0f / v.P.wheelRadius;
        DriverInput in;
        for (int i = 0; i < 30; ++i) v.step(g, in, kPhysicsDt, false);
        float leftWater = std::min(v.wheel[kFL].waterMm, v.wheel[kRL].waterMm), rightWater = std::max(v.wheel[kFR].waterMm, v.wheel[kRR].waterMm);
        in.brake = true;
        float maxYawRate = 0.0f, yawToDry = 0.0f, maxForceRatio = 0.0f;
        int n = 0;
        for (int i = 0; i < kPhysicsHz * 2 && v.speed() > 3.0f; ++i) {
            v.step(g, in, kPhysicsDt, false);
            float yr = -dot(v.angVel, v.up());            // > 0 = turning right (towards the dry side)
            maxYawRate = std::max(maxYawRate, std::fabs(yr));
            yawToDry += yr * kPhysicsDt;
            maxForceRatio = std::max(maxForceRatio, v.wheel[kFR].gripFactor - v.wheel[kFL].gripFactor);
            ++n;
        }
        float heading = std::atan2(v.forward().z, v.forward().x);
        check(leftWater > 7.9f && rightWater < 0.01f, "water depth is sampled at each tyre: left %.1f mm, right %.1f mm", D(leftWater), D(rightWater));
        check(maxForceRatio > 0.15f && yawToDry > 0.01f, "one-sided water under braking: the dry side grips %.0f %% better and the car yaws %.1f deg towards it (through the tyre forces only)", D(maxForceRatio * 100.0f),
              D(yawToDry * kRad2Deg));
        check(maxYawRate < 1.2f && std::fabs(heading) < 0.6f && !v.fault, "no scripted spin: yaw rate stays below %.2f rad/s, heading change %.1f deg", D(maxYawRate), D(heading * kRad2Deg));
    }
    // ---- a single wheel over the edge of a real pool, then out onto dry asphalt
    {
        const WetZone* zp = &zones[4];               // the right-hand pool of the pair on the back straight
        // find a lateral position where only the right wheels touch water in the middle of the zone
        float sMid = 0.5f * (zp->s0 + zp->s1), dEdge = 0.0f;
        bool found = false;
        for (float d = -4.0f; d <= 4.0f && !found; d += 0.05f) {
            float l = w.depthMm(sMid, d - 0.8f), r = w.depthMm(sMid, d + 0.8f);
            if (l <= 0.0f && w.sampleMm(sMid, d - 0.8f) < -3.0f && r > 0.8f) { dEdge = d; found = true; }
        }
        Vehicle v;
        v.reset(t, zp->s0 - 40.0f, dEdge);
        TrackSample f0 = t.frameAt(zp->s0 - 40.0f);
        v.vel = f0.tangent * 18.0f;
        for (WheelState& ws : v.wheel) ws.angVel = 18.0f / v.P.wheelRadius;
        float maxR = 0.0f, maxL = 0.0f, maxJump = 0.0f, prevGrip = 1.0f, minGrip = 1.0f, wetAtExit = 0.0f, dryAfter = -1.0f, tAfter = 0.0f;
        bool left = false, finite = true;
        DriverInput in;
        for (int i = 0; i < kPhysicsHz * 14; ++i) {
            // hold the lateral position with small steering corrections, keep the speed
            float s, d;
            int hint = v.trackHint;
            t.locate(v.pos, hint, s, d);
            TrackSample f = t.frameAt(s);
            float yawErr = std::atan2(dot(v.forward(), f.right), dot(v.forward(), f.tangent));
            in.analog = true;
            in.steer = clampf(-(d - dEdge) * 0.25f - yawErr * 1.6f, -0.3f, 0.3f);
            in.throttle = v.speed() < 18.0f ? 0.5f : 0.0f;
            v.step(t, in, kPhysicsDt, false);
            maxR = std::max(maxR, std::max(v.wheel[kFR].waterMm, v.wheel[kRR].waterMm));
            maxL = std::max(maxL, std::max(v.wheel[kFL].waterMm, v.wheel[kRL].waterMm));
            float gf = v.wheel[kFR].gripFactor;
            maxJump = std::max(maxJump, std::fabs(gf - prevGrip));
            prevGrip = gf;
            minGrip = std::min(minGrip, gf);
            finite = finite && !v.fault;
            if (!left && t.deltaS(s, zp->s1) > 3.0f) { left = true; wetAtExit = v.wheel[kFR].tyreWet; }
            if (left) {
                tAfter += kPhysicsDt;
                if (dryAfter < 0.0f && v.wheel[kFR].gripFactor > 0.995f && v.wheel[kRR].gripFactor > 0.995f) dryAfter = tAfter;
            }
        }
        check(found && maxR > 0.8f && maxL < 0.05f, "%s: right wheels in up to %.1f mm, left wheels on dry asphalt (%.2f mm)", zp->name, D(maxR), D(maxL));
        check(maxJump < 0.08f && minGrip < 0.97f && finite, "grip of the wet wheel changes continuously across the pool edge (largest change per step %.3f, lowest factor %.2f)", D(maxJump), D(minGrip));
        check(wetAtExit > 0.3f && dryAfter > 0.4f && dryAfter < 12.0f, "wet tyres dry gradually: wetness %.2f when leaving the water, full dry grip again after %.1f s", D(wetAtExit), D(dryAfter));
    }
    // ---- reversing through water, standing in water, wheels in the air
    {
        FlatGround g;
        g.damp = 1.0f;
        g.waterMm = 9.0f;
        Vehicle v;
        v.resetAt({0, v.P.cgHeight, 0}, faceX());
        v.vel = {-9.0f, 0, 0};
        for (WheelState& ws : v.wheel) ws.angVel = -9.0f / v.P.wheelRadius;
        DriverInput in;
        float dragMin = 1e9f, dragMax = 0.0f;
        for (int i = 0; i < 60; ++i) {
            v.step(g, in, kPhysicsDt, false);
            for (const WheelState& ws : v.wheel) { dragMin = std::min(dragMin, ws.waterDrag); dragMax = std::max(dragMax, ws.waterDrag); }
        }
        FlatGround dryG;
        Vehicle u;
        u.resetAt({0, u.P.cgHeight, 0}, faceX());
        u.vel = {-9.0f, 0, 0};
        for (WheelState& ws : u.wheel) ws.angVel = -9.0f / u.P.wheelRadius;
        for (int i = 0; i < 60; ++i) u.step(dryG, in, kPhysicsDt, false);
        check(dragMin > 0.0f && dragMax < waterParams().dragMax + 1.0f && -v.vel.x < -u.vel.x - 0.02f && v.vel.x < 0.0f && !v.fault,
              "reversing through 9 mm of water: rolling drag %.0f..%.0f N per wheel slows the car (%.2f m/s vs %.2f m/s on dry), still moving backwards", D(dragMin), D(dragMax), D(-v.vel.x), D(-u.vel.x));
        Vehicle st;
        st.resetAt({0, st.P.cgHeight, 0}, faceX());
        settle(st, g, 600);
        float drift = length(Vec3{st.pos.x, 0, st.pos.z});
        float standingDrag = 0.0f;
        for (const WheelState& ws : st.wheel) standingDrag = std::max(standingDrag, ws.waterDrag);
        check(drift < 0.01f && standingDrag < 0.5f && st.wheel[0].waterMm > 8.9f, "stationary car in a pool: no water forces (max %.2f N), drift %.4f m in 5 s", D(standingDrag), D(drift));
        Vehicle air;
        air.resetAt({0, air.P.cgHeight + 0.6f, 0}, faceX());
        air.vel = {25.0f, 0, 0};
        bool airborneSeen = false, clean = true;
        for (int i = 0; i < 20; ++i) {
            air.step(g, in, kPhysicsDt, false);
            for (const WheelState& ws : air.wheel)
                if (!ws.contact) { airborneSeen = true; clean = clean && ws.waterMm == 0.0f && ws.waterDrag == 0.0f && ws.hydro == 0.0f; }
        }
        check(airborneSeen && clean, "airborne wheels above a pool report no water depth, drag or hydroplaning");
    }
    // ---- a whole lap through all zones at speed: finite forces, grip returns to the dry value
    {
        Vehicle v;
        SoloResult r = soloLap(t, kCarBlue, kCarPlayer, 3);
        float minFactor = 1.0f;
        for (float sp = 20.0f; sp <= 50.0f; sp += 10.0f) minFactor = std::min(minFactor, wetGripFactor(1.0f, 12.0f, sp, 1.0f, 1.0f));
        check(r.ok && r.wallSteps == 0 && minFactor > 0.15f, "flying lap through every wet zone on the driver's own line: %.3f s, no barrier contact; lowest possible grip factor %.2f", D(r.flying), D(minFactor));
        (void)v;
    }
}

// ---------------------------------------------------------------------------------------
void testRivalCars() {
    section("23. Rival cars: three more bodies of their own that fit their physics");
    CarModel m[kCarCount];
    for (int i = 0; i < kCarCount; ++i) buildCar(m[i], i);
    // Side silhouette of body + glazing: the highest point in 24 stations along the car, in units of
    // the car's own length and height. Scaling a body does not change this profile, a new body does.
    const int kSlices = 24;
    float prof[kCarCount][kSlices] = {};
    float plan[kCarCount][kSlices] = {};
    for (int c = 0; c < kCarCount; ++c) {
        const CarModel& car = m[c];
        float x0 = 1e9f, x1 = -1e9f, top = 0.0f, wide = 0.0f;
        auto each = [&](const CarPart& part, const std::function<void(const Vertex&)>& fn) {
            for (uint32_t k = 0; k < part.indexCount; ++k) fn(car.mesh.v[car.mesh.i[part.firstIndex + k]]);
        };
        auto extent = [&](const Vertex& v) {
            x0 = std::min(x0, v.px); x1 = std::max(x1, v.px);
            top = std::max(top, v.py);
            if (v.py > 0.35f && v.py < 0.9f) wide = std::max(wide, std::fabs(v.pz));
        };
        each(car.body, extent);
        each(car.glass, extent);
        auto fill = [&](const Vertex& v) {
            int k = std::clamp(static_cast<int>((v.px - x0) / (x1 - x0) * static_cast<float>(kSlices)), 0, kSlices - 1);
            prof[c][k] = std::max(prof[c][k], v.py / top);
            if (v.py > 0.35f && v.py < 0.9f) plan[c][k] = std::max(plan[c][k], std::fabs(v.pz) / wide);
        };
        each(car.body, fill);
        each(car.glass, fill);
        const VehicleParams P = vehicleParams(c);
        const CarShape& sh = car.shape;
        const float len = x1 - x0;
        check(std::fabs(sh.wheelbase - P.wheelbase) < 1e-3f && std::fabs(sh.trackFront - P.trackFront) < 1e-3f && std::fabs(sh.trackRear - P.trackRear) < 1e-3f &&
                  std::fabs(sh.wheelRadius - P.wheelRadius) < 1e-3f,
              "%s: model and physics agree: wheelbase %.3f m, tracks %.3f / %.3f m, wheel radius %.3f m", carModelName(c), D(sh.wheelbase), D(sh.trackFront), D(sh.trackRear),
              D(sh.wheelRadius));
        check(std::fabs(len - 2.0f * P.halfLength) < 0.12f && std::fabs(sh.width - 2.0f * P.halfWidth) < 0.06f && std::fabs(top - P.bodyHeight) < 0.06f,
              "%s: collision box %.2f x %.2f x %.2f m fits the body %.2f x %.2f x %.2f m (%zu triangles)", carModelName(c), D(2.0f * P.halfLength), D(2.0f * P.halfWidth), D(P.bodyHeight),
              D(len), D(sh.width), D(top), car.mesh.i.size() / 3);
        ClearanceReport c0 = wheelClearance(sh, P.steerLock, 0.0f), c1 = wheelClearance(sh, P.steerLock, 0.06f);
        check(c0.radial > 0.015f && c0.inner > 0.015f && c1.radial >= 0.0f && c1.inner >= 0.0f,
              "%s: front wheel at full lock clears the arch by %.0f mm and the inner wall by %.0f mm (%.0f / %.0f mm at 60 mm bump)", carModelName(c), D(c0.radial * 1000.0f),
              D(c0.inner * 1000.0f), D(c1.radial * 1000.0f), D(c1.inner * 1000.0f));
        check(car.body.indexCount > 0 && car.glass.indexCount > 0 && car.wheel.indexCount > 0 && car.caliper.indexCount > 0 && car.steering.indexCount > 0,
              "%s: separate parts: body %u, glass %u, wheel %u, caliper %u, steering wheel %u triangles", carModelName(c), car.body.indexCount / 3, car.glass.indexCount / 3,
              car.wheel.indexCount / 3, car.caliper.indexCount / 3, car.steering.indexCount / 3);
    }
    float minSide = 1e9f, minPlan = 1e9f;
    for (int a = 0; a < kCarCount; ++a)
        for (int b = a + 1; b < kCarCount; ++b) {
            float ds = 0.0f, dp = 0.0f;
            for (int k = 0; k < kSlices; ++k) {
                ds += std::fabs(prof[a][k] - prof[b][k]);
                dp += std::fabs(plan[a][k] - plan[b][k]);
            }
            ds /= static_cast<float>(kSlices);
            dp /= static_cast<float>(kSlices);
            std::printf("  silhouette difference %-10s vs %-10s: side %.3f, plan %.3f (share of height / width)\n", carModelName(a), carModelName(b), D(ds), D(dp));
            minSide = std::min(minSide, ds);
            minPlan = std::min(minPlan, dp);
        }
    // A scaled copy of a body gives 0 here. The closest pair is the player's coupe and the fastback GT (both front-engined coupes).
    check(minSide > 0.025f, "every pair of cars has a different side silhouette after normalising length and height (smallest mean difference %.1f %% of the height)", D(minSide * 100.0f));
    check(minPlan > 0.005f, "every pair of cars has a different plan outline after normalising length and width (smallest mean difference %.1f %% of the half width)", D(minPlan * 100.0f));
    // wheels: four designs
    uint64_t wh[kCarCount];
    for (int c = 0; c < kCarCount; ++c) wh[c] = hashBytes(&m[c].mesh.i[m[c].wheel.firstIndex], m[c].wheel.indexCount * sizeof(uint32_t)) ^ (static_cast<uint64_t>(m[c].wheel.indexCount) << 32);
    bool wheelsDiffer = true;
    for (int a = 0; a < kCarCount; ++a)
        for (int b = a + 1; b < kCarCount; ++b) wheelsDiffer = wheelsDiffer && wh[a] != wh[b];
    check(wheelsDiffer, "four different wheel meshes (%u / %u / %u / %u triangles)", m[0].wheel.indexCount / 3, m[1].wheel.indexCount / 3, m[2].wheel.indexCount / 3, m[3].wheel.indexCount / 3);
    CarModel again;
    buildCar(again, kCarGreen);
    check(again.mesh.i == m[kCarGreen].mesh.i && hashBytes(again.mesh.v.data(), again.mesh.v.size() * sizeof(Vertex)) == hashBytes(m[kCarGreen].mesh.v.data(), m[kCarGreen].mesh.v.size() * sizeof(Vertex)),
          "a car generated twice is identical (no stored assets, no randomness without a seed)");
}

// ---------------------------------------------------------------------------------------
// Drives a car over a flat test surface and feeds the effects exactly as the game does after each tick.
struct EffectsRun {
    size_t spray = 0, mist = 0, rings = 0, smoke = 0, peak = 0;
    bool finite = true;
};
EffectsRun effectsRun(float waterMm, float damp, float kmh, bool reverse, bool slide, bool airborne, Particles* keep = nullptr) {
    FlatGround g;
    Vehicle v;
    v.resetAt({0, v.P.cgHeight, 0}, faceX());
    DriverInput in;
    if (kmh > 0.5f) {
        if (reverse) {
            in.brake = true;                // brake at a standstill selects reverse
            for (int i = 0; i < 120 * 30 && v.forwardSpeed() * 3.6f > -kmh; ++i) v.step(g, in, kPhysicsDt, false);
        } else {
            in.gas = true;
            for (int i = 0; i < 120 * 40 && v.speed() * 3.6f < kmh; ++i) v.step(g, in, kPhysicsDt, false);
        }
    } else {
        settle(v, g);
    }
    g.waterMm = waterMm;
    g.damp = damp;
    Particles local;
    Particles& parts = keep ? *keep : local;
    EffectsRun r;
    if (slide) { in = DriverInput{}; in.handbrake = true; in.right = true; }
    for (int i = 0; i < 180; ++i) {
        v.step(g, in, kPhysicsDt, false);
        if (airborne)
            for (WheelState& w : v.wheel) { w.contact = false; w.load = 0.0f; }
        parts.emitFromCar(0, v, kPhysicsDt);
        if (i % 2 == 1) parts.update(1.0f / 60.0f, Vec3{1.3f, 0.0f, 0.7f});
        r.peak = std::max(r.peak, parts.list.size());
        r.smoke = std::max(r.smoke, parts.count(0));
        r.spray = std::max(r.spray, parts.count(4));
        r.mist = std::max(r.mist, parts.count(6));
        r.rings = std::max(r.rings, parts.count(5));
        for (const Particle& p : parts.list) r.finite = r.finite && std::isfinite(p.pos.x) && std::isfinite(p.pos.y) && std::isfinite(p.pos.z) && std::isfinite(p.vel.x) && std::isfinite(p.size);
    }
    return r;
}

void testEffects(Game& gr) {
    section("24. Spray, tyre smoke and wet tyre tracks: driven by the tyre contacts, bounded, without influence on the race");
    EffectsRun pool = effectsRun(4.0f, 1.0f, 110.0f, false, false, false);
    check(pool.spray > 40 && pool.mist > 5 && pool.rings > 0 && pool.finite, "110 km/h through 4 mm of water: up to %zu droplets, %zu mist puffs and %zu rings alive at once, all values finite", pool.spray,
          pool.mist, pool.rings);
    EffectsRun shallow = effectsRun(1.0f, 1.0f, 110.0f, false, false, false), slow = effectsRun(4.0f, 1.0f, 40.0f, false, false, false);
    check(shallow.spray < pool.spray && slow.spray < pool.spray && shallow.spray > 0 && slow.spray > 0, "less water or less speed, less spray: 1 mm at 110 km/h %zu droplets, 4 mm at 40 km/h %zu, 4 mm at 110 km/h %zu",
          shallow.spray, slow.spray, pool.spray);
    EffectsRun dry = effectsRun(0.0f, 0.0f, 110.0f, false, false, false), still = effectsRun(4.0f, 1.0f, 0.0f, false, false, false), air = effectsRun(4.0f, 1.0f, 110.0f, false, false, true);
    check(dry.spray + dry.mist + dry.rings == 0 && still.peak == 0 && air.peak == 0, "no spray from dry asphalt (%zu), from a stationary car in a pool (%zu) or from wheels in the air (%zu)",
          dry.spray + dry.mist + dry.rings, still.peak, air.peak);
    EffectsRun back = effectsRun(4.0f, 1.0f, 30.0f, true, false, false);
    check(back.spray > 0 && back.finite, "reversing through the pool at 30 km/h also throws water (%zu droplets)", back.spray);
    EffectsRun slideDry = effectsRun(0.0f, 0.0f, 90.0f, false, true, false), slideWet = effectsRun(4.0f, 1.0f, 90.0f, false, true, false);
    check(slideDry.smoke > 10 && slideWet.smoke == 0 && slideWet.spray > 0, "handbrake slide at 90 km/h: %zu smoke puffs on dry asphalt, %zu on a wet contact (water spray instead: %zu droplets)",
          slideDry.smoke, slideWet.smoke, slideWet.spray);
    {   // the pool has a hard limit: four cars spraying at full rate for ten seconds never exceed it
        FlatGround g;
        g.waterMm = 9.0f;
        g.damp = 1.0f;
        Vehicle v[4];
        Particles parts;
        const std::size_t capacity = parts.list.capacity();
        DriverInput in;
        in.gas = true;
        size_t peak = 0;
        for (int c = 0; c < 4; ++c) v[c].resetAt({0, v[c].P.cgHeight, static_cast<float>(c) * 6.0f}, faceX());
        for (int i = 0; i < 1200; ++i) {
            for (int c = 0; c < 4; ++c) {
                v[c].step(g, in, kPhysicsDt, false);
                parts.emitFromCar(c, v[c], kPhysicsDt);
            }
            if (i % 2 == 1) parts.update(1.0f / 60.0f, Vec3{1.3f, 0.0f, 0.7f});
            peak = std::max(peak, parts.list.size());
        }
        check(peak <= Particles::kMax && parts.list.capacity() == capacity, "four cars in 9 mm of water for 10 s: peak %zu particles of %zu, %u refused, no memory allocated after start-up", peak,
              Particles::kMax, parts.refused);
        parts.clear();
        check(parts.list.empty(), "clearing the pool (race restart) removes every particle");
    }
    // ---- the real race: effects on and off give the same simulation, bit for bit
    const int kTicks = 120 * 45;
    gr.playerAutopilot = true;
    gr.setSeed(42);
    gr.restart();
    for (int i = 0; i < kTicks; ++i) gr.tick(DriverInput{});
    const uint64_t plain = gr.stateHash();
    gr.restart();
    SkidMarks skids;
    Particles parts;
    size_t peak = 0, peakSpray = 0;
    uint32_t wetTicks = 0, sprayWhileDry = 0;
    float time = 0.0f;
    for (int i = 0; i < kTicks; ++i) {
        gr.tick(DriverInput{});
        bool anyWater = false;
        for (int c = 0; c < gr.carCount; ++c) {
            skids.update(c, gr.cars[c].car, gr.track, time);
            parts.emitFromCar(c, gr.cars[c].car, kPhysicsDt);
            for (const WheelState& w : gr.cars[c].car.wheel) anyWater = anyWater || (w.contact && w.waterMm > 0.25f);
        }
        if (anyWater) ++wetTicks;
        if (i % 2 == 1) { parts.update(1.0f / 60.0f, Vec3{1.3f, 0.0f, 0.7f}); time += 1.0f / 60.0f; }
        peak = std::max(peak, parts.list.size());
        size_t spray = parts.count(4);
        peakSpray = std::max(peakSpray, spray);
        if (wetTicks == 0 && spray > 0) ++sprayWhileDry;
    }
    const uint64_t withEffects = gr.stateHash();
    check(plain == withEffects, "45 s of the four-car race with and without the effects: state hash %016llx = %016llx", static_cast<unsigned long long>(plain),
          static_cast<unsigned long long>(withEffects));
    check(wetTicks > 100 && peakSpray > 50 && peak <= Particles::kMax && sprayWhileDry == 0, "the cars spent %.1f s in standing water: up to %zu droplets (%zu particles) alive, none before the first wet contact",
          D(static_cast<float>(wetTicks) * kPhysicsDt), peakSpray, peak);
    check(skids.wetQuads > 20 && skids.quadCount() <= SkidMarks::kCapacity, "wet tyres left %llu damp-track pieces on dry asphalt (%u of %u tyre-mark quads in use)",
          static_cast<unsigned long long>(skids.wetQuads), skids.quadCount(), SkidMarks::kCapacity);
    skids.reset();
    check(skids.quadCount() == 0 && skids.wetQuads == 0, "race restart clears rubber and damp tracks");
    gr.playerAutopilot = false;
}

// ---------------------------------------------------------------------------------------
void testRtSelection() {
    section("25. Reflection path selection: ray tracing, fallback reasons, simulated missing capabilities");
    RtCaps full;
    full.queried = true;
    full.api13 = true;
    full.extAccelerationStructure = full.extRayQuery = full.extDeferredHostOperations = true;
    full.featBufferDeviceAddress = full.featAccelerationStructure = full.featRayQuery = true;
    full.maxGeometryCount = 1u << 24;
    full.maxInstanceCount = 1u << 24;
    full.maxPrimitiveCount = 1u << 29;
    full.minScratchAlignment = 128;
    full.memoryBudgetBytes = 6ull << 30;
    full.deviceProcedures = true;
    full.shadersPresent = true;
    RtNeeds needs;
    needs.instances = 5200;
    needs.geometriesPerBlas = 3;
    needs.largestBlasPrimitives = 600000;
    needs.memoryBytes = 120ull << 20;
    RtDecision a0 = decideRt(RtRequest::Auto, full, RtNeeds{}, 0), a1 = decideRt(RtRequest::Auto, full, needs, 1), on1 = decideRt(RtRequest::On, full, needs, 1);
    check(a0.effective == RtPath::RayQuery && a1.effective == RtPath::RayQuery && on1.effective == RtPath::RayQuery && !a1.warn && !on1.warn,
          "capable device: auto and on both select ray tracing (\"%s\")", a1.reason.c_str());
    RtDecision off = decideRt(RtRequest::Off, full, needs, 1);
    check(off.effective == RtPath::Raster && !off.warn && off.reason.find("off") != std::string::npos, "off always selects raster, even on a capable device (\"%s\")", off.reason.c_str());
    RtCaps none;      // request off: the device is never probed
    RtDecision unprobed = decideRt(RtRequest::Auto, none, RtNeeds{}, 0);
    check(unprobed.effective == RtPath::Raster, "a device that was not probed never selects ray tracing (\"%s\")", unprobed.reason.c_str());
    static const char* kNames[] = {"extension-as", "extension-rq", "extension-dho", "feature-bda", "feature-as", "feature-rq", "limits", "memory", "procedures", "shaders"};
    int fellBack = 0, warned = 0, explained = 0;
    for (const char* name : kNames) {
        RtCaps c = full;
        bool known = simulateMissing(c, name);
        RtDecision autoD = decideRt(RtRequest::Auto, c, needs, 1), onD = decideRt(RtRequest::On, c, needs, 1);
        if (known && autoD.effective == RtPath::Raster && onD.effective == RtPath::Raster) ++fellBack;
        if (!autoD.warn && onD.warn) ++warned;
        if (autoD.reason.size() > 20 && onD.reason.find("requested but is not possible") != std::string::npos) ++explained;
        std::printf("  without %-14s auto: %s\n", name, autoD.reason.c_str());
    }
    const int n = static_cast<int>(sizeof(kNames) / sizeof(kNames[0]));
    check(fellBack == n, "each of the %d simulated missing capabilities leads to the raster fallback, for auto and for on", n);
    check(warned == n && explained == n, "\"on\" that cannot be honoured always carries a warning and a reason; \"auto\" falls back without a warning");
    RtCaps c = full;
    check(!simulateMissing(c, "no-such-capability"), "an unknown capability name is rejected");
    RtRequest r = RtRequest::Auto;
    check(parseRtRequest("on", r) && r == RtRequest::On && parseRtRequest("off", r) && r == RtRequest::Off && parseRtRequest("auto", r) && r == RtRequest::Auto && !parseRtRequest("maybe", r) &&
              !parseRtRequest(nullptr, r),
          "--rt accepts exactly auto, on and off");
    RtNeeds big = needs;
    big.instances = full.maxInstanceCount + 1;
    RtNeeds heavy = needs;
    heavy.memoryBytes = 7ull << 30;
    check(decideRt(RtRequest::Auto, full, big, 1).effective == RtPath::Raster && decideRt(RtRequest::Auto, full, heavy, 1).effective == RtPath::Raster,
          "a scene beyond the device limits or the free GPU memory falls back to raster instead of failing");
    check(std::strcmp(rtPathName(RtPath::Raster), "raster") == 0 && std::strstr(rtPathName(RtPath::RayQuery), "ray") != nullptr, "the raster path is never labelled as ray tracing (\"%s\" / \"%s\")",
          rtPathName(RtPath::Raster), rtPathName(RtPath::RayQuery));
}


}  // namespace

int main(int argc, char** argv) {
    std::printf("Halcyon Ridge - automatic checks (physics step %.5f s)\n", D(kPhysicsDt));
    const char* recordFile = argc > 1 ? argv[1] : "halcyon_tests_record.tmp";
    Game gm;
    std::remove(recordFile);
    gm.init(recordFile);
    testTrack(gm.track);
    testRest(gm.track);
    testPerformance();
    testSurfaces();
    testHandbrake();
    testCollision(gm.track);
    testNoNaN(gm.track);
    testGates(gm);
    testPenalty(gm);
    testTwoLaps(gm);
    testFrameRates(gm);
    testContent(gm.track);
    {
        // Round 2: the four-car race (its own Game; nothing is written to disk)
        Game gr;
        gr.init("", RaceMode::Race, 42);
        testGrid(gr);
        testRaceRules(gr);
        testFullRaces(gr);
        testTraffic(gr);
        testRaceControl(gr);
        testRaceFrameRates(gr);
        testAiProfiles(gr.track);
        testCarContacts();
        testWater(gr);
        testRivalCars();
        testEffects(gr);
        testRtSelection();
    }
    std::remove(recordFile);
    std::printf("\n%d checks, %d failed\n%s\n", g_checks, g_failed, g_failed == 0 ? "ALL TESTS PASSED" : "TESTS FAILED");
    return g_failed == 0 ? 0 : 1;
}
