// AI drivers. A driver plans with a distance-indexed racing line and speed profile and then
// produces ordinary driver inputs (steering, throttle, brake, handbrake, reverse selection) for
// the same Vehicle::step the player's car uses. Nothing here writes a car's position, velocity
// or grip: the spline is a planning aid only.
#pragma once
#include <cstdint>
#include <vector>

#include "track.h"
#include "tuning.h"
#include "vehicle.h"

namespace hr {

// Distance-indexed plan for one driver: one entry per track sample (about one metre).
struct RacingLine {
    int n = 0;
    float ds = 1.0f, length = 1.0f;
    std::vector<float> offset;        // lateral position of the line, metres, + = right
    std::vector<float> curvature;     // signed curvature of the driven path, 1/m, > 0 = right-hand
    std::vector<float> width;         // asphalt half width
    std::vector<float> grade;         // slope along the direction of travel (rise per metre, + = uphill)
    std::vector<float> bank;          // radians, > 0 = right edge lower
    std::vector<float> boundL, boundR;   // safe lateral range for the car centre (kerbs, edges, deep water)
    std::vector<float> waterMm;       // deepest standing water under the two wheel tracks of the line
    std::vector<float> damp;          // dampness under the line, 0..1

    // waterTolMm: standing water deeper than this under a wheel track is avoided when a dry passage exists.
    void build(const Track& t, float carHalfWidth, float waterTolMm);
    float at(const std::vector<float>& a, float s) const;      // linear interpolation, wraps
    float offsetAt(float s) const { return at(offset, s); }
};

struct SpeedProfile {
    std::vector<float> v;             // target speed at each sample, m/s
    std::vector<float> latLimit;      // lateral acceleration the plan assumes there, m/s^2
    float ds = 1.0f, length = 1.0f;
    void build(const RacingLine& line, const VehicleParams& car, const DriverProfile& drv);
    float at(float s) const;
    float latAt(float s) const;       // lateral acceleration assumed at s
    float lapTime() const;            // time of one flying lap at exactly the planned speeds
};

// What a driver can see of a car (its own or another one), in track coordinates.
struct CarObservation {
    bool valid = false;
    float s = 0.0f, d = 0.0f;         // centre of the body
    float vAlong = 0.0f, vLat = 0.0f; // speed along the track / to the right
    float halfS = 2.2f;               // half extent along the track
    float dLo = -1.0f, dHi = 1.0f;    // lateral extent
    float speed = 0.0f;
    float yawErr = 0.0f;              // heading relative to the track direction, + = nose to the right
};
CarObservation observeCar(const Track& t, const Vehicle& v);

enum class AiMode : uint8_t { Grid, Race, Follow, Pass, Avoid, Recover, Reverse, Finished };
const char* aiModeName(AiMode m);

class AiDriver {
public:
    void init(const Track* track, const RacingLine* line, const SpeedProfile* profile, const DriverProfile& drv, const VehicleParams& car, uint64_t seed, int index);
    void reset();   // new race or after a reset to the track
    // One decision per physics tick. 'others' holds the observation of every car (index = car, own entry ignored).
    DriverInput update(const Vehicle& self, const CarObservation* others, int count, bool raceRunning, bool finished, float dt);

    // set by update()
    AiMode mode = AiMode::Grid;
    bool wantsReset = false;          // stuck recovery failed: asks the race for a reset (standard penalty)
    float targetSpeed = 0.0f, lateralTarget = 0.0f;
    int passSide = 0;                 // -1 left, +1 right, 0 none
    int passTarget = -1;
    uint32_t mistakes = 0, reverses = 0;
    DriverProfile drv;

private:
    struct Delayed {
        CarObservation o[kMaxCars];
    };
    float lineError(float s) const;
    float speedError(float s) const;

    const Track* track_ = nullptr;
    const RacingLine* line_ = nullptr;
    const SpeedProfile* prof_ = nullptr;
    VehicleParams car_;
    int index_ = 0;
    uint64_t seed_ = 1;
    Rng rng_{1};
    float phase_[6] = {};
    // delay line of observations (decision latency)
    static constexpr int kHistory = 64;
    Delayed hist_[kHistory];
    int histHead_ = 0, histCount_ = 0;
    // controller state
    float throttle_ = 0.0f, brake_ = 0.0f, steerSmooth_ = 0.0f;
    float passBlend_ = 0.0f, passOffset_ = 0.0f, passHold_ = 0.0f, passCooldown_ = 0.0f;
public:
    float dbg[8] = {};      // development read-outs of the last pass decision (not used by the game)
private:
    float slideFilter_ = 0.0f;
    float clock_ = 0.0f, odo_ = 0.0f;
    // rookie line errors
    float nextMistake_ = 1e9f, mistakeT_ = -1.0f, mistakeSide_ = 1.0f, cautious_ = 0.0f;
    // stuck recovery
    float stuckTimer_ = 0.0f, reverseTimer_ = 0.0f, sinceRecover_ = 0.0f, creepTimer_ = 0.0f;
    int reverseCount_ = 0;
    float stuckS_ = 0.0f;
    bool reversing_ = false;
    float reverseSteer_ = 0.0f;
};

}  // namespace hr
