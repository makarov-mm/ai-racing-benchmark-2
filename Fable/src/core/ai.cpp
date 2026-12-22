#include "ai.h"

#include <algorithm>
#include <cmath>

namespace hr {

const char* aiModeName(AiMode m) {
    switch (m) {
        case AiMode::Grid: return "GRID";
        case AiMode::Race: return "RACE";
        case AiMode::Follow: return "FOLLOW";
        case AiMode::Pass: return "PASS";
        case AiMode::Avoid: return "AVOID";
        case AiMode::Recover: return "RECOVER";
        case AiMode::Reverse: return "REVERSE";
        case AiMode::Finished: return "COOL-DOWN";
    }
    return "?";
}

// ==========================================================================================
// Racing line: minimum-curvature path inside the usable road, re-planned around deep water
// ==========================================================================================
namespace {

struct Level {
    int m = 0;
    std::vector<Vec3> c, r;
    std::vector<float> lo, hi, d;
};

float sampleLoop(const std::vector<float>& a, float f) {   // f in units of entries, periodic
    const int n = static_cast<int>(a.size());
    f -= std::floor(f / static_cast<float>(n)) * static_cast<float>(n);
    int i = std::min(static_cast<int>(f), n - 1);
    float t = f - static_cast<float>(i);
    return lerpf(a[static_cast<size_t>(i)], a[static_cast<size_t>((i + 1) % n)], t);
}

Level makeLevel(const Track& t, int m, const std::vector<float>& lo, const std::vector<float>& hi, const std::vector<float>& prev) {
    Level lv;
    lv.m = m;
    lv.c.resize(static_cast<size_t>(m));
    lv.r.resize(static_cast<size_t>(m));
    lv.lo.resize(static_cast<size_t>(m));
    lv.hi.resize(static_cast<size_t>(m));
    lv.d.resize(static_cast<size_t>(m));
    const float L = t.totalLength();
    const float n = static_cast<float>(lo.size());
    for (int k = 0; k < m; ++k) {
        float u = static_cast<float>(k) / static_cast<float>(m);
        TrackSample f = t.frameAt(u * L);
        lv.c[static_cast<size_t>(k)] = f.pos;
        lv.r[static_cast<size_t>(k)] = f.right;
        lv.lo[static_cast<size_t>(k)] = sampleLoop(lo, u * n);
        lv.hi[static_cast<size_t>(k)] = sampleLoop(hi, u * n);
        float d0 = prev.empty() ? 0.0f : sampleLoop(prev, u * static_cast<float>(prev.size()));
        lv.d[static_cast<size_t>(k)] = clampf(d0, lv.lo[static_cast<size_t>(k)], lv.hi[static_cast<size_t>(k)]);
    }
    return lv;
}

// Gauss-Seidel relaxation of sum |p[k-1] - 2 p[k] + p[k+1]|^2 (bending) + eps * sum |p[k+1] - p[k]|^2 (length)
// over the lateral offsets, with box constraints.
void relax(Level& lv, float h, int iterations) {
    const int m = lv.m;
    const float eps = 2.0e-4f * h * h;
    auto P = [&](int j) {
        j = ((j % m) + m) % m;
        return lv.c[static_cast<size_t>(j)] + lv.r[static_cast<size_t>(j)] * lv.d[static_cast<size_t>(j)];
    };
    for (int it = 0; it < iterations; ++it)
        for (int q = 0; q < m; ++q) {
            int k = (it & 1) ? m - 1 - q : q;
            Vec3 pm2 = P(k - 2), pm1 = P(k - 1), pp1 = P(k + 1), pp2 = P(k + 2);
            const Vec3 c = lv.c[static_cast<size_t>(k)], r = lv.r[static_cast<size_t>(k)];
            Vec3 A = pm2 - pm1 * 2.0f + c, B = pm1 + pp1 - c * 2.0f, C = c - pp1 * 2.0f + pp2;
            float best = (dot(B * 2.0f - A - C, r) + eps * dot(B, r)) / (6.0f + 2.0f * eps);
            float& d = lv.d[static_cast<size_t>(k)];
            d = clampf(d + 1.25f * (best - d), lv.lo[static_cast<size_t>(k)], lv.hi[static_cast<size_t>(k)]);
        }
}

// Deepest standing water under the wheel tracks of a car whose centre is at lateral position c.
float wheelTrackDepth(const WaterField& w, float s, float c) {
    float m = 0.0f;
    for (float o : {-0.93f, -0.80f, -0.67f, 0.67f, 0.80f, 0.93f}) m = std::max(m, w.depthMm(s, c + o));
    return m;
}
float wheelTrackDamp(const WaterField& w, float s, float c) {
    float m = 0.0f;
    for (float o : {-0.80f, 0.80f}) m = std::max(m, WaterField::dampOf(w.sampleMm(s, c + o)));
    return m;
}

float torqueAt(const VehicleParams& P, float rpm) {
    const int n = VehicleParams::kTorquePoints;
    if (rpm <= P.torqueRpm[0]) return P.torqueNm[0];
    for (int i = 0; i + 1 < n; ++i)
        if (rpm <= P.torqueRpm[i + 1]) return lerpf(P.torqueNm[i], P.torqueNm[i + 1], (rpm - P.torqueRpm[i]) / (P.torqueRpm[i + 1] - P.torqueRpm[i]));
    return P.torqueNm[n - 1];
}
// Best acceleration the engine can give at a road speed (full throttle, best gear), m/s^2.
float engineAccel(const VehicleParams& car, float sp) {
    float best = 0.0f;
    for (float gear : car.gears) {
        float ratio = gear * car.finalDrive;
        float rpm = sp / car.wheelRadius * ratio * 60.0f / kTwoPi;
        if (rpm > car.redlineRpm) continue;
        best = std::max(best, torqueAt(car, std::max(rpm, car.launchRpm)) * ratio * car.efficiency / car.wheelRadius);
    }
    return best / car.mass;
}
// Deceleration from air drag and rolling resistance, m/s^2.
float dragDecel(const VehicleParams& car, float sp) { return 0.5f * car.airDensity * car.dragArea * sp * sp / car.mass + 0.013f * 9.81f; }

}  // namespace

float RacingLine::at(const std::vector<float>& a, float s) const { return sampleLoop(a, s / ds); }

void RacingLine::build(const Track& t, float carHalfWidth, float waterTolMm) {
    n = t.count();
    ds = t.spacing();
    length = t.totalLength();
    const size_t N = static_cast<size_t>(n);
    width.resize(N); grade.resize(N); bank.resize(N); boundL.resize(N); boundR.resize(N);
    std::vector<float> lo(N), hi(N);
    for (int i = 0; i < n; ++i) {
        const TrackSample& sm = t.sample(i);
        const size_t k = static_cast<size_t>(i);
        width[k] = sm.halfWidth;
        grade[k] = sm.tangent.y;
        bank[k] = sm.bank;
        float margin = carHalfWidth + ((sm.flags & kFlagGallery) ? 0.70f : 0.55f);
        lo[k] = -(sm.halfWidth - margin);
        hi[k] = sm.halfWidth - margin;
    }

    // ---- pass 1: the geometric line (coarse to fine)
    std::vector<float> sol;
    auto solve = [&](std::initializer_list<int> steps, std::initializer_list<int> iters) {
        auto itIter = iters.begin();
        for (int step : steps) {
            int m = std::max(8, static_cast<int>(std::lround(static_cast<float>(n) / static_cast<float>(step))));
            Level lv = makeLevel(t, m, lo, hi, sol);
            relax(lv, length / static_cast<float>(m), *itIter++);
            sol = lv.d;
        }
    };
    solve({16, 8, 4, 2, 1}, {4000, 1500, 700, 300, 60});

    // ---- pass 2: keep the wheel tracks out of water deeper than the tolerance wherever a dry passage exists
    const WaterField& w = t.water();
    bool anyWater = false;
    {
        struct Span { float a, b; };
        std::vector<std::vector<Span>> spans(N);       // passages (car-centre intervals) per wet sample
        std::vector<char> wetAt(N, 0);
        for (int i = 0; i < n; ++i) {
            const size_t k = static_cast<size_t>(i);
            float s = static_cast<float>(i) * ds;
            bool wet = false;
            for (float c = lo[k]; c <= hi[k] + 1e-3f && !wet; c += 0.4f) wet = wheelTrackDepth(w, s, c) > waterTolMm;
            if (!wet) continue;
            wetAt[k] = 1;
            anyWater = true;
            bool run = false;
            float runLo = 0.0f, prevC = lo[k];
            auto close = [&](float a0, float b0) {
                if (b0 - a0 >= 0.90f) spans[k].push_back({a0, b0});   // anything narrower is an island in the pool, not a passage
            };
            for (float c = lo[k]; c <= hi[k] + 1e-3f; c += 0.1f) {
                bool ok = wheelTrackDepth(w, s, c) <= waterTolMm;
                if (ok && !run) { run = true; runLo = c; }
                if (!ok && run) { run = false; close(runLo, prevC); }
                prevC = c;
            }
            if (run) close(runLo, prevC);
        }
        // One decision per pool: start where the geometric line is at the middle of the wet stretch, then keep to the
        // same passage while walking outwards, so that the line never has to jump from one side of a pool to the other.
        int start = 0;
        while (start < n && wetAt[static_cast<size_t>(start)]) ++start;
        for (int c = 0; c < n;) {
            int i0 = (start + c) % n;
            if (!wetAt[static_cast<size_t>(i0)]) { ++c; continue; }
            int len = 0;
            while (len < n && wetAt[static_cast<size_t>((i0 + len) % n)]) ++len;
            auto pick = [&](int idx, float refLo, float refHi) {
                const size_t k = static_cast<size_t>(idx);
                int best = -1;
                float bestDist = 1e9f;
                for (size_t q = 0; q < spans[k].size(); ++q) {
                    float dist = std::max(0.0f, std::max(spans[k][q].a - refHi, refLo - spans[k][q].b));
                    dist -= 0.02f * (spans[k][q].b - spans[k][q].a);          // ties go to the wider passage
                    if (dist < bestDist) { bestDist = dist; best = static_cast<int>(q); }
                }
                return best;
            };
            int mid = (i0 + len / 2) % n;
            float here = sampleLoop(sol, static_cast<float>(mid) * static_cast<float>(sol.size()) / static_cast<float>(n));
            float refLo = here, refHi = here;
            for (int dir = 1; dir >= -1; dir -= 2) {
                float rl = refLo, rh = refHi;
                int steps = dir > 0 ? len - len / 2 : len / 2 + 1;
                for (int q = 0; q < steps; ++q) {
                    int idx = ((mid + dir * q) % n + n) % n;
                    int choice = pick(idx, rl, rh);
                    if (choice < 0) continue;                                 // no passage here: drive through, the speed plan allows for it
                    const size_t k = static_cast<size_t>(idx);
                    lo[k] = spans[k][static_cast<size_t>(choice)].a;
                    hi[k] = spans[k][static_cast<size_t>(choice)].b;
                    rl = lo[k]; rh = hi[k];
                }
            }
            c += len;
        }
    }
    if (anyWater) {
        // the narrowed range opens and closes gradually (at most 0.10 m sideways per metre travelled)
        const float slope = 0.10f * ds;
        for (int pass = 0; pass < 2; ++pass) {
            for (int i = 0; i < 2 * n; ++i) {
                size_t k = static_cast<size_t>(i % n), p = static_cast<size_t>((i + n - 1) % n);
                lo[k] = std::max(lo[k], lo[p] - slope);
                hi[k] = std::min(hi[k], hi[p] + slope);
            }
            for (int i = 2 * n - 1; i >= 0; --i) {
                size_t k = static_cast<size_t>(i % n), p = static_cast<size_t>((i + 1) % n);
                lo[k] = std::max(lo[k], lo[p] - slope);
                hi[k] = std::min(hi[k], hi[p] + slope);
            }
        }
        for (size_t k = 0; k < N; ++k)
            if (lo[k] > hi[k] - 0.2f) {
                float mid = 0.5f * (lo[k] + hi[k]);
                lo[k] = mid - 0.1f;
                hi[k] = mid + 0.1f;
            }
        solve({4, 2, 1}, {900, 400, 80});
    }
    boundL = lo;
    boundR = hi;

    // ---- final samples: offset, curvature of the driven path, water under the wheel tracks
    offset.resize(N);
    for (int i = 0; i < n; ++i) offset[static_cast<size_t>(i)] = sampleLoop(sol, static_cast<float>(i) * static_cast<float>(sol.size()) / static_cast<float>(n));
    std::vector<Vec3> p(N);
    for (int i = 0; i < n; ++i) {
        const TrackSample& sm = t.sample(i);
        p[static_cast<size_t>(i)] = sm.pos + sm.right * offset[static_cast<size_t>(i)];
    }
    auto P = [&](int i) { return p[static_cast<size_t>(((i % n) + n) % n)]; };
    std::vector<float> k0(N), tmp(N);
    for (int i = 0; i < n; ++i) {
        Vec3 a = P(i) - P(i - 2), b = P(i + 2) - P(i);
        float ha = std::atan2(a.z, a.x), hb = std::atan2(b.z, b.x);
        float len = 0.5f * (std::sqrt(a.x * a.x + a.z * a.z) + std::sqrt(b.x * b.x + b.z * b.z));
        k0[static_cast<size_t>(i)] = wrapAngle(hb - ha) / std::max(len, 0.1f);
    }
    for (int pass = 0; pass < 2; ++pass) {
        for (int i = 0; i < n; ++i) {
            float sum = 0.0f;
            for (int q = -2; q <= 2; ++q) sum += k0[static_cast<size_t>(((i + q) % n + n) % n)];
            tmp[static_cast<size_t>(i)] = sum / 5.0f;
        }
        k0.swap(tmp);
    }
    curvature = k0;
    waterMm.resize(N);
    damp.resize(N);
    for (int i = 0; i < n; ++i) {
        float s = static_cast<float>(i) * ds;
        waterMm[static_cast<size_t>(i)] = wheelTrackDepth(w, s, offset[static_cast<size_t>(i)]);
        damp[static_cast<size_t>(i)] = wheelTrackDamp(w, s, offset[static_cast<size_t>(i)]);
    }
}

// ==========================================================================================
// Speed profile: corner speed from grip and curvature, then braking propagated backwards and
// acceleration forwards around the closed lap
// ==========================================================================================
void SpeedProfile::build(const RacingLine& ln, const VehicleParams& car, const DriverProfile& drv) {
    const AiTuning& A = aiTuning();
    const int n = ln.n;
    const size_t N = static_cast<size_t>(n);
    ds = ln.ds;
    length = ln.length;
    v.assign(N, 0.0f);
    latLimit.assign(N, 0.0f);
    const float g = 9.81f, vTop = 78.0f;
    auto downforce = [&](float sp) { return 1.0f + 0.5f * car.airDensity * car.liftArea * sp * sp / (car.mass * g); };
    const float refLift = VehicleParams().liftArea / VehicleParams().mass;   // the measured v^2 term belongs to the reference downforce
    auto wet = [&](size_t k, float sp) { return wetGripFactor(ln.damp[k], ln.waterMm[k], sp, 1.0f, 0.0f); };
    auto latCap = [&](size_t k, float sp) {
        float bankHelp = g * ln.bank[k] * (ln.curvature[k] > 0.0f ? 1.0f : -1.0f);
        float dry = A.safeLatAccel + A.safeLatPerV2 * sp * sp * (car.liftArea / car.mass) / refLift;
        return std::max(2.0f, dry * wet(k, sp) + bankHelp);
    };
    for (size_t k = 0; k < N; ++k) {
        float kap = std::max(std::fabs(ln.curvature[k]), 1e-4f);
        float sp = vTop;
        for (int it = 0; it < 5; ++it) sp = std::min(vTop, drv.cornerSpeed * std::sqrt(latCap(k, sp) / kap));
        v[k] = sp;
    }
    for (int pass = 0; pass < 2; ++pass) {
        for (int i = 2 * n - 1; i >= 0; --i) {   // braking
            size_t k = static_cast<size_t>(i % n), nx = static_cast<size_t>((i + 1) % n);
            float vn = v[nx];
            float use = clampf(vn * vn * std::fabs(ln.curvature[k]) / latCap(k, vn), 0.0f, 0.97f);
            // braking while cornering unloads the rear axle: keep clearly inside the friction circle
            float combined = std::sqrt(1.0f - use * use) * (1.0f - A.trailBrakeLoss * use);
            float aB = A.safeBrakeAccel * wet(k, vn) * downforce(vn) * drv.brakeUse * combined + dragDecel(car, vn) + g * ln.grade[k];
            aB = std::max(aB, 1.0f);
            v[k] = std::min(v[k], std::sqrt(vn * vn + 2.0f * aB * ds));
        }
        for (int i = 0; i < 2 * n; ++i) {        // acceleration
            size_t k = static_cast<size_t>(i % n), pv = static_cast<size_t>((i + n - 1) % n);
            float vp = v[pv];
            float use = clampf(vp * vp * std::fabs(ln.curvature[k]) / latCap(k, vp), 0.0f, 0.97f);
            float aT = std::min(A.safeTraction * drv.exitThrottle * wet(k, vp) * std::sqrt(1.0f - use * use), engineAccel(car, vp) * A.engineUse) - dragDecel(car, vp) - g * ln.grade[k];
            aT = std::max(aT, 0.3f);
            v[k] = std::min(v[k], std::sqrt(vp * vp + 2.0f * aT * ds));
        }
    }
    for (size_t k = 0; k < N; ++k) latLimit[k] = latCap(k, v[k]);
}

float SpeedProfile::at(float s) const { return sampleLoop(v, s / ds); }
float SpeedProfile::latAt(float s) const { return sampleLoop(latLimit, s / ds); }

float SpeedProfile::lapTime() const {
    double t = 0.0;
    for (float sp : v) t += static_cast<double>(ds) / static_cast<double>(std::max(sp, 1.0f));
    return static_cast<float>(t);
}

// ==========================================================================================
// Observation of a car in track coordinates
// ==========================================================================================
CarObservation observeCar(const Track& t, const Vehicle& v) {
    CarObservation o;
    o.valid = true;
    const TrackSample& near = t.sample(v.trackHint);
    Vec3 c = v.boxCenter();
    // interpolated frame at the car's arc length: heading and lateral position vary smoothly along the lap
    const TrackSample sm = t.frameAt(near.s + dot(c - near.pos, near.tangent));
    Vec3 rel = c - sm.pos;
    o.s = t.wrapS(sm.s + dot(rel, sm.tangent));
    o.d = dot(rel, sm.right);
    o.vAlong = dot(v.vel, sm.tangent);
    o.vLat = dot(v.vel, sm.right);
    Vec3 f = v.forward(), r = v.right();
    float fs = dot(f, sm.tangent), fd = dot(f, sm.right), rs = dot(r, sm.tangent), rd = dot(r, sm.right);
    o.halfS = std::fabs(fs) * v.P.halfLength + std::fabs(rs) * v.P.halfWidth;
    float halfD = std::fabs(fd) * v.P.halfLength + std::fabs(rd) * v.P.halfWidth;
    o.dLo = o.d - halfD;
    o.dHi = o.d + halfD;
    o.speed = v.speed();
    o.yawErr = std::atan2(fd, fs);
    return o;
}

// ==========================================================================================
// Driver
// ==========================================================================================
void AiDriver::init(const Track* track, const RacingLine* line, const SpeedProfile* profile, const DriverProfile& d, const VehicleParams& car, uint64_t seed, int index) {
    track_ = track;
    line_ = line;
    prof_ = profile;
    drv = d;
    car_ = car;
    index_ = index;
    seed_ = seed;
    reset();
}

void AiDriver::reset() {
    // the "driving" random stream: seeded per race and per car, never shared with visual effects
    rng_ = Rng((seed_ + 1u) * 0x9E3779B97F4A7C15ull + static_cast<uint64_t>(index_ + 1) * 0xD1B54A32D192ED03ull);
    for (float& p : phase_) p = rng_.range(0.0f, kTwoPi);
    histHead_ = 0;
    histCount_ = 0;
    throttle_ = brake_ = steerSmooth_ = 0.0f;
    passBlend_ = passOffset_ = passHold_ = passCooldown_ = 0.0f;
    passSide = 0;
    passTarget = -1;
    slideFilter_ = 0.0f;
    clock_ = 0.0f;
    odo_ = 0.0f;
    nextMistake_ = 1e9f;
    mistakeT_ = -1.0f;
    cautious_ = 0.0f;
    stuckTimer_ = reverseTimer_ = sinceRecover_ = creepTimer_ = 0.0f;
    reverseCount_ = 0;
    reversing_ = false;
    mode = AiMode::Grid;
    wantsReset = false;
    mistakes = reverses = 0;
    targetSpeed = lateralTarget = 0.0f;
}

// Slowly varying, seeded deviations (wavelengths of 100-250 m): never per-frame noise.
float AiDriver::lineError(float odo) const {
    float e = 0.60f * std::sin(kTwoPi * odo / 173.3f + phase_[0]) + 0.50f * std::sin(kTwoPi * odo / 97.1f + phase_[1]) + 0.40f * std::sin(kTwoPi * odo / 251.7f + phase_[2]);
    return drv.lineVariation * 1.61f * e;   // 1.61 = 1 / RMS of the sum
}
float AiDriver::speedError(float odo) const {
    float e = 0.6f * std::sin(kTwoPi * odo / 211.0f + phase_[3]) + 0.5f * std::sin(kTwoPi * odo / 131.0f + phase_[4]);
    return 1.0f + drv.speedVariation * 1.8f * e;   // 1.8 = 1 / RMS of the sum
}

DriverInput AiDriver::update(const Vehicle& self, const CarObservation* others, int count, bool raceRunning, bool finished, float dt) {
    const AiTuning& A = aiTuning();
    DriverInput in;
    in.analog = true;
    wantsReset = false;

    // ---- delay line: decisions about traffic use what was seen 'latency' ago
    histHead_ = (histHead_ + 1) % kHistory;
    for (int j = 0; j < kMaxCars; ++j) hist_[histHead_].o[j] = j < count ? others[j] : CarObservation{};
    histCount_ = std::min(histCount_ + 1, kHistory);

    const CarObservation me = others[index_];
    if (!raceRunning) {            // on the grid: wait for the start signal with the brake held
        mode = AiMode::Grid;
        in.brakePedal = 1.0f;
        throttle_ = 0.0f;
        clock_ = 0.0f;
        return in;
    }
    clock_ += dt;
    const float s = me.s, d = me.d, v = me.speed, vAlong = me.vAlong;
    const float hw = car_.halfWidth, hl = car_.halfLength;
    odo_ += vAlong * dt;

    const TrackSample& here = track_->sample(self.trackHint);
    const float trackHalf = here.halfWidth;
    (void)trackHalf;

    // ---- occasional line errors of an inexperienced driver (seeded, slow, recoverable)
    float mistakeOffset = 0.0f, marginScale = 1.0f;
    if (drv.mistakesPerMinute > 0.0f && !finished) {
        auto schedule = [&]() { nextMistake_ = clock_ + 14.0f - std::log(std::max(1e-4f, 1.0f - rng_.uniform())) * 60.0f / drv.mistakesPerMinute; };
        if (nextMistake_ > 1e8f) schedule();
        if (mistakeT_ < 0.0f && clock_ > nextMistake_) {
            float kNow = line_->at(line_->curvature, s), kAhead = line_->at(line_->curvature, s + std::max(45.0f, v * 1.6f));
            if (std::fabs(kAhead) > 0.010f && std::fabs(kNow) < 0.004f && v > 18.0f) {
                mistakeT_ = 0.0f;
                mistakeSide_ = kAhead > 0.0f ? -1.0f : 1.0f;   // runs wide: towards the outside of the corner ahead
                ++mistakes;
            }
        }
        if (mistakeT_ >= 0.0f) {
            const float T = 3.4f;
            mistakeT_ += dt;
            float env = sqr(std::sin(kPi * std::min(mistakeT_ / T, 1.0f)));
            mistakeOffset = mistakeSide_ * drv.mistakeSize * env;
            if (mistakeT_ < T * 0.5f) marginScale = 0.3f;        // brakes late as well
            if (mistakeT_ >= T) { mistakeT_ = -1.0f; cautious_ = 3.0f; schedule(); }
        }
    }
    if (cautious_ > 0.0f) cautious_ -= dt;

    // ---- heading state
    const bool offRoad = std::fabs(d) > trackHalf + 0.9f;
    const bool turnedAround = std::fabs(me.yawErr) > 1.0f;
    if (turnedAround || offRoad || (v < 4.0f && std::fabs(me.yawErr) > 0.5f)) sinceRecover_ = 0.0f;
    else sinceRecover_ += dt;
    const bool recovering = sinceRecover_ < 0.6f && clock_ > 1.0f;

    // ---- traffic
    int age = std::clamp(static_cast<int>(std::lround(drv.latency / dt)), 0, histCount_ - 1);
    const Delayed& past = hist_[(histHead_ - age + kHistory) % kHistory];
    const float lag = static_cast<float>(age) * dt;
    const float side = drv.sideClearance;
    const float rawL = -(trackHalf - hw - 0.25f), rawR = trackHalf - hw - 0.25f;
    float capSpeed = 1e9f, dMinC = -1e9f, dMaxC = 1e9f;
    float hazLo = -1e9f, hazHi = 1e9f;      // hard lateral limits beside a stopped car (they win over everything else)
    const float vFree = std::max(prof_->at(s + 2.0f), 6.0f);
    bool alongside = false, threatBehind = false;
    const float horizon = clampf(v * 2.6f + 12.0f, 22.0f, 120.0f);
    auto planD = [&](float ahead) {   // where I intend to be 'ahead' metres further on (before traffic constraints)
        float base = line_->offsetAt(s + ahead) + lineError(odo_ + ahead) + mistakeOffset;
        // The sideways move of a pass has to fit between the racing line and the edge of the road at that point.
        // Limiting it smoothly by the room there (instead of cutting the sum off at the edge) keeps the path free of
        // kinks: where the line itself heads for an apex or an exit kerb, the offset fades out with the room.
        float off = passOffset_ * passBlend_;
        if (std::fabs(off) > 0.02f) {
            const float edge = line_->at(line_->width, s + ahead) - hw - 0.40f;
            const float room = std::max(off > 0.0f ? edge - base : edge + base, 0.05f);
            const float a = std::fabs(off);
            off *= std::cbrt(1.0f / (1.0f + (a * a * a) / (room * room * room)));       // smooth minimum of |off| and room
        }
        return base + off;
    };
    // what is known about the others, predicted to "now" from what was seen 'latency' ago
    struct Seen { CarObservation o; float rel = 0.0f, gapF = 0.0f, gapB = 0.0f; bool valid = false; };
    Seen seen[kMaxCars];
    int blocker = -1;          // nearest car ahead that my intended path would meet
    float blockerGap = 1e9f;
    int hazard = -1;           // nearest stopped or crawling car in my path, even if another car is between us
    float hazardGap = 1e9f;
    for (int j = 0; j < count; ++j) {
        if (j == index_ || !past.o[j].valid) continue;
        Seen& q = seen[j];
        q.valid = true;
        q.o = past.o[j];
        q.o.s = track_->wrapS(q.o.s + q.o.vAlong * lag);
        q.o.d += q.o.vLat * lag; q.o.dLo += q.o.vLat * lag; q.o.dHi += q.o.vLat * lag;
        q.rel = track_->deltaS(q.o.s, s);
        q.gapF = q.rel - (q.o.halfS + hl);
        q.gapB = -q.rel - (q.o.halfS + hl);
        const CarObservation& o = q.o;
        const float oc = 0.5f * (o.dLo + o.dHi), hwO = 0.5f * (o.dHi - o.dLo);
        const bool overlapLat = std::fabs(oc - d) < hwO + hw;
        // alongside (or just behind and not in my lane): leave it room, whatever the racing line says
        if (q.gapF <= 0.8f && q.gapB <= 3.0f && !(q.gapB > 0.8f && overlapLat)) {
            alongside = true;
            if (oc < d) dMinC = std::max(dMinC, o.dHi + side * 0.7f + hw);
            else dMaxC = std::min(dMaxC, o.dLo - side * 0.7f - hw);
            continue;
        }
        if (q.gapB > 0.0f) {       // behind me
            if (q.gapB < 70.0f && o.vAlong - vAlong > 3.0f && q.gapB / (o.vAlong - vAlong) < 3.0f) threatBehind = true;
            continue;
        }
        const bool crawling = o.vAlong < 0.35f * std::max(prof_->at(o.s), 8.0f);
        if (q.rel > (crawling ? std::max(horizon, v * v / 11.0f + 35.0f) : horizon)) continue;   // a stopped car is taken seriously from the full braking distance
        float mix = saturate(q.gapF / (v * 0.9f + 4.0f));
        float dPath = lerpf(d, planD(q.rel), mix);
        bool inPath = o.dHi + side * 0.8f > dPath - hw && o.dLo - side * 0.8f < dPath + hw;
        if (crawling && !inPath) {
            // a detour that is fading out leads back to the racing line: a stopped car there is still in the way
            float dBase = lerpf(d, planD(q.rel) - passOffset_ * passBlend_, mix);
            inPath = o.dHi + side * 0.8f > dBase - hw && o.dLo - side * 0.8f < dBase + hw;
        }
        if (inPath && q.gapF < blockerGap && q.rel <= horizon) { blockerGap = q.gapF; blocker = j; }
        if (inPath && q.gapF < hazardGap && crawling) { hazardGap = q.gapF; hazard = j; }
    }

    bool passing = false, emergency = false;
    if (passCooldown_ > 0.0f) passCooldown_ -= dt;
    // the car this driver is dealing with: the one being passed, otherwise the one in the way
    // (a stopped car further up the road takes precedence: move over for it early, like the car in front will)
    const int nextUp = hazard >= 0 ? hazard : blocker;
    int subject = passTarget >= 0 && seen[passTarget].valid ? passTarget : nextUp;
    if (passTarget >= 0 && seen[passTarget].valid && seen[passTarget].gapB > 2.5f) {   // pass completed: it is behind now
        passTarget = -1;
        subject = nextUp;
    }
    if (hazard >= 0 && subject != hazard) {   // racing someone towards a stopped car: deal with the stopped car first
        passTarget = -1;
        passSide = 0;
        subject = hazard;
    }
    if (subject >= 0 && seen[subject].gapF > 0.8f) {
        const Seen& q = seen[subject];
        const CarObservation& o = q.o;
        const float gap = q.gapF;
        const float closing = vAlong - o.vAlong;
        // Speeds are compared at the same place on the track: a car that is already in the corner ahead is not "slow".
        const float pThere = std::max(prof_->at(o.s), 6.0f);
        const float vEq = o.vAlong * vFree / pThere;                               // its pace translated to where I am
        const bool slowObstacle = o.vAlong < 0.35f * std::max(pThere, 8.0f);      // spun, stalled or crawling car
        const float advantage = vFree - vEq;
        const float oc = 0.5f * (o.dLo + o.dHi), hwO = 0.5f * (o.dHi - o.dLo);
        float clr = slowObstacle ? clampf(0.35f + 0.022f * v, 0.35f, 1.15f) : side;  // a stopped car gets more room the faster it is passed
        if (creepTimer_ > 1.5f) clr = 0.22f;                                       // squeezing past a parked car at walking pace
        const float sep = hwO + clr + hw;                                          // distance between the two centres while passing
        const float offO = oc - line_->offsetAt(o.s);                              // the other car relative to my racing line
        // the next corner decides which side is worth having and how much time there is
        // A corner is wherever the line needs a good part of the grip at the speed planned there: a tight
        // bend at any speed, or a fast sweep that is taken close to the limit (two cars abreast do not fit through
        // either of them on the racing line).
        float cornerK = 0.0f, cornerAt = 1e9f;
        for (float x = 0.0f; x < 260.0f; x += 5.0f) {
            float kx = line_->at(line_->curvature, s + x);
            float vp = prof_->at(s + x);
            if (std::fabs(kx) > 0.011f || std::fabs(kx) * vp * vp > 0.5f * A.safeLatAccel) { cornerK = kx; cornerAt = x; break; }
        }
        const int inside = cornerK > 0.0f ? 1 : -1;
        const float closeRate = std::max(std::max(closing, 0.5f * advantage), 0.5f);
        const float tAlongside = (gap + 1.0f) / closeRate;                         // until the noses overlap
        const float tClear = (gap + 2.0f * (o.halfS + hl) + 1.0f) / closeRate;     // until I am completely ahead
        const float tCorner = cornerAt / std::max(v, 5.0f);
        // Is there room to pass on that side? For a stopped car only the stretch beside it matters (before it the
        // target is simply kept on the road); for a moving car the whole shifted line has to be drivable.
        auto fits = [&](int sd) {
            const float offset = offO + static_cast<float>(sd) * sep;
            const float from = slowObstacle ? std::max(gap - 3.0f, 0.0f) : 0.0f;    // a moving car: the shifted line has to be drivable all the way
            const float until = slowObstacle ? gap + 2.0f * (o.halfS + hl) + 4.0f : std::min(v * (tClear + 0.3f), 260.0f);
            for (float x = from; x <= until; x += 5.0f) {
                float wHalf = line_->at(line_->width, s + x);
                float lo = -(wHalf - hw - 0.30f), hi = wHalf - hw - 0.30f;
                float dd = line_->offsetAt(s + x) + offset;
                float over = dd < lo ? lo - dd : (dd > hi ? dd - hi : 0.0f);
                if (over <= 0.25f) continue;
                // no room for both from the turn-in point on: acceptable on the inside, where this car takes the tighter
                // line and the other one has to leave room (the decision below requires being alongside by then)
                if (sd == inside && cornerAt < 1e8f && !slowObstacle && x >= cornerAt - 6.0f) continue;
                return false;
            }
            const float centre = oc + static_cast<float>(sd) * sep;
            const float tThere = slowObstacle ? gap / std::max(v, 3.0f) : std::min(tAlongside, 6.0f);   // when I get there
            for (int k = 0; k < count; ++k) {      // will a third car be in that corridor then?
                if (k == index_ || k == subject || !seen[k].valid) continue;
                if (seen[k].rel < 0.0f) continue;          // cars behind me will still be behind me then
                const CarObservation& t3 = seen[k].o;
                if (slowObstacle && t3.vAlong > 3.0f) continue;   // a moving car going round the same obstacle is simply followed
                if (std::fabs(track_->deltaS(t3.s, o.s) + (t3.vAlong - o.vAlong) * tThere) > t3.halfS + o.halfS + 6.0f) continue;
                if (t3.dHi + 0.2f > centre - hw && t3.dLo - 0.2f < centre + hw) return false;
            }
            return true;
        };
        const bool okL = fits(-1), okR = fits(1);
        dbg[0] = okL ? 1.0f : 0.0f; dbg[1] = okR ? 1.0f : 0.0f; dbg[2] = advantage; dbg[3] = tAlongside; dbg[4] = tCorner; dbg[5] = cornerAt; dbg[6] = gap; dbg[7] = tClear;
        int wantSide = 0;
        if (slowObstacle) {
            // a stopped car: the side with the shorter sideways move, unless it is the tight one; the choice is kept
            // unless the other side is clearly better (e.g. after getting stuck in a narrow gap)
            const float wAt = line_->at(line_->width, o.s);
            const float roomL = (o.dLo + wAt) - 2.0f * hw, roomR = (wAt - o.dHi) - 2.0f * hw;      // spare width on each side
            float costL = std::fabs(oc - sep - d) + (roomL < 0.9f ? 4.0f : 0.0f) - (passTarget == subject && passSide < 0 ? 1.5f : 0.0f);
            float costR = std::fabs(oc + sep - d) + (roomR < 0.9f ? 4.0f : 0.0f) - (passTarget == subject && passSide > 0 ? 1.5f : 0.0f);
            if (okL && okR) wantSide = costL <= costR ? -1 : 1;
            else if (okL || okR) wantSide = okL ? -1 : 1;
        } else if (passTarget == subject && passSide != 0) {
            if (passSide < 0 ? okL : okR) wantSide = passSide;                   // keep going on the side already chosen
        } else if (passCooldown_ <= 0.0f) {
            if (false) {
            } else if (!finished && advantage > 1.0f + 3.0f * (1.0f - drv.passCommit) && gap < std::max(30.0f, v * 1.4f)) {
                const bool insideOk = inside > 0 ? okR : okL, outsideOk = inside > 0 ? okL : okR;
                if (cornerAt > 1e8f) {
                    if (okL && okR) wantSide = offO > 0.0f ? -1 : 1;             // the side with more road
                    else if (okL || okR) wantSide = okL ? -1 : 1;
                } else if (insideOk && (tAlongside < tCorner + 0.3f + 0.6f * drv.passCommit || cornerAt > 140.0f)) {
                    wantSide = inside;                                           // down the inside: alongside by turn-in
                } else if (outsideOk && tClear < tCorner - 0.4f) {
                    wantSide = -inside;                                          // round the outside only if it is done before the corner
                }
            }
        }
        if (wantSide != 0) {
            passing = true;
            if (passTarget != subject || passSide != wantSide) passOffset_ = passBlend_ > 0.02f ? passOffset_ : offO + static_cast<float>(wantSide) * sep;
            passSide = wantSide;
            passTarget = subject;
            float want = offO + static_cast<float>(wantSide) * sep;
            passOffset_ += clampf(want - passOffset_, -2.5f * dt, 2.5f * dt);     // follows the other car's own wandering slowly
            passHold_ = 1.0f;
        } else if (passTarget == subject && !slowObstacle) {      // the door has closed: give the attempt up and drop back
            passTarget = -1;
            passSide = 0;
            passCooldown_ = 1.2f;
        }                                                         // (behind a stopped car: wait for the gap, the stopping cap below applies)
        // Close to the car being passed the target must not drift back towards it, whatever the racing line does there
        // (a line that turns in across the other car's position would cut the corner of the detour).
        if (passing && slowObstacle) {
            if (passSide < 0) hazHi = std::min(hazHi, o.dLo - clr - hw);
            else hazLo = std::max(hazLo, o.dHi + clr + hw);
        } else if (passing && gap < 1.5f * clampf(A.lookBase + A.lookPerSpeed * v, A.lookMin, A.lookMax) + 10.0f) {
            // (for a moving car the limit stays on the road: on the inside of a corner the other driver has to leave the room)
            if (passSide < 0) dMaxC = std::min(dMaxC, std::max(o.dLo - clr - hw, rawL));
            else dMinC = std::max(dMinC, std::min(o.dHi + clr + hw, rawR));
        }
        // whatever the plan, never run into a car ahead in my path: keep a speed from which stopping behind it is possible
        float wetTyres = std::min(std::min(self.wheel[0].gripFactor, self.wheel[1].gripFactor), std::min(self.wheel[2].gripFactor, self.wheel[3].gripFactor));
        float aB = 0.80f * A.safeBrakeAccel * std::max(wetTyres, 0.3f);
        // clear of it sideways now and in 0.6 s (the sideways speed the car already has counts), with room left by the
        // cars alongside
        const float dSoon = d + me.vLat * 0.6f;
        const bool clearNow = d + hw < o.dLo - 0.15f || d - hw > o.dHi + 0.15f;
        const bool clearSoon = dSoon + hw < o.dLo - 0.10f || dSoon - hw > o.dHi + 0.10f;
        const bool sandwiched = dMinC > hazHi + 0.05f || dMaxC < hazLo - 0.05f;
        const bool lateralClear = clearNow && (clearSoon || !slowObstacle) && !sandwiched;
        if (!passing) {
            if (subject == blocker || subject == hazard) {
                float want = A.followGap + drv.headway * v;
                float cap = vEq + (gap - want) * 0.9f;
                if (gap < want) cap = std::min(cap, vEq - (want - gap) * 1.6f);
                cap = std::min(cap, std::sqrt(std::max(0.0f, sqr(std::max(vEq, 0.0f)) + 2.0f * aB * std::max(gap - (slowObstacle ? 2.5f : 1.2f), 0.0f))));
                capSpeed = std::min(capSpeed, std::max(cap, 0.0f));
                if (slowObstacle && v < 1.0f) creepTimer_ += dt;
                emergency = closing > 3.0f && gap / closing < 0.9f;
            }
        } else if (!lateralClear) {
            // until the lateral gap exists, keep the closing speed low enough to back out
            float cap = std::sqrt(std::max(0.0f, sqr(std::max(vEq, 0.0f)) + 2.0f * aB * std::max(gap - 0.8f, 0.0f)));
            if (creepTimer_ > 1.5f) cap = std::max(cap, 3.0f);
            capSpeed = std::min(capSpeed, cap);
            emergency = closing > 3.0f && gap / closing < 0.6f;
        } else if (creepTimer_ > 1.5f) {
            capSpeed = std::min(capSpeed, 5.0f);
        }
    } else if (subject >= 0) {
        passing = passTarget == subject && passSide != 0;       // alongside the car being passed: hold the position
        if (passing) passHold_ = 1.0f;
    } else {
        creepTimer_ = 0.0f;
    }
    // a second car in the way while dealing with the first one: simply do not hit it
    if (blocker >= 0 && blocker != subject) {
        const Seen& q = seen[blocker];
        float wetTyres = std::min(std::min(self.wheel[0].gripFactor, self.wheel[1].gripFactor), std::min(self.wheel[2].gripFactor, self.wheel[3].gripFactor));
        float aB = 0.80f * A.safeBrakeAccel * std::max(wetTyres, 0.3f);
        float want = A.followGap + drv.headway * v;
        float vEq2 = q.o.vAlong * vFree / std::max(prof_->at(q.o.s), 6.0f);
        float cap = vEq2 + (q.gapF - want) * 0.9f;
        cap = std::min(cap, std::sqrt(std::max(0.0f, sqr(std::max(vEq2, 0.0f)) + 2.0f * aB * std::max(q.gapF - 1.2f, 0.0f))));
        capSpeed = std::min(capSpeed, std::max(cap, 0.0f));
    }
    // pass state: move over gradually, hold the position until clear, then drift back to the line
    if (passing) {
        float rate = (emergency ? 3.2f : 1.0f + 0.6f * drv.passCommit);
        passBlend_ = std::min(1.0f, passBlend_ + rate * dt);
    } else {
        if (alongside && passBlend_ > 0.0f) passHold_ = std::max(passHold_, 0.5f);
        if (passHold_ > 0.0f) passHold_ -= dt;
        else passBlend_ = std::max(0.0f, passBlend_ - 0.55f * dt);
        if (passBlend_ <= 0.0f) { passSide = 0; passTarget = -1; passOffset_ = 0.0f; }
    }

    // ---- lateral target at the preview distance
    float look = clampf(A.lookBase + A.lookPerSpeed * v, A.lookMin, A.lookMax);
    if (recovering) look = 9.0f;
    int wheelsOff = 0;
    for (const WheelState& w : self.wheel)
        if (w.contact && (w.surface == Surface::Gravel || w.surface == Surface::Grass)) ++wheelsOff;
    auto targetD = [&](float ahead) {
        float t = planD(ahead);
        float wHalf = line_->at(line_->width, s + ahead);
        // own line errors stay inside the planned safe range; only a pass may use the road up to its edge
        float safeLo = line_->at(line_->boundL, s + ahead) - 0.15f, safeHi = line_->at(line_->boundR, s + ahead) + 0.15f;
        float rawLo = -(wHalf - hw - 0.40f), rawHi = wHalf - hw - 0.40f;
        float lo = lerpf(safeLo, std::min(safeLo, rawLo), passBlend_), hi = lerpf(safeHi, std::max(safeHi, rawHi), passBlend_);
        if (dMinC <= dMaxC) t = clampf(t, dMinC, dMaxC);
        else t = 0.5f * (dMinC + dMaxC);
        if (recovering) {
            // rejoin where the car is, not across the road; wait at the edge while faster cars come through
            float edge = clampf(d, rawLo, rawHi);
            t = threatBehind && std::fabs(d) > wHalf - 2.0f ? (d > 0.0f ? rawHi : rawLo) : lerpf(edge, t, saturate(sinceRecover_ / 0.6f));
        }
        t = clampf(t, std::min(lo, rawLo), std::max(hi, rawHi));
        if (!alongside) t = clampf(t, lo, hi);
        if (hazLo <= hazHi) t = clampf(t, hazLo, hazHi);          // never towards a stopped car
        if (wheelsOff > 0 && !recovering) t += d > 0.0f ? -0.6f : 0.6f;   // wheels on the verge: come back onto the asphalt
        return t;
    };
    const float dT = targetD(look);
    lateralTarget = dT;
    // squeezed off the road by cars alongside: give the place up
    if (dMinC > rawR + 0.3f || dMaxC < rawL - 0.3f || dMinC > dMaxC) capSpeed = std::min(capSpeed, std::max(v - 2.0f, 5.0f));

    // ---- speed target
    const float tLook = 0.10f + 0.5f * drv.latency;
    const float sA = s + v * tLook;
    const float margin = drv.brakeMargin * (v / 27.78f) * marginScale;
    float vRef = std::min(prof_->at(sA), prof_->at(sA + margin));
    vRef *= speedError(odo_);
    const float kNear = line_->at(line_->curvature, s + v * 0.5f);
    const float lineD = line_->offsetAt(s);
    if (std::fabs(kNear) > 0.004f) {
        // off the planned line the corner radius changes: slow down when running inside it
        float inside = (d - lineD) * (kNear > 0.0f ? 1.0f : -1.0f);
        vRef *= std::sqrt(clampf(1.0f - inside * std::fabs(kNear), 0.55f, 1.0f));
        // water the plan did not expect (off line): corner speed follows the grip actually ahead
        if (std::fabs(d - lineD) > 0.5f) {
            float sx = s + v * 0.5f;
            float depth = std::max(track_->water().depthMm(sx, d - 0.8f), track_->water().depthMm(sx, d + 0.8f));
            float dampH = std::max(WaterField::dampOf(track_->water().sampleMm(sx, d - 0.8f)), WaterField::dampOf(track_->water().sampleMm(sx, d + 0.8f)));
            float wetHere = wetGripFactor(dampH, depth, v, 1.0f, 0.0f);
            float wetPlan = wetGripFactor(line_->at(line_->damp, sx), line_->at(line_->waterMm, sx), v, 1.0f, 0.0f);
            if (wetHere < wetPlan) vRef *= std::sqrt(wetHere / wetPlan);
        }
    }
    // The planned speed belongs to the racing line, which straightens every bend by using the whole road. A car
    // that is away from that line - passing, leaving room for a car alongside, or simply knocked off line - cannot
    // straighten the bend in the same way: at best it follows the road at its own distance from the edge. Its
    // corner speed is therefore the one of that parallel path, and it brakes for it in time instead of discovering
    // the difference at the apex (this is what used to carry cars off the outside of the fast first sweep in traffic).
    const float offNow = d - lineD;
    if (passBlend_ > 0.05f || alongside || std::fabs(offNow) > 0.6f) {
        const float aB = A.offLineBrake * A.safeBrakeAccel * drv.brakeUse;
        for (float x = 0.0f; x <= 160.0f; x += 6.0f) {
            const float sx = s + x;
            const float kc = track_->frameAt(track_->wrapS(sx)).curvature;       // the road itself, not the line
            if (std::fabs(kc) < 0.003f) continue;
            const float lineX = line_->offsetAt(sx);
            // how far from the line the car will be there: the planned target, or what is left of the present error
            // (it can be worked off at about 1.2 m per second), whichever is larger
            const float left = std::max(std::fabs(offNow) - 1.2f * x / std::max(v, 8.0f), 0.0f) * (offNow > 0.0f ? 1.0f : -1.0f);
            const float plan = targetD(x) - lineX;
            const float off = std::fabs(plan) > std::fabs(left) ? plan : left;
            const float w = smoothstep(0.6f, 2.2f, std::fabs(off));
            if (w <= 0.0f) continue;
            const float kPar = kc / std::max(1.0f - (lineX + off) * kc, 0.5f);    // radius grows on the outside, shrinks on the inside
            const float vLine = prof_->at(sx);
            // grip on that path: the racing line was planned around the standing water, an improvised path may run through it
            const float pd = lineX + off;
            const WaterField& wf = track_->water();
            const float depth = std::max(wf.depthMm(sx, pd - 0.8f), wf.depthMm(sx, pd + 0.8f));
            const float dampP = std::max(WaterField::dampOf(wf.sampleMm(sx, pd - 0.8f)), WaterField::dampOf(wf.sampleMm(sx, pd + 0.8f)));
            const float wetPath = wetGripFactor(dampP, depth, vLine, 1.0f, 0.0f);
            const float wetLine = wetGripFactor(line_->at(line_->damp, sx), line_->at(line_->waterMm, sx), vLine, 1.0f, 0.0f);
            const float wetRatio = std::min(wetPath / std::max(wetLine, 0.2f), 1.0f);
            // (a little under the limit of that path: an improvised line needs room for corrections that the planned one does not)
            const float vPar = A.offLineSpeed * drv.cornerSpeed * std::sqrt(prof_->latAt(sx) * wetRatio / std::max(std::fabs(kPar), 1e-4f));
            const float vl = lerpf(vLine, std::min(vLine, vPar), w);
            vRef = std::min(vRef, std::sqrt(vl * vl + 2.0f * aB * x));
        }
    }
    if (finished) vRef = std::min(vRef * 0.55f, 30.0f);            // cool-down after the flag
    if (cautious_ > 0.0f) vRef *= 0.94f;
    if (wheelsOff > 0) vRef *= 0.96f;
    if (recovering) vRef = std::min(vRef, 13.0f);
    const bool capped = capSpeed < vRef + 0.5f;                    // traffic really limits the speed here
    vRef = std::min(vRef, capSpeed);
    targetSpeed = vRef;

    // ---- pedals: the acceleration the plan asks for here plus a correction of the speed error,
    // turned into pedal travel with the car's own engine, gearing and brake data (no hidden forces)
    const float err = vRef - v;
    auto refAt = [&](float x) { return std::min(prof_->at(x), prof_->at(x + margin)); };
    const float v1 = refAt(sA), v2 = refAt(sA + 3.0f);
    float planAcc = (v2 * v2 - v1 * v1) / 6.0f;                   // m/s^2 along the speed curve this driver follows
    if (planAcc < 0.0f) planAcc *= saturate(1.0f - err);          // already slower than planned: no need to brake with the plan
    const float wetNow = std::max(0.3f, std::min(std::min(self.wheel[0].gripFactor, self.wheel[1].gripFactor), std::min(self.wheel[2].gripFactor, self.wheel[3].gripFactor)));
    const float gradeHere = line_->at(line_->grade, s);
    float aCmd = planAcc + 0.9f * err;
    if (capped || finished || recovering) aCmd = std::min(aCmd, 1.4f * err);   // traffic / cool-down: follow the cap, not the plan
    if (emergency) aCmd = std::min(aCmd, -A.safeBrakeAccel);
    float thrT = 0.0f, brkT = 0.0f;
    const float resist = dragDecel(car_, v) + 9.81f * gradeHere;  // what slows the car without any pedal
    if (aCmd < -resist - 0.4f) {
        brkT = saturate((-aCmd - resist) * car_.mass / car_.brakeForce);
        if (emergency) brkT = 1.0f;
    } else {
        float kHere = line_->at(line_->curvature, s);
        float latUse = clampf(v * v * std::fabs(kHere) / std::max(sampleLoop(prof_->latLimit, s / prof_->ds), 2.0f), 0.0f, 1.0f);
        float aMax = A.safeTraction * drv.exitThrottle * wetNow * std::sqrt(std::max(0.03f, 1.0f - latUse * latUse));
        float rearSlip = std::max(self.wheel[kRL].slipNorm, self.wheel[kRR].slipNorm);
        if (rearSlip > 1.25f && v > 6.0f) aMax *= 0.5f;           // the rear is already sliding: ease off
        aCmd = std::min(aCmd, aMax);
        // pedal position that gives this acceleration in the gear the car is in right now
        float ratio = std::fabs(self.driveRatio());
        float wheelForce = (aCmd + resist) * car_.mass;
        float engineBrake = car_.engineBrakeNm + car_.engineBrakePerRpm * self.rpm;
        float wantTorque = wheelForce * car_.wheelRadius / std::max(ratio * car_.efficiency, 0.1f);
        thrT = saturate((wantTorque + engineBrake) / std::max(self.torqueAt(self.rpm) + engineBrake, 1.0f));
    }
    if (clock_ < drv.latency + 0.05f) thrT = 0.0f;                 // reaction time at the start signal
    throttle_ = thrT > throttle_ ? std::min(thrT, throttle_ + drv.throttleRise * dt) : thrT;
    brake_ = brkT;

    // ---- steering. Normal driving: a path-tracking law (curvature of the plan ahead as feed-forward,
    // lateral and course error as feedback) with the measured understeer of the car. Far from the
    // path (after a spin, off the road): pure pursuit of a point ahead, which converges from any pose.
    // In a slide: point the front wheels where the car is going and wait for the grip to come back.
    float delta;
    float slide = 0.0f;
    {
        Vec3 target = track_->pointAt(s + look, dT);
        Vec3 local = rotateInv(self.rot, target - self.pos);
        float dist = std::max(std::sqrt(local.x * local.x + local.z * local.z), 1.0f);
        float alpha = std::atan2(local.z, std::max(local.x, 0.3f));
        if (local.x < 0.0f) alpha = local.z >= 0.0f ? 1.2f : -1.2f;    // target behind the car: full lock towards it
        float pursuit = std::atan(2.0f * car_.wheelbase * std::sin(alpha) / dist);

        const float vv = std::max(v, 8.0f);
        const float e = d - targetD(0.0f);                             // + = right of the path
        const float slope = (targetD(4.0f) - targetD(0.0f)) / 4.0f;    // direction of the path relative to the road
        const float course = v > 5.0f ? std::atan2(me.vLat, std::max(vAlong, 1.0f)) : me.yawErr;
        const float psi = course - std::atan(slope);                   // + = travelling to the right of the path
        float kFF = line_->at(line_->curvature, s + A.steerLead * v);
        // grip the plan may use here, minus what the brakes are taking
        const float limit = std::max(sampleLoop(prof_->latLimit, s / prof_->ds), 3.0f) * wetNow;
        const float brakeDecel = brake_ * car_.brakeForce / car_.mass;
        const float ayRoom = std::sqrt(std::max(sqr(limit) - sqr(brakeDecel), sqr(0.35f * limit)));
        const float aAuth = A.trackAuthority * ayRoom;   // grip assumed available to stop a lateral approach
        // feedback: approach the path at an angle that can still be arrested with the available grip
        // (linear second-order tracking for small errors, deceleration-limited approach for large ones)
        float approach = clampf(A.trackFreq / (2.0f * A.trackDamping) * e, -0.75f * std::sqrt(2.0f * aAuth * std::fabs(e)), 0.75f * std::sqrt(2.0f * aAuth * std::fabs(e)));
        float psiWant = -approach / vv;
        {
            // Road-edge guard. Whatever the target path does (a pass that moves over while the racing line also heads
            // for the apex, a target clamped at the edge with a kink in it), the car never travels towards the inside
            // edge of a bend, or towards either edge of a straight, faster than it can still arrest with the grip it
            // has. (The outside edge of a bend is left to the plan: the racing line arrives there on purpose, carried
            // by the bend itself, and the speed limit for cars that are off the line covers the rest.)
            const float kRoad = track_->frameAt(track_->wrapS(s + 0.25f * vv)).curvature;
            const float edge = line_->at(line_->width, s) - hw - 0.10f;      // car centre with its wheels at the edge of the asphalt
            const float latMaxR = kRoad > -0.0015f ? 0.8f * std::sqrt(2.0f * aAuth * std::max(edge - d, 0.0f)) : 1e9f;
            const float latMaxL = kRoad < 0.0015f ? 0.8f * std::sqrt(2.0f * aAuth * std::max(edge + d, 0.0f)) : 1e9f;
            const float pathAngle = std::atan(slope);
            const float wantRoad = clampf((pathAngle + psiWant) * vv, -latMaxL, latMaxR);   // lateral speed asked for, relative to the road
            psiWant = wantRoad / vv - pathAngle;
        }
        float kFB = -(2.0f * A.trackDamping * A.trackFreq / vv) * (std::sin(clampf(psi, -1.0f, 1.0f)) - psiWant);
        // yaw-rate damping: a car that rotates faster than the commanded path needs is eased back at once
        const float yawRight = -dot(self.angVel, self.up());            // + = rotating to the right
        float kDamp = -A.yawDamping * (yawRight - vv * (kFF + kFB)) / vv;
        float ayRoomNow = ayRoom;
        {
            // The friction circle has one owner at a time. When holding the path needs more lateral grip than the brakes
            // are leaving (a change of line while braking for a corner), the brakes give way, as a driver would ease
            // the pedal to make the car turn; the speed is then taken off a moment later, on a straighter path.
            const float ayNeed = std::min(std::fabs(vv * vv * (kFF + kFB + kDamp)), 0.80f * limit);
            if (ayNeed > ayRoom && brake_ > 0.0f && !emergency) {
                const float decelOk = std::sqrt(std::max(sqr(limit) - sqr(ayNeed), 0.0f));
                brake_ = std::min(brake_, decelOk * car_.mass / car_.brakeForce);
                const float decelNow = brake_ * car_.brakeForce / car_.mass;
                ayRoomNow = std::sqrt(std::max(sqr(limit) - sqr(decelNow), sqr(0.35f * limit)));
            }
        }
        float ay = clampf(vv * vv * (kFF + kFB + kDamp), -ayRoomNow, ayRoomNow);
        float kCmd = ay / (vv * vv);
        float tracking = std::atan(car_.wheelbase * kCmd) + A.understeer1 * ay + A.understeer3 * ay * ay * ay;
        // The angle above is the steady-state answer. A car that is not (yet) turning at the rate this asks for - a body
        // still swinging the other way under braking, a front axle that has been unloaded - gets more lock, a car that
        // turns faster than asked gets less: the yaw rate itself is tracked, within a few degrees of steering.
        if (v > 12.0f) tracking += clampf(A.yawRateGain * (ay / vv - yawRight), -A.yawRateLock, A.yawRateLock);

        float far = saturate(std::max(std::fabs(me.yawErr - std::atan(slope)) - 0.45f, 0.0f) / 0.3f);
        if (recovering) far = 1.0f;
        delta = lerpf(tracking, pursuit, far);
        // body slip angle: beyond a few degrees the car is sliding, whatever the plan says
        float beta = v > 5.0f ? std::atan2(dot(self.vel, self.right()), std::max(dot(self.vel, self.forward()), 3.0f)) : 0.0f;
        slideFilter_ += (beta - slideFilter_) * std::min(1.0f, dt / 0.04f);
        slide = saturate((std::fabs(slideFilter_) - 0.075f) / 0.09f);
        float catchAngle = clampf(slideFilter_ * 1.05f - 0.10f * (yawRight - vv * kFF), -car_.steerLock, car_.steerLock);
        delta = lerpf(delta, catchAngle, slide);
    }
    in.steer = clampf(delta / car_.steerLock, -1.0f, 1.0f);
    {   // the rear going light under braking in a corner: release some pressure before it steps out
        float rearSlip = std::max(self.wheel[kRL].slipNorm, self.wheel[kRR].slipNorm);
        if (brake_ > 0.2f && rearSlip > 0.95f && v > 15.0f && !emergency) brake_ *= lerpf(1.0f, 0.55f, saturate((rearSlip - 0.95f) / 0.4f));
    }
    if (slide > 0.0f) {            // while sliding: neither power nor heavy braking
        throttle_ = std::min(throttle_, lerpf(1.0f, 0.15f, slide));
        brake_ = std::min(brake_, lerpf(1.0f, 0.35f, slide));
    }

    // ---- mode shown in the diagnostics
    if (finished) mode = AiMode::Finished;
    else if (recovering) mode = AiMode::Recover;
    else if (passing || passBlend_ > 0.05f) mode = emergency ? AiMode::Avoid : AiMode::Pass;
    else if (capped) mode = AiMode::Follow;
    else mode = AiMode::Race;

    // ---- stuck recovery: controlled reversing first, then (bounded) a reset with the standard penalty
    if (v > 9.0f) { reverseCount_ = 0; stuckTimer_ = 0.0f; }
    bool wantMove = vRef > 3.0f && !finished;
    if (!reversing_) {
        if (v < A.stuckSpeed && wantMove) stuckTimer_ += dt;
        else if (v > 2.5f) stuckTimer_ = 0.0f;
        if (stuckTimer_ > A.stuckTime) {
            stuckTimer_ = 0.0f;
            if (reverseCount_ >= A.reverseAttempts) {
                wantsReset = true;
                reverseCount_ = 0;
            } else {
                reversing_ = true;
                reverseTimer_ = 0.0f;
                ++reverseCount_;
                ++reverses;
            }
        }
    }
    if (reversing_) {
        mode = AiMode::Reverse;
        reverseTimer_ += dt;
        bool carBehind = false;
        for (int j = 0; j < count; ++j) {
            if (j == index_ || !others[j].valid) continue;
            float rel = track_->deltaS(others[j].s, s) * (std::fabs(me.yawErr) > kHalfPi ? -1.0f : 1.0f);   // "behind" follows the nose
            if (rel < 0.0f && -rel < others[j].halfS + hl + 5.0f && others[j].dHi > me.dLo - 0.3f && others[j].dLo < me.dHi + 0.3f) carBehind = true;
        }
        in.reverse = true;
        in.throttle = carBehind ? 0.0f : 0.5f;
        in.brakePedal = carBehind ? 1.0f : 0.0f;
        // backing up with right lock swings the nose to the left: steer towards the heading error
        float st = clampf(me.yawErr * 1.6f, -1.0f, 1.0f);
        if (std::fabs(me.yawErr) < 0.25f) st = clampf(-d * 0.25f, -0.6f, 0.6f);   // parallel to a wall: swing the tail towards the road centre
        in.steer = st;
        bool aligned = std::fabs(me.yawErr) < 0.30f && reverseTimer_ > 1.0f;
        if (reverseTimer_ > A.reverseTime || aligned) reversing_ = false;
        throttle_ = 0.0f;
        return in;
    }
    if (self.gear < 0) {           // still rolling backwards: stop, then first gear engages
        in.brakePedal = 1.0f;
        in.throttle = 0.0f;
        in.reverse = false;
        throttle_ = 0.0f;
        return in;
    }
    in.throttle = throttle_;
    in.brakePedal = brake_;
    return in;
}

}  // namespace hr
