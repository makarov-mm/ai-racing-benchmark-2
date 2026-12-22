#include "track/Track.h"
#include <cmath>
#include <algorithm>

namespace sc {

// Periodic cubic B-spline basis evaluation (guarantees C2 continuity everywhere including loop seam)
static Vec3 evalCubicBSpline(const Vec3& p0, const Vec3& p1, const Vec3& p2, const Vec3& p3, float t) {
    float t2 = t * t;
    float t3 = t2 * t;
    float b0 = (1.0f - t) * (1.0f - t) * (1.0f - t) / 6.0f;
    float b1 = (3.0f * t3 - 6.0f * t2 + 4.0f) / 6.0f;
    float b2 = (-3.0f * t3 + 3.0f * t2 + 3.0f * t + 1.0f) / 6.0f;
    float b3 = t3 / 6.0f;
    return p0 * b0 + p1 * b1 + p2 * b2 + p3 * b3;
}

static float evalCubicBSplineScalar(float p0, float p1, float p2, float p3, float t) {
    float t2 = t * t;
    float t3 = t2 * t;
    float b0 = (1.0f - t) * (1.0f - t) * (1.0f - t) / 6.0f;
    float b1 = (3.0f * t3 - 6.0f * t2 + 4.0f) / 6.0f;
    float b2 = (-3.0f * t3 + 3.0f * t2 + 3.0f * t + 1.0f) / 6.0f;
    float b3 = t3 / 6.0f;
    return p0 * b0 + p1 * b1 + p2 * b2 + p3 * b3;
}

void Track::SpatialGrid::init(float minX_, float minZ_, float maxX_, float maxZ_, float cellSz) {
    cellSize = cellSz;
    minX = minX_ - cellSz;
    minZ = minZ_ - cellSz;
    cols = std::max(1, static_cast<int>(std::ceil((maxX_ - minX_ + 2.0f * cellSz) / cellSz)));
    rows = std::max(1, static_cast<int>(std::ceil((maxZ_ - minZ_ + 2.0f * cellSz) / cellSz)));
    cells.assign(static_cast<size_t>(cols) * static_cast<size_t>(rows), {});
}

void Track::SpatialGrid::insert(const AABB& box, int idx) {
    int x0 = std::clamp(static_cast<int>(std::floor((box.minP.x - minX) / cellSize)), 0, cols - 1);
    int x1 = std::clamp(static_cast<int>(std::floor((box.maxP.x - minX) / cellSize)), 0, cols - 1);
    int z0 = std::clamp(static_cast<int>(std::floor((box.minP.z - minZ) / cellSize)), 0, rows - 1);
    int z1 = std::clamp(static_cast<int>(std::floor((box.maxP.z - minZ) / cellSize)), 0, rows - 1);
    for (int z = z0; z <= z1; ++z) {
        for (int x = x0; x <= x1; ++x) {
            cells[static_cast<size_t>(z) * static_cast<size_t>(cols) + static_cast<size_t>(x)].push_back(idx);
        }
    }
}

void Track::SpatialGrid::query(const AABB& box, std::vector<int>& out, std::vector<uint32_t>& stampBuf, uint32_t stamp) const {
    out.clear();
    if (cols <= 0 || rows <= 0) return;
    int x0 = std::clamp(static_cast<int>(std::floor((box.minP.x - minX) / cellSize)), 0, cols - 1);
    int x1 = std::clamp(static_cast<int>(std::floor((box.maxP.x - minX) / cellSize)), 0, cols - 1);
    int z0 = std::clamp(static_cast<int>(std::floor((box.minP.z - minZ) / cellSize)), 0, rows - 1);
    int z1 = std::clamp(static_cast<int>(std::floor((box.maxP.z - minZ) / cellSize)), 0, rows - 1);
    for (int z = z0; z <= z1; ++z) {
        for (int x = x0; x <= x1; ++x) {
            const auto& bucket = cells[static_cast<size_t>(z) * static_cast<size_t>(cols) + static_cast<size_t>(x)];
            for (int idx : bucket) {
                if (stampBuf[static_cast<size_t>(idx)] != stamp) {
                    stampBuf[static_cast<size_t>(idx)] = stamp;
                    out.push_back(idx);
                }
            }
        }
    }
}

void Track::build(uint64_t /*seed*/) {
    isFlatStrip_ = false;
    flatUniformWaterMm_ = 0.0f;
    flatWetPatch_ = {};

    // Costa Solare Circuit (~2.73 km, elevation 8.1m..51.0m, 450m downhill start straight toward the sea)
    std::vector<ControlPoint> cps = {
        {{   0.0f, 43.0f,  -40.0f}, 5.8f,  0.0f, false}, // 0 - pre-start
        {{   0.0f, 40.5f,   40.0f}, 5.8f,  0.0f, false}, // 1 - start grid / arch
        {{   0.0f, 34.0f,  160.0f}, 5.6f,  0.0f, false}, // 2 - downhill straight
        {{   0.0f, 26.5f,  290.0f}, 5.5f,  0.0f, false}, // 3 - downhill straight
        {{   2.0f, 20.0f,  415.0f}, 5.5f,  1.5f, false}, // 4 - coastal turn-in

        // Sector 1: Fast Coastal Sweep (+5 deg banking)
        {{  38.0f, 16.5f,  515.0f}, 5.4f,  4.8f, false},
        {{ 135.0f, 15.5f,  570.0f}, 5.4f,  5.2f, false},
        {{ 250.0f, 17.5f,  550.0f}, 5.3f,  4.2f, false},

        // Sector 2: Pine Canyon S-Bends
        {{ 335.0f, 21.5f,  465.0f}, 5.1f,  2.5f, false},
        {{ 350.0f, 25.0f,  355.0f}, 5.0f, -3.5f, false},
        {{ 435.0f, 28.5f,  275.0f}, 5.0f,  3.8f, false},
        {{ 505.0f, 31.5f,  180.0f}, 5.0f, -3.2f, false},
        {{ 485.0f, 34.0f,   70.0f}, 5.0f,  1.5f, false},

        // Sector 3: Cliffside Covered Gallery
        {{ 430.0f, 31.0f,  -30.0f}, 5.0f,  2.0f, true },
        {{ 370.0f, 25.0f, -135.0f}, 5.0f,  2.0f, true },
        {{ 300.0f, 18.5f, -230.0f}, 5.1f,  1.0f, false},

        // Sector 4: Marina Braking Approach (150/100/50m boards) + Hairpin
        {{ 205.0f, 12.5f, -320.0f}, 5.3f,  0.0f, false},
        {{ 110.0f,  9.0f, -400.0f}, 5.5f,  0.0f, false},
        {{  25.0f,  8.0f, -460.0f}, 5.8f,  1.0f, false},
        {{ -38.0f,  8.0f, -478.0f}, 6.0f,  3.5f, false},
        {{ -74.0f,  9.5f, -430.0f}, 5.8f,  3.0f, false},
        {{ -45.0f, 13.5f, -360.0f}, 5.4f,  0.5f, false},

        // Sector 5: Mountain Climb & Ridge Return
        {{-125.0f, 22.5f, -305.0f}, 5.2f, -2.5f, false},
        {{-200.0f, 34.5f, -230.0f}, 5.2f,  3.5f, false},
        {{-198.0f, 46.0f, -135.0f}, 5.2f,  4.0f, false},
        {{-122.0f, 52.5f,  -95.0f}, 5.4f,  3.0f, false},
        {{ -32.0f, 49.0f, -112.0f}, 5.6f,  1.5f, false},
        {{  -2.0f, 45.5f,  -85.0f}, 5.8f,  0.0f, false},
    };

    buildClosedSpline(cps);
    buildSurfaceZonesAndFeatures();
    buildCheckpoints();
    buildCollisionGeometry();
    buildSpatialGrids();
    runSelfDiagnostics();
}

void Track::buildFlatTestStrip(float lengthMeters, float widthMeters, SurfaceType surface, float uniformWaterDepthMm) {
    isFlatStrip_ = true;
    flatUniformWaterMm_ = (surface == SurfaceType::WetAsphalt)
        ? (uniformWaterDepthMm > 0.0f ? uniformWaterDepthMm : 4.5f)
        : uniformWaterDepthMm;
    flatWetPatch_ = {};
    samples_.clear();
    checkpoints_.clear();
    wetZones_.clear();
    brakingMarkers_.clear();
    collisionTris_.clear();
    barriers_.clear();

    const float ds = 4.0f;
    int count = static_cast<int>(std::ceil(lengthMeters / ds));
    totalLength_ = static_cast<float>(count) * ds;
    float halfW = widthMeters * 0.5f;

    samples_.resize(static_cast<size_t>(count));
    for (int i = 0; i < count; ++i) {
        TrackSample& s = samples_[static_cast<size_t>(i)];
        s.s = static_cast<float>(i) * ds;
        s.pos = {0.0f, 0.0f, s.s};
        s.tangent = {0.0f, 0.0f, 1.0f};
        s.right = {-1.0f, 0.0f, 0.0f}; // RH screen-right = cross(tangent, up)
        s.up = {0.0f, 1.0f, 0.0f};
        s.halfWidth = halfW;
        s.wetness = (flatUniformWaterMm_ > 0.05f || surface == SurfaceType::WetAsphalt) ? 1.0f : 0.0f;
    }

    float extraW = halfW + 10.0f;
    for (int i = 0; i < count - 1; ++i) {
        float z0 = samples_[static_cast<size_t>(i)].s - 20.0f;
        float z1 = samples_[static_cast<size_t>(i + 1)].s - 20.0f;
        Vec3 a(-extraW, 0.0f, z0);
        Vec3 b( extraW, 0.0f, z0);
        Vec3 c( extraW, 0.0f, z1);
        Vec3 d(-extraW, 0.0f, z1);
        collisionTris_.push_back({a, c, b, {0, 1, 0}, surface});
        collisionTris_.push_back({a, d, c, {0, 1, 0}, surface});
    }

    for (int side = -1; side <= 1; side += 2) {
        float x = static_cast<float>(side) * (halfW + 1.5f);
        for (int i = 0; i < count - 1; ++i) {
            float z0 = samples_[static_cast<size_t>(i)].s - 20.0f;
            float z1 = samples_[static_cast<size_t>(i + 1)].s - 20.0f;
            BarrierSegment seg;
            seg.a = {x, 0.0f, z0};
            seg.b = {x, 0.0f, z1};
            seg.normal = {-static_cast<float>(side), 0.0f, 0.0f};
            seg.height = 1.5f;
            seg.isWall = false;
            seg.bounds.expand(seg.a);
            seg.bounds.expand(seg.b + Vec3(0, seg.height, 0));
            barriers_.push_back(seg);
        }
    }

    buildSpatialGrids();
    diag_.totalLength = totalLength_;
    diag_.collisionTriCount = static_cast<int>(collisionTris_.size());
    diag_.barrierSegCount = static_cast<int>(barriers_.size());
}

void Track::buildWetPatchTestStrip(float lengthMeters, float wetStartZ, float wetEndZ,
                                   float wetLatMin, float wetLatMax, float depthMm) {
    buildFlatTestStrip(lengthMeters, 24.0f, SurfaceType::DryAsphalt, 0.0f);
    flatWetPatch_.active = true;
    flatWetPatch_.zStart = wetStartZ;
    flatWetPatch_.zEnd = wetEndZ;
    flatWetPatch_.latMin = wetLatMin;
    flatWetPatch_.latMax = wetLatMax;
    flatWetPatch_.depthMm = depthMm;
}

void Track::buildClosedSpline(const std::vector<ControlPoint>& cps) {
    const int n = static_cast<int>(cps.size());
    const int densePerSeg = 64;
    const int denseCount = n * densePerSeg;

    struct DensePt {
        Vec3 pos;
        float halfWidth;
        float bankingRad;
        float galleryRaw;
        float cumS;
    };
    std::vector<DensePt> dense(static_cast<size_t>(denseCount) + 1);

    auto getCP = [&](int idx) -> const ControlPoint& {
        int m = idx % n;
        if (m < 0) m += n;
        return cps[static_cast<size_t>(m)];
    };

    float accS = 0.0f;
    for (int i = 0; i <= denseCount; ++i) {
        int seg = (i / densePerSeg) % n;
        float t = static_cast<float>(i % densePerSeg) / static_cast<float>(densePerSeg);
        if (i == denseCount) { seg = 0; t = 0.0f; }

        const ControlPoint& c0 = getCP(seg - 1);
        const ControlPoint& c1 = getCP(seg);
        const ControlPoint& c2 = getCP(seg + 1);
        const ControlPoint& c3 = getCP(seg + 2);

        DensePt dp;
        dp.pos = evalCubicBSpline(c0.pos, c1.pos, c2.pos, c3.pos, t);
        dp.halfWidth = evalCubicBSplineScalar(c0.halfWidth, c1.halfWidth, c2.halfWidth, c3.halfWidth, t);
        dp.bankingRad = evalCubicBSplineScalar(c0.bankingDeg, c1.bankingDeg, c2.bankingDeg, c3.bankingDeg, t) * DEG2RAD;
        dp.galleryRaw = evalCubicBSplineScalar(
            c0.gallery ? 1.0f : 0.0f, c1.gallery ? 1.0f : 0.0f,
            c2.gallery ? 1.0f : 0.0f, c3.gallery ? 1.0f : 0.0f, t);

        if (i > 0) accS += length(dp.pos - dense[static_cast<size_t>(i - 1)].pos);
        dp.cumS = accS;
        dense[static_cast<size_t>(i)] = dp;
    }

    totalLength_ = accS;

    const int numSamples = std::max(600, static_cast<int>(std::round(totalLength_ / 2.0f)));
    const float ds = totalLength_ / static_cast<float>(numSamples);
    samples_.resize(static_cast<size_t>(numSamples));

    float startOffsetS = dense[static_cast<size_t>(densePerSeg)].cumS; // CP 1

    int cursor = 0;
    for (int i = 0; i < numSamples; ++i) {
        float targetS = std::fmod(startOffsetS + static_cast<float>(i) * ds, totalLength_);
        if (targetS < 0.0f) targetS += totalLength_;

        if (i == 0 || targetS < dense[static_cast<size_t>(cursor)].cumS) cursor = 0;
        while (cursor + 1 < denseCount && dense[static_cast<size_t>(cursor + 1)].cumS < targetS) ++cursor;

        const DensePt& d0 = dense[static_cast<size_t>(cursor)];
        const DensePt& d1 = dense[static_cast<size_t>(cursor + 1)];
        float segLen = std::max(1e-6f, d1.cumS - d0.cumS);
        float alpha = saturate((targetS - d0.cumS) / segLen);

        TrackSample& s = samples_[static_cast<size_t>(i)];
        s.s = static_cast<float>(i) * ds;
        s.pos = lerp(d0.pos, d1.pos, alpha);
        s.halfWidth = lerpf(d0.halfWidth, d1.halfWidth, alpha);
        s.bankingRad = lerpf(d0.bankingRad, d1.bankingRad, alpha);
        s.galleryBlend = smoothstep(0.32f, 0.62f, lerpf(d0.galleryRaw, d1.galleryRaw, alpha));
        s.isGallery = s.galleryBlend > 0.5f;
    }

    // Stable RH basis matching Vulkan lookAt: Right = cross(Tangent, WorldUp), Up = cross(Right, Tangent)
    for (int i = 0; i < numSamples; ++i) {
        const Vec3& pPrev = samples_[static_cast<size_t>((i - 1 + numSamples) % numSamples)].pos;
        const Vec3& pNext = samples_[static_cast<size_t>((i + 1) % numSamples)].pos;
        Vec3 T = normalize(pNext - pPrev);
        Vec3 R0 = normalize(cross(T, Vec3(0.0f, 1.0f, 0.0f)));
        Vec3 U0 = normalize(cross(R0, T));

        float bank = samples_[static_cast<size_t>(i)].bankingRad;
        float cb = std::cos(bank);
        float sb = std::sin(bank);
        Vec3 R = normalize(R0 * cb + U0 * sb);
        Vec3 U = normalize(cross(R, T));

        samples_[static_cast<size_t>(i)].tangent = T;
        samples_[static_cast<size_t>(i)].right = R;
        samples_[static_cast<size_t>(i)].up = U;
        samples_[static_cast<size_t>(i)].slope = T.y;
    }

    // Signed horizontal curvature (rad/m; + = right turn, - = left turn)
    for (int i = 0; i < numSamples; ++i) {
        const TrackSample& prev = samples_[static_cast<size_t>((i - 2 + numSamples) % numSamples)];
        const TrackSample& curr = samples_[static_cast<size_t>(i)];
        const TrackSample& next = samples_[static_cast<size_t>((i + 2) % numSamples)];
        Vec3 dT = (next.tangent - prev.tangent) / (4.0f * ds);
        samples_[static_cast<size_t>(i)].curvature = dot(dT, curr.right);
    }

    std::vector<float> smoothCurv(static_cast<size_t>(numSamples), 0.0f);
    for (int i = 0; i < numSamples; ++i) {
        float acc = 0.0f;
        for (int k = -4; k <= 4; ++k) {
            acc += samples_[static_cast<size_t>((i + k + numSamples) % numSamples)].curvature;
        }
        smoothCurv[static_cast<size_t>(i)] = acc / 9.0f;
    }
    for (int i = 0; i < numSamples; ++i) {
        TrackSample& s = samples_[static_cast<size_t>(i)];
        float c = smoothCurv[static_cast<size_t>(i)];
        s.curvature = c;
        s.rightCurb = (c > 0.0055f) || (c < -0.0075f);
        s.leftCurb  = (c < -0.0055f) || (c > 0.0075f);
        s.raceLineOffset = clampf(c * 240.0f, -0.58f, 0.58f) * s.halfWidth;
    }
}

void Track::buildSurfaceZonesAndFeatures() {
    const int n = static_cast<int>(samples_.size());

    galleryStartS_ = -1.0f;
    galleryEndS_ = -1.0f;
    for (int i = 0; i < n; ++i) {
        if (samples_[static_cast<size_t>(i)].isGallery) {
            if (galleryStartS_ < 0.0f) galleryStartS_ = samples_[static_cast<size_t>(i)].s;
            galleryEndS_ = samples_[static_cast<size_t>(i)].s;
        }
    }

    // Locate tightest corner after gallery -> Marina Hairpin apex
    float bestCurv = 0.0f;
    hairpinApexS_ = totalLength_ * 0.68f;
    for (int i = 0; i < n; ++i) {
        float s = samples_[static_cast<size_t>(i)].s;
        if (s > galleryEndS_ + 100.0f && s < totalLength_ - 300.0f) {
            float ac = std::fabs(samples_[static_cast<size_t>(i)].curvature);
            if (ac > bestCurv) {
                bestCurv = ac;
                hairpinApexS_ = s;
            }
        }
    }

    // Place 150m, 100m, and 50m braking boards cleanly before hairpin turn-in
    float hairpinTurnInS = wrapS(hairpinApexS_ - 38.0f);
    brakingMarkers_.clear();
    const int dists[3] = {150, 100, 50};
    for (int d : dists) {
        float ms = wrapS(hairpinTurnInS - static_cast<float>(d));
        TrackSample ts = sampleAtS(ms);
        BrakingMarker bm;
        bm.meters = d;
        bm.s = ms;
        bm.onRightSide = true;
        bm.pos = ts.pos + ts.right * (ts.halfWidth + 2.35f);
        bm.right = ts.right;
        bm.forward = ts.tangent;
        bm.up = Vec3(0.0f, 1.0f, 0.0f);
        brakingMarkers_.push_back(bm);
    }

    // ========================================================================
    // Seven Distinct Wet Zones Per Lap (Shared Water-Depth Field 2..12 mm)
    // Dry stretches separate every zone; deepest pools preserve a dry line!
    // ========================================================================
    wetZones_.clear();

    auto addZone = [&](const char* name, float s0, float s1, float latC, float latHW, float depthMm,
                       bool second = false, float s0b = 0, float s1b = 0, float latCb = 0, float latHWb = 0, float depthMmb = 0) {
        WetZone wz;
        wz.name = name;
        wz.sStart = s0;
        wz.sEnd = s1;
        wz.latCenter = latC;
        wz.latHalfWidth = latHW;
        wz.peakDepthMm = depthMm;
        wz.hasSecondLobe = second;
        wz.sStart2 = s0b;
        wz.sEnd2 = s1b;
        wz.latCenter2 = latCb;
        wz.latHalfWidth2 = latHWb;
        wz.peakDepthMm2 = depthMmb;

        float sMin = second ? std::min(s0, s0b) : s0;
        float sMax = second ? std::max(s1, s1b) : s1;
        TrackSample mid = sampleAtS(0.5f * (sMin + sMax));
        wz.planeOrigin = mid.pos + mid.right * (second ? 0.0f : latC);
        wz.planeNormal = mid.up;

        for (float s = sMin; s <= sMax; s += 4.0f) {
            TrackSample ts = sampleAtS(s);
            wz.bounds.expand(ts.pos - ts.right * ts.halfWidth - Vec3(0, 1.0f, 0));
            wz.bounds.expand(ts.pos + ts.right * ts.halfWidth + Vec3(0, 2.0f, 0));
        }
        wetZones_.push_back(std::move(wz));
    };

    // 1. Shallow damp/film patch shortly after the Start Arch (125..185 m, right side, dry left line)
    addZone("Post-Start Shallow Film", 125.0f, 185.0f,  2.2f, 2.7f,  4.4f);

    // 2. Uneven staggered pair on the downhill straight (285..375 m, left then right split-grip pools)
    addZone("Straight Split-Grip Pair",
            285.0f, 336.0f, -2.4f, 2.6f,  7.6f,
            true, 322.0f, 376.0f,  2.5f, 2.6f,  8.6f);

    // 3. Puddle near Pine Canyon S-bend corner apex (825..900 m, shaded left apex, dry outer right line)
    addZone("Pine Canyon Apex Pool", 825.0f, 900.0f, -2.0f, 2.9f, 10.6f);

    // 4. Shallow patch on S-bend corner exit (1095..1160 m, right exit line)
    addZone("S-Bend Exit Film", 1095.0f, 1160.0f,  2.0f, 2.8f,  5.0f);

    // 5. Shaded seepage pool near the Cliffside Gallery rock wall (1330..1435 m, left wall side, dry right line)
    float galPoolS0 = std::max(1200.0f, galleryStartS_ + 25.0f);
    addZone("Gallery Wall Seepage", galPoolS0, galPoolS0 + 105.0f, -1.7f, 3.0f,  9.8f);

    // 6. Partially wet Marina Hairpin braking zone (right past 150m/100m braking boards, dry left line!)
    float brkS0 = wrapS(hairpinTurnInS - 125.0f);
    addZone("Hairpin Braking Zone Pool", brkS0, brkS0 + 105.0f,  1.9f, 3.1f, 11.4f);

    // 7. Shallow shaded patch on mountain climb corner exit (2315..2400 m)
    addZone("Ridge Climb Exit Patch", 2315.0f, 2400.0f, -1.8f, 2.8f,  5.8f);

    for (auto& s : samples_) {
        float peakW = 0.0f;
        for (float f = -0.8f; f <= 0.81f; f += 0.4f) {
            peakW = std::max(peakW, evalWaterAt(s.s, f * s.halfWidth).dampMask);
        }
        s.wetness = peakW;
    }
}

WaterSample Track::evalWaterAt(float s, float lat) const {
    WaterSample out{};
    if (isFlatStrip_) {
        if (flatWetPatch_.active) {
            if (s >= flatWetPatch_.zStart && s <= flatWetPatch_.zEnd &&
                lat >= flatWetPatch_.latMin && lat <= flatWetPatch_.latMax) {
                float fadeZ = smoothstep(flatWetPatch_.zStart, flatWetPatch_.zStart + 2.5f, s) *
                              (1.0f - smoothstep(flatWetPatch_.zEnd - 2.5f, flatWetPatch_.zEnd, s));
                float fadeL = smoothstep(flatWetPatch_.latMin, flatWetPatch_.latMin + 0.6f, lat) *
                              (1.0f - smoothstep(flatWetPatch_.latMax - 0.6f, flatWetPatch_.latMax, lat));
                float mask = fadeZ * fadeL;
                out.depthMm = flatWetPatch_.depthMm * mask;
                out.dampMask = smoothstep(0.0f, 0.25f, mask);
            }
            return out;
        }
        out.depthMm = flatUniformWaterMm_;
        out.dampMask = (flatUniformWaterMm_ > 0.05f) ? 1.0f : 0.0f;
        return out;
    }

    float sw = wrapS(s);
    TrackSample ts = sampleAtS(sw);

    // Keep standing water strictly on paved road & gutter, never on steep cliffs or open air
    if (std::fabs(lat) > ts.halfWidth + 0.65f) return out;

    // Gentle slope drainage factor: water pools more naturally in low slopes and drainage edges
    float slopeFactor = 1.0f - smoothstep(0.08f, 0.18f, std::fabs(ts.slope)) * 0.35f;
    float edgeFade = 1.0f - smoothstep(ts.halfWidth - 0.3f, ts.halfWidth + 0.65f, std::fabs(lat));

    // Crown & banking micro-depression bias (water gathers slightly more off the high center crown)
    float latNorm = clampf(lat / std::max(ts.halfWidth, 1.0f), -1.0f, 1.0f);
    float crownDrain = 0.82f + 0.28f * smoothstep(0.10f, 0.72f, std::fabs(latNorm));

    auto evalLobe = [&](float s0, float s1, float lc, float lhw, float peakMm, uint32_t seedOffset) {
        // Handle wraparound safely if a zone sits near seam
        float marginS = 7.0f;
        if (sw < s0 - marginS || sw > s1 + marginS) return;

        // Multi-scale irregular organic puddle contour noise!
        float nCoarse = noise::fbm2D(sw * 0.048f + 3.1f, lat * 0.22f - 1.7f, 4, 3101u + seedOffset);
        float nFine   = noise::fbm2D(sw * 0.19f  - 5.3f, lat * 0.65f + 2.4f, 3, 7307u + seedOffset);
        float warpS   = (nCoarse - 0.5f) * 14.0f;
        float warpLat = (nCoarse - 0.5f) * 2.1f + (nFine - 0.5f) * 0.65f;

        float effS = sw + warpS;
        float fadeIn  = smoothstep(s0 - 3.0f, s0 + 11.0f, effS);
        float fadeOut = 1.0f - smoothstep(s1 - 11.0f, s1 + 3.0f, effS);
        float along = fadeIn * fadeOut;
        if (along <= 0.001f) return;

        float dLat = std::fabs((lat + warpLat) - lc);
        float dampLat = 1.0f - smoothstep(lhw * 0.58f, lhw + 1.45f, dLat);
        float poolLat = 1.0f - smoothstep(lhw * 0.22f, lhw * 1.05f, dLat);

        // Connected multi-basin puddle height profile
        float basin = along * poolLat * crownDrain * slopeFactor * edgeFade;
        float organicRipple = 0.65f + 0.65f * nCoarse + 0.20f * (nFine - 0.5f);
        float depth = clampf(basin * organicRipple * peakMm, 0.0f, 12.0f);

        // Damp apron extends naturally outside standing pools so edges never look like cut-out decals!
        float damp = saturate(along * dampLat * (0.72f + 0.55f * nCoarse) * edgeFade);
        if (depth > 0.35f) damp = std::max(damp, smoothstep(0.0f, 1.5f, depth));

        out.depthMm = std::max(out.depthMm, depth);
        out.dampMask = std::max(out.dampMask, damp);
    };

    for (size_t i = 0; i < wetZones_.size(); ++i) {
        const auto& wz = wetZones_[i];
        uint32_t sd = static_cast<uint32_t>(i * 197u);
        evalLobe(wz.sStart, wz.sEnd, wz.latCenter, wz.latHalfWidth, wz.peakDepthMm, sd);
        if (wz.hasSecondLobe) {
            evalLobe(wz.sStart2, wz.sEnd2, wz.latCenter2, wz.latHalfWidth2, wz.peakDepthMm2, sd + 91u);
        }
    }

    return out;
}

WaterSample Track::evalWaterAtWorld(const Vec3& worldPos) const {
    if (isFlatStrip_) {
        return evalWaterAt(worldPos.z, -worldPos.x); // RH screen-right = -x
    }
    TrackProjection pr = projectPoint(worldPos);
    if (std::fabs(pr.vertical) > 2.0f) return {};
    return evalWaterAt(pr.s, pr.lateral);
}

void Track::buildWaterLookupRGBA8(int width, int height, std::vector<uint8_t>& outRgba) const {
    outRgba.assign(static_cast<size_t>(width) * static_cast<size_t>(height) * 4, 0u);
    for (int y = 0; y < height; ++y) {
        float latNorm = (static_cast<float>(y) + 0.5f) / static_cast<float>(height) * 2.0f - 1.0f; // -1..+1
        for (int x = 0; x < width; ++x) {
            float s = (static_cast<float>(x) + 0.5f) / static_cast<float>(width) * totalLength_;
            TrackSample ts = sampleAtS(s);
            WaterSample ws = evalWaterAt(s, latNorm * ts.halfWidth);
            uint8_t r = static_cast<uint8_t>(clampf(ws.depthMm / 12.0f, 0.0f, 1.0f) * 255.0f + 0.5f);
            uint8_t g = static_cast<uint8_t>(clampf(ws.dampMask, 0.0f, 1.0f) * 255.0f + 0.5f);
            size_t o = (static_cast<size_t>(y) * static_cast<size_t>(width) + static_cast<size_t>(x)) * 4;
            outRgba[o + 0] = r;
            outRgba[o + 1] = g;
            outRgba[o + 2] = 0;
            outRgba[o + 3] = 255;
        }
    }
}

bool Track::isInsideGallery(float s) const {
    if (isFlatStrip_) return false;
    float sw = wrapS(s);
    return sw >= galleryStartS_ && sw <= galleryEndS_;
}

float Track::getGalleryFactor(const Vec3& pos) const {
    if (isFlatStrip_) return 0.0f;
    TrackProjection pr = projectPoint(pos);
    return pr.sample.galleryBlend;
}

void Track::buildCheckpoints() {
    checkpoints_.clear();
    const int numGates = 24;
    checkpoints_.reserve(numGates);
    for (int i = 0; i < numGates; ++i) {
        float s = (static_cast<float>(i) / static_cast<float>(numGates)) * totalLength_;
        TrackSample ts = sampleAtS(s);
        CheckpointGate g;
        g.index = i;
        g.s = s;
        g.center = ts.pos;
        g.right = ts.right;
        g.up = ts.up;
        g.forward = ts.tangent;
        g.halfWidth = ts.halfWidth + 5.5f;
        g.minUp = -2.5f;
        g.maxUp = 9.0f;
        checkpoints_.push_back(g);
    }
}

void Track::buildCollisionGeometry() {
    collisionTris_.clear();
    barriers_.clear();

    const int n = static_cast<int>(samples_.size());
    constexpr int COLS = 11;

    auto evalStationPts = [&](const TrackSample& s, std::array<Vec3, COLS>& pts) {
        float W = s.halfWidth;
        float offsets[COLS] = {
            -W - 6.5f, -W - 2.35f, -W - 0.85f, -W, -0.5f * W,
            0.0f,
            0.5f * W, W, W + 0.85f, W + 2.35f, W + 6.5f
        };
        float heights[COLS] = {
            -0.28f, -0.06f, 0.03f, 0.0f, 0.03f,
            0.045f,
            0.03f, 0.0f, 0.03f, -0.06f, -0.28f
        };
        if (!s.leftCurb) heights[2] = -0.02f;
        if (!s.rightCurb) heights[8] = -0.02f;

        for (int c = 0; c < COLS; ++c) {
            pts[static_cast<size_t>(c)] = s.pos + s.right * offsets[c] + s.up * heights[c];
        }
    };

    auto stripSurface = [&](const TrackSample& s, int colIdx) -> SurfaceType {
        if (colIdx == 0) return SurfaceType::Grass;
        if (colIdx == 1) return SurfaceType::Gravel;
        if (colIdx == 2) return s.leftCurb ? SurfaceType::Curb : SurfaceType::Gravel;
        if (colIdx >= 3 && colIdx <= 6) {
            float latNorm = (static_cast<float>(colIdx) - 4.5f) * 0.5f;
            WaterSample ws = evalWaterAt(s.s, latNorm * s.halfWidth);
            return (ws.depthMm > 0.35f || ws.dampMask > 0.35f) ? SurfaceType::WetAsphalt : SurfaceType::DryAsphalt;
        }
        if (colIdx == 7) return s.rightCurb ? SurfaceType::Curb : SurfaceType::Gravel;
        if (colIdx == 8) return SurfaceType::Gravel;
        return SurfaceType::Grass;
    };

    collisionTris_.reserve(static_cast<size_t>(n) * 20);
    barriers_.reserve(static_cast<size_t>(n) * 2);

    std::array<Vec3, COLS> pA, pB;
    for (int i = 0; i < n; ++i) {
        const TrackSample& sA = samples_[static_cast<size_t>(i)];
        const TrackSample& sB = samples_[static_cast<size_t>((i + 1) % n)];
        evalStationPts(sA, pA);
        evalStationPts(sB, pB);

        for (int c = 0; c < COLS - 1; ++c) {
            SurfaceType surf = stripSurface(sA, c);
            const Vec3& a = pA[static_cast<size_t>(c)];
            const Vec3& b = pA[static_cast<size_t>(c + 1)];
            const Vec3& cPt = pB[static_cast<size_t>(c + 1)];
            const Vec3& d = pB[static_cast<size_t>(c)];

            Vec3 n1 = normalize(cross(cPt - a, b - a));
            if (n1.y < 0.0f) n1 = -n1;
            collisionTris_.push_back({a, cPt, b, n1, surf});

            Vec3 n2 = normalize(cross(d - a, cPt - a));
            if (n2.y < 0.0f) n2 = -n2;
            collisionTris_.push_back({a, d, cPt, n2, surf});
        }

        float leftOff  = sA.isGallery ? -(sA.halfWidth + 1.45f) : -(sA.halfWidth + 2.25f);
        float leftOffB = sB.isGallery ? -(sB.halfWidth + 1.45f) : -(sB.halfWidth + 2.25f);
        float rightOff  = sA.isGallery ? (sA.halfWidth + 1.45f) : (sA.halfWidth + 2.25f);
        float rightOffB = sB.isGallery ? (sB.halfWidth + 1.45f) : (sB.halfWidth + 2.25f);

        {
            BarrierSegment seg;
            seg.a = sA.pos + sA.right * leftOff;
            seg.b = sB.pos + sB.right * leftOffB;
            Vec3 edge = seg.b - seg.a;
            seg.normal = normalizeSafe(cross(Vec3(0.0f, 1.0f, 0.0f), edge), sA.right);
            if (dot(seg.normal, sA.right) < 0.0f) seg.normal = -seg.normal;
            seg.height = sA.isGallery ? 5.2f : 1.35f;
            seg.isWall = sA.isGallery;
            seg.bounds.expand(seg.a - Vec3(0, 0.5f, 0));
            seg.bounds.expand(seg.b - Vec3(0, 0.5f, 0));
            seg.bounds.expand(seg.a + Vec3(0, seg.height, 0));
            seg.bounds.expand(seg.b + Vec3(0, seg.height, 0));
            barriers_.push_back(seg);
        }
        {
            BarrierSegment seg;
            seg.a = sA.pos + sA.right * rightOff;
            seg.b = sB.pos + sB.right * rightOffB;
            Vec3 edge = seg.b - seg.a;
            seg.normal = normalizeSafe(cross(edge, Vec3(0.0f, 1.0f, 0.0f)), -sA.right);
            if (dot(seg.normal, -sA.right) < 0.0f) seg.normal = -seg.normal;
            seg.height = sA.isGallery ? 5.2f : 1.35f;
            seg.isWall = sA.isGallery;
            seg.bounds.expand(seg.a - Vec3(0, 0.5f, 0));
            seg.bounds.expand(seg.b - Vec3(0, 0.5f, 0));
            seg.bounds.expand(seg.a + Vec3(0, seg.height, 0));
            seg.bounds.expand(seg.b + Vec3(0, seg.height, 0));
            barriers_.push_back(seg);
        }
    }
}

void Track::buildSpatialGrids() {
    AABB worldBox;
    for (const auto& s : samples_) {
        worldBox.expand(s.pos - Vec3(20.0f, 10.0f, 20.0f));
        worldBox.expand(s.pos + Vec3(20.0f, 20.0f, 20.0f));
    }
    for (const auto& t : collisionTris_) {
        worldBox.expand(t.v0);
        worldBox.expand(t.v1);
        worldBox.expand(t.v2);
    }

    triGrid_.init(worldBox.minP.x, worldBox.minP.z, worldBox.maxP.x, worldBox.maxP.z, 10.0f);
    for (int i = 0; i < static_cast<int>(collisionTris_.size()); ++i) {
        const auto& t = collisionTris_[static_cast<size_t>(i)];
        AABB b;
        b.expand(t.v0); b.expand(t.v1); b.expand(t.v2);
        triGrid_.insert(b, i);
    }

    barrierGrid_.init(worldBox.minP.x, worldBox.minP.z, worldBox.maxP.x, worldBox.maxP.z, 12.0f);
    for (int i = 0; i < static_cast<int>(barriers_.size()); ++i) {
        barrierGrid_.insert(barriers_[static_cast<size_t>(i)].bounds, i);
    }

    sampleGrid_.init(worldBox.minP.x, worldBox.minP.z, worldBox.maxP.x, worldBox.maxP.z, 24.0f);
    for (int i = 0; i < static_cast<int>(samples_.size()); ++i) {
        const Vec3& p = samples_[static_cast<size_t>(i)].pos;
        AABB b;
        b.expand(p - Vec3(36.0f, 20.0f, 36.0f));
        b.expand(p + Vec3(36.0f, 20.0f, 36.0f));
        sampleGrid_.insert(b, i);
    }
}

void Track::runSelfDiagnostics() {
    diag_ = {};
    diag_.totalLength = totalLength_;
    diag_.collisionTriCount = static_cast<int>(collisionTris_.size());
    diag_.barrierSegCount = static_cast<int>(barriers_.size());
    diag_.wetZoneCount = static_cast<int>(wetZones_.size());
    if (samples_.empty()) return;

    float minY = 1e9f, maxY = -1e9f;
    float minInner = 1e9f;
    for (const auto& s : samples_) {
        minY = std::min(minY, s.pos.y);
        maxY = std::max(maxY, s.pos.y);
        float innerFactor = 1.0f - s.halfWidth * std::fabs(s.curvature);
        minInner = std::min(minInner, innerFactor);
    }
    diag_.minElevation = minY;
    diag_.maxElevation = maxY;
    diag_.elevationSpan = maxY - minY;
    diag_.minInnerEdgeFactor = minInner;

    const TrackSample& first = samples_.front();
    const TrackSample& last = samples_.back();
    float ds = totalLength_ / static_cast<float>(samples_.size());
    Vec3 predictedFirst = last.pos + last.tangent * ds;
    diag_.seamPosError = length(predictedFirst - first.pos);
    diag_.seamTangentDot = dot(last.tangent, first.tangent);
    diag_.seamNormalDot = dot(last.up, first.up);

    const int n = static_cast<int>(samples_.size());
    const int skipSteps = 32;
    float minNonAdj = 1e9f;
    bool selfHit = false;
    for (int i = 0; i < n; i += 2) {
        for (int j = i + skipSteps; j < n; j += 2) {
            int wrapDist = std::min(j - i, n - (j - i));
            if (wrapDist < skipSteps) continue;
            Vec3 d = samples_[static_cast<size_t>(i)].pos - samples_[static_cast<size_t>(j)].pos;
            float distXZ = std::sqrt(d.x * d.x + d.z * d.z);
            float minAllow = samples_[static_cast<size_t>(i)].halfWidth + samples_[static_cast<size_t>(j)].halfWidth + 8.0f;
            if (distXZ < minNonAdj) minNonAdj = distXZ;
            if (distXZ < minAllow && std::fabs(d.y) < 8.0f) selfHit = true;
        }
    }
    diag_.minNonAdjacentDist = minNonAdj;
    diag_.hasSelfIntersection = selfHit;
}

float Track::wrapS(float s) const {
    if (totalLength_ <= 1e-4f) return 0.0f;
    float r = std::fmod(s, totalLength_);
    return r < 0.0f ? r + totalLength_ : r;
}

TrackSample Track::sampleAtS(float s) const {
    if (samples_.empty()) return {};
    float sw = wrapS(s);
    float fIdx = (sw / totalLength_) * static_cast<float>(samples_.size());
    int i0 = static_cast<int>(std::floor(fIdx)) % static_cast<int>(samples_.size());
    if (i0 < 0) i0 += static_cast<int>(samples_.size());
    int i1 = (i0 + 1) % static_cast<int>(samples_.size());
    float alpha = fIdx - std::floor(fIdx);

    const TrackSample& a = samples_[static_cast<size_t>(i0)];
    const TrackSample& b = samples_[static_cast<size_t>(i1)];

    TrackSample out;
    out.s = sw;
    out.pos = lerp(a.pos, b.pos, alpha);
    out.tangent = normalize(lerp(a.tangent, b.tangent, alpha));
    out.right = normalize(lerp(a.right, b.right, alpha));
    out.up = normalize(cross(out.right, out.tangent));
    out.halfWidth = lerpf(a.halfWidth, b.halfWidth, alpha);
    out.bankingRad = lerpf(a.bankingRad, b.bankingRad, alpha);
    out.curvature = lerpf(a.curvature, b.curvature, alpha);
    out.slope = lerpf(a.slope, b.slope, alpha);
    out.galleryBlend = lerpf(a.galleryBlend, b.galleryBlend, alpha);
    out.isGallery = out.galleryBlend > 0.5f;
    out.wetness = lerpf(a.wetness, b.wetness, alpha);
    out.leftCurb = alpha < 0.5f ? a.leftCurb : b.leftCurb;
    out.rightCurb = alpha < 0.5f ? a.rightCurb : b.rightCurb;
    out.raceLineOffset = lerpf(a.raceLineOffset, b.raceLineOffset, alpha);
    return out;
}

TrackProjection Track::projectPoint(const Vec3& p) const {
    TrackProjection best;
    if (samples_.empty()) return best;

    int bestIdx = -1;
    float bestD2 = 1e30f;

    int cx = static_cast<int>(std::floor((p.x - sampleGrid_.minX) / sampleGrid_.cellSize));
    int cz = static_cast<int>(std::floor((p.z - sampleGrid_.minZ) / sampleGrid_.cellSize));
    if (cx >= 0 && cx < sampleGrid_.cols && cz >= 0 && cz < sampleGrid_.rows) {
        const auto& bucket = sampleGrid_.cells[static_cast<size_t>(cz) * static_cast<size_t>(sampleGrid_.cols) + static_cast<size_t>(cx)];
        for (int idx : bucket) {
            Vec3 d = p - samples_[static_cast<size_t>(idx)].pos;
            float d2 = d.x * d.x + d.z * d.z + d.y * d.y * 0.25f;
            if (d2 < bestD2) {
                bestD2 = d2;
                bestIdx = idx;
            }
        }
    }

    if (bestIdx < 0) {
        for (int i = 0; i < static_cast<int>(samples_.size()); ++i) {
            Vec3 d = p - samples_[static_cast<size_t>(i)].pos;
            float d2 = d.x * d.x + d.z * d.z + d.y * d.y * 0.25f;
            if (d2 < bestD2) {
                bestD2 = d2;
                bestIdx = i;
            }
        }
    }

    const TrackSample& base = samples_[static_cast<size_t>(bestIdx)];
    float along = dot(p - base.pos, base.tangent);
    float refinedS = wrapS(base.s + along);
    TrackSample refined = sampleAtS(refinedS);
    Vec3 rel = p - refined.pos;

    best.sampleIndex = bestIdx;
    best.s = refinedS;
    best.lateral = dot(rel, refined.right);
    best.vertical = dot(rel, refined.up);
    best.distSq = lengthSq(rel);
    best.sample = refined;
    return best;
}

RayHit Track::raycastSurface(const Vec3& origin, const Vec3& dir, float maxDist) const {
    RayHit best;
    best.distance = maxDist;

    Vec3 endPt = origin + dir * maxDist;
    AABB rayBox;
    rayBox.expand(origin);
    rayBox.expand(endPt);

    thread_local std::vector<int> candidates;
    thread_local std::vector<uint32_t> stamps;
    thread_local uint32_t stampCounter = 0;

    if (stamps.size() < collisionTris_.size()) stamps.assign(collisionTris_.size(), 0u);
    ++stampCounter;
    if (stampCounter == 0u) {
        std::fill(stamps.begin(), stamps.end(), 0u);
        stampCounter = 1u;
    }

    triGrid_.query(rayBox, candidates, stamps, stampCounter);

    for (int idx : candidates) {
        const auto& tri = collisionTris_[static_cast<size_t>(idx)];
        float t = 0.0f;
        Vec3 n;
        if (intersectSegmentTriangle(origin, dir, best.distance, tri.v0, tri.v1, tri.v2, t, n)) {
            best.hit = true;
            best.distance = t;
            best.point = origin + dir * t;
            best.normal = tri.normal;
            best.surface = tri.surface;
        }
    }

    if (!best.hit && !isFlatStrip_) {
        float h = evalTerrainHeight(origin.x, origin.z);
        if (origin.y >= h - 1.5f && dir.y < -0.1f) {
            float t = (h - origin.y) / dir.y;
            if (t >= 0.0f && t <= maxDist) {
                float hx = origin.x + dir.x * t;
                float hz = origin.z + dir.z * t;
                float eps = 0.5f;
                float hL = evalTerrainHeight(hx - eps, hz);
                float hR = evalTerrainHeight(hx + eps, hz);
                float hD = evalTerrainHeight(hx, hz - eps);
                float hU = evalTerrainHeight(hx, hz + eps);
                Vec3 n = normalize(Vec3(hL - hR, 2.0f * eps, hD - hU));
                best.hit = true;
                best.distance = t;
                best.point = {hx, evalTerrainHeight(hx, hz), hz};
                best.normal = n;
                best.surface = (n.y < 0.72f) ? SurfaceType::Rock : SurfaceType::Grass;
            }
        }
    }

    // Evaluate continuous shared water-depth field precisely at the exact tire contact point!
    if (best.hit && (best.surface == SurfaceType::DryAsphalt || best.surface == SurfaceType::WetAsphalt)) {
        WaterSample ws = evalWaterAtWorld(best.point);
        best.waterDepthMm = ws.depthMm;
        best.dampMask = ws.dampMask;
        if (ws.depthMm > 0.25f || ws.dampMask > 0.30f) {
            best.surface = SurfaceType::WetAsphalt;
        } else {
            best.surface = SurfaceType::DryAsphalt;
        }
    }

    return best;
}

bool Track::raycastObstacle(const Vec3& origin, const Vec3& dir, float maxDist, float& outDist) const {
    bool hitAny = false;
    outDist = maxDist;

    Vec3 endPt = origin + dir * maxDist;
    AABB rayBox;
    rayBox.expand(origin);
    rayBox.expand(endPt);

    thread_local std::vector<int> candidates;
    thread_local std::vector<uint32_t> stamps;
    thread_local uint32_t stampCounter = 0;

    if (stamps.size() < barriers_.size()) stamps.assign(barriers_.size(), 0u);
    ++stampCounter;
    if (stampCounter == 0u) {
        std::fill(stamps.begin(), stamps.end(), 0u);
        stampCounter = 1u;
    }

    barrierGrid_.query(rayBox, candidates, stamps, stampCounter);
    for (int idx : candidates) {
        const auto& b = barriers_[static_cast<size_t>(idx)];
        Vec3 v0 = b.a;
        Vec3 v1 = b.b;
        Vec3 v2 = b.b + Vec3(0.0f, b.height, 0.0f);
        Vec3 v3 = b.a + Vec3(0.0f, b.height, 0.0f);
        float t = 0.0f;
        Vec3 n;
        if (intersectSegmentTriangle(origin, dir, outDist, v0, v1, v2, t, n)) {
            outDist = t;
            hitAny = true;
        }
        if (intersectSegmentTriangle(origin, dir, outDist, v0, v2, v3, t, n)) {
            outDist = t;
            hitAny = true;
        }
    }

    if (!isFlatStrip_) {
        for (int step = 1; step <= 8; ++step) {
            float t = maxDist * (static_cast<float>(step) / 8.0f);
            if (t >= outDist) break;
            Vec3 p = origin + dir * t;
            float th = evalTerrainHeight(p.x, p.z) + 0.35f;
            if (p.y < th) {
                outDist = std::max(0.5f, t - 0.5f);
                hitAny = true;
                break;
            }
        }
    }

    return hitAny;
}

void Track::queryBarriers(const AABB& box, std::vector<int>& outIndices) const {
    thread_local std::vector<uint32_t> stamps;
    thread_local uint32_t stampCounter = 0;
    if (stamps.size() < barriers_.size()) stamps.assign(barriers_.size(), 0u);
    ++stampCounter;
    if (stampCounter == 0u) {
        std::fill(stamps.begin(), stamps.end(), 0u);
        stampCounter = 1u;
    }
    barrierGrid_.query(box, outIndices, stamps, stampCounter);
}

float Track::baseMountainHeight(float x, float z) const {
    float seaDropNorth = smoothstep(415.0f, 590.0f, z);
    float seaDropEast  = smoothstep(430.0f, 595.0f, x);
    float seaDropSouth = smoothstep(-415.0f, -525.0f, z) * smoothstep(-210.0f, -20.0f, x);
    float seaMask = saturate(std::max({seaDropNorth, seaDropEast, seaDropSouth}));

    float westPeaks   = smoothstep(-245.0f, -640.0f, x) * 115.0f;
    float southRidge  = smoothstep(-150.0f, -520.0f, z) * smoothstep(20.0f, -340.0f, x) * 42.0f;
    float centralHill = std::exp(-((x - 165.0f) * (x - 165.0f) + (z - 125.0f) * (z - 125.0f)) / 68000.0f) * 34.0f;
    float galleryBack = std::exp(-((x - 275.0f) * (x - 275.0f) + (z + 85.0f) * (z + 85.0f)) / 18000.0f) * 32.0f;

    float fbmLow  = noise::fbm2D(x * 0.0032f + 11.3f, z * 0.0032f - 4.7f, 4, 2026u);
    float fbmHigh = noise::fbm2D(x * 0.012f - 7.1f,   z * 0.012f + 3.2f,  3, 8821u);
    float ridge   = 1.0f - std::fabs(2.0f * fbmLow - 1.0f);

    float landH = 22.0f + westPeaks + southRidge + centralHill + galleryBack
                + (fbmLow - 0.45f) * 24.0f + ridge * 14.0f + (fbmHigh - 0.5f) * 4.5f;

    float startVista = std::exp(-((x - 25.0f) * (x - 25.0f)) / 42000.0f) * smoothstep(80.0f, 460.0f, z);
    landH = lerpf(landH, 10.0f, startVista * 0.78f);

    return lerpf(landH, -16.0f, seaMask);
}

float Track::evalTerrainHeight(float x, float z, float* outRoadBlend, float* outCliffFactor) const {
    if (isFlatStrip_) {
        if (outRoadBlend) *outRoadBlend = 1.0f;
        if (outCliffFactor) *outCliffFactor = 0.0f;
        return 0.0f;
    }

    float baseH = baseMountainHeight(x, z);
    float roadBlend = 0.0f;
    float cliffFactor = 0.0f;

    int cx = static_cast<int>(std::floor((x - sampleGrid_.minX) / sampleGrid_.cellSize));
    int cz = static_cast<int>(std::floor((z - sampleGrid_.minZ) / sampleGrid_.cellSize));

    float bestDistSq = 1e30f;
    int bestIdx = -1;

    if (cx >= 0 && cx < sampleGrid_.cols && cz >= 0 && cz < sampleGrid_.rows) {
        for (int dz = -1; dz <= 1; ++dz) {
            int rz = cz + dz;
            if (rz < 0 || rz >= sampleGrid_.rows) continue;
            for (int dx = -1; dx <= 1; ++dx) {
                int rx = cx + dx;
                if (rx < 0 || rx >= sampleGrid_.cols) continue;
                const auto& bucket = sampleGrid_.cells[static_cast<size_t>(rz) * static_cast<size_t>(sampleGrid_.cols) + static_cast<size_t>(rx)];
                for (int idx : bucket) {
                    const Vec3& sp = samples_[static_cast<size_t>(idx)].pos;
                    float ddx = x - sp.x;
                    float ddz = z - sp.z;
                    float d2 = ddx * ddx + ddz * ddz;
                    if (d2 < bestDistSq) {
                        bestDistSq = d2;
                        bestIdx = idx;
                    }
                }
            }
        }
    }

    float h = baseH;
    if (bestIdx >= 0 && bestDistSq < 72.0f * 72.0f) {
        const TrackSample& s = samples_[static_cast<size_t>(bestIdx)];
        Vec3 rel(x - s.pos.x, 0.0f, z - s.pos.z);
        float lat = dot(rel, Vec3(s.right.x, 0.0f, s.right.z));
        float absLat = std::fabs(lat);
        float corridor = s.halfWidth + 7.5f;

        float roadY = s.pos.y + clampf(lat, -s.halfWidth - 2.5f, s.halfWidth + 2.5f) * s.right.y;

        if (absLat <= corridor) {
            h = roadY - 0.45f;
            roadBlend = 1.0f;
        } else {
            float edgeDist = absLat - corridor;
            float targetH = baseH;

            if (s.galleryBlend > 0.05f) {
                if (lat < 0.0f) {
                    float cliffRise = smoothstep(2.0f, 22.0f, edgeDist) * 20.0f * s.galleryBlend;
                    targetH = std::max(targetH, roadY + 7.2f + cliffRise);
                    cliffFactor = std::max(cliffFactor, s.galleryBlend * smoothstep(0.0f, 12.0f, edgeDist));
                } else {
                    float seaDrop = smoothstep(0.0f, 22.0f, edgeDist) * 26.0f * s.galleryBlend;
                    targetH = std::min(targetH, roadY - 2.5f - seaDrop);
                }
            }

            float blendT = smoothstep(0.0f, 48.0f, edgeDist);
            h = lerpf(roadY - 0.45f, targetH, blendT);
            if (targetH > roadY + 3.5f) {
                cliffFactor = std::max(cliffFactor, smoothstep(0.15f, 0.65f, blendT) * (1.0f - smoothstep(0.75f, 1.0f, blendT)) *
                                       saturate((targetH - roadY) / 22.0f));
            }
            roadBlend = 1.0f - smoothstep(0.0f, 12.0f, edgeDist);
        }
    }

    if (outRoadBlend) *outRoadBlend = roadBlend;
    if (outCliffFactor) *outCliffFactor = cliffFactor;
    return h;
}

} // namespace sc
