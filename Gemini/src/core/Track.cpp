#include "core/Track.h"
#include <cmath>
#include <algorithm>

namespace cv {

namespace {

TrackControlPoint evalPeriodicCubicBSpline(const std::vector<TrackControlPoint>& pts, float u) {
    const int n = static_cast<int>(pts.size());
    float uf = wrapPeriodic(u, static_cast<float>(n));
    int i1 = static_cast<int>(std::floor(uf)) % n;
    float t = uf - std::floor(uf);

    int i0 = (i1 - 1 + n) % n;
    int i2 = (i1 + 1) % n;
    int i3 = (i1 + 2) % n;

    float t2 = t * t;
    float t3 = t2 * t;

    float b0 = (1.0f - 3.0f * t + 3.0f * t2 - t3) * (1.0f / 6.0f);
    float b1 = (4.0f - 6.0f * t2 + 3.0f * t3) * (1.0f / 6.0f);
    float b2 = (1.0f + 3.0f * t + 3.0f * t2 - 3.0f * t3) * (1.0f / 6.0f);
    float b3 = t3 * (1.0f / 6.0f);

    TrackControlPoint out{};
    out.pos        = pts[i0].pos * b0 + pts[i1].pos * b1 + pts[i2].pos * b2 + pts[i3].pos * b3;
    out.bankDeg    = pts[i0].bankDeg * b0 + pts[i1].bankDeg * b1 + pts[i2].bankDeg * b2 + pts[i3].bankDeg * b3;
    out.roadWidthM = pts[i0].roadWidthM * b0 + pts[i1].roadWidthM * b1 + pts[i2].roadWidthM * b2 + pts[i3].roadWidthM * b3;
    out.gallery    = pts[i0].gallery * b0 + pts[i1].gallery * b1 + pts[i2].gallery * b2 + pts[i3].gallery * b3;
    return out;
}

Vec3 evalPeriodicCubicBSplineDerivative(const std::vector<TrackControlPoint>& pts, float u) {
    const int n = static_cast<int>(pts.size());
    float uf = wrapPeriodic(u, static_cast<float>(n));
    int i1 = static_cast<int>(std::floor(uf)) % n;
    float t = uf - std::floor(uf);

    int i0 = (i1 - 1 + n) % n;
    int i2 = (i1 + 1) % n;
    int i3 = (i1 + 2) % n;

    float t2 = t * t;
    float db0 = (-3.0f + 6.0f * t - 3.0f * t2) * (1.0f / 6.0f);
    float db1 = (-12.0f * t + 9.0f * t2) * (1.0f / 6.0f);
    float db2 = ( 3.0f + 6.0f * t - 9.0f * t2) * (1.0f / 6.0f);
    float db3 = ( 3.0f * t2) * (1.0f / 6.0f);

    return pts[i0].pos * db0 + pts[i1].pos * db1 + pts[i2].pos * db2 + pts[i3].pos * db3;
}

void appendBoardDigit(MeshData& mesh, int digit, const Vec3& center, const Vec3& right, const Vec3& up, const Vec3& normal, float w, float h) {
    static constexpr uint8_t kSegMask[10] = {
        0b1110111, 0b0100100, 0b1011101, 0b1101101, 0b0101110,
        0b1101011, 0b1111011, 0b0100101, 0b1111111, 0b1101111
    };
    if (digit < 0 || digit > 9) return;
    uint8_t mask = kSegMask[digit];
    float t = w * 0.14f;
    Vec4 white{0.97f, 0.97f, 0.98f, 0.0f};
    auto seg = [&](float cx, float cy, float hx, float hy) {
        Vec3 p = center + right * cx + up * cy + normal * 0.025f;
        appendBox(mesh, p, right, up, normal, Vec3(hx, hy, 0.015f), white, MaterialId::SignageReflective, 1.0f);
    };
    if (mask & (1 << 0)) seg(0.0f,       h * 0.44f, w * 0.44f, t);
    if (mask & (1 << 1)) seg(-w * 0.36f, h * 0.22f, t, h * 0.23f);
    if (mask & (1 << 2)) seg( w * 0.36f, h * 0.22f, t, h * 0.23f);
    if (mask & (1 << 3)) seg(0.0f,       0.0f,      w * 0.40f, t);
    if (mask & (1 << 4)) seg(-w * 0.36f,-h * 0.22f, t, h * 0.23f);
    if (mask & (1 << 5)) seg( w * 0.36f,-h * 0.22f, t, h * 0.23f);
    if (mask & (1 << 6)) seg(0.0f,      -h * 0.44f, w * 0.44f, t);
}

void appendNumberOnBoard(MeshData& mesh, int number, const Vec3& center, const Vec3& right, const Vec3& up, const Vec3& normal) {
    if (number == 150) {
        appendBoardDigit(mesh, 1, center - right * 0.46f, right, up, normal, 0.36f, 0.72f);
        appendBoardDigit(mesh, 5, center,                 right, up, normal, 0.40f, 0.72f);
        appendBoardDigit(mesh, 0, center + right * 0.48f, right, up, normal, 0.40f, 0.72f);
    } else if (number == 100) {
        appendBoardDigit(mesh, 1, center - right * 0.46f, right, up, normal, 0.36f, 0.72f);
        appendBoardDigit(mesh, 0, center,                 right, up, normal, 0.40f, 0.72f);
        appendBoardDigit(mesh, 0, center + right * 0.48f, right, up, normal, 0.40f, 0.72f);
    } else if (number == 50) {
        appendBoardDigit(mesh, 5, center - right * 0.25f, right, up, normal, 0.42f, 0.72f);
        appendBoardDigit(mesh, 0, center + right * 0.25f, right, up, normal, 0.42f, 0.72f);
    }
}

} // namespace

void Track::initWetZones() {
    // 7 distinct wet zones around the 2,439.2 m circuit with dry stretches between every zone
    // and safe drier bypass corridors around the deepest standing pools (2-11.5 mm):
    wetZones_ = {
        // 1. Shallow coastal mist patch shortly after start arch (right half, left lane dry)
        {"Post-Start Shallow Patch",       84.0f,  154.0f,  2.45f, 2.20f,  3.8f, 1.4f},
        // 2A & 2B. Uneven staggered pair on the fast downhill coastal straight (diagonal dry line between them!)
        {"Straightaway Pool A (Left)",    286.0f,  344.0f, -2.55f, 2.15f,  7.6f, 1.3f},
        {"Straightaway Pool B (Right)",   348.0f,  408.0f,  2.65f, 2.15f,  8.4f, 1.3f},
        // 3. Puddle near fast seafront corner apex (inside drainage gutter; outer-mid line dry)
        {"Seafront Apex Drainage Pool",   558.0f,  638.0f,  2.85f, 2.10f,  9.2f, 1.5f},
        // 4. Shaded rock-cut connected pools in the limestone S-bends
        {"Shaded Cliff-Cut Pools",        960.0f, 1082.0f,  1.80f, 2.75f, 11.2f, 1.8f},
        // 5. Partially wet hairpin braking zone approaching 150/100/50m boards (left outer wet, center-right dry!)
        {"Hairpin Wet Braking Zone",     1302.0f, 1422.0f, -2.65f, 2.25f,  8.8f, 1.5f},
        // 6. Shaded patch along covered gallery inner rock wall & gallery exit
        {"Covered Gallery Wall Seepage", 1908.0f, 2036.0f,  2.35f, 2.45f,  9.5f, 1.7f},
        // 7. Shallow runoff patch on final ridge corner exit onto main straight
        {"Final Corner Exit Patch",      2232.0f, 2314.0f, -2.75f, 2.10f,  4.2f, 1.4f}
    };
}

float Track::evaluateRoadWaterDepthMm(
    float trackS, float lateralOffsetM, const Vec3& worldPos,
    float surfaceNormalY, float* outDampness) const
{
    if (outDampness) *outDampness = 0.0f;
    // Keep standing water strictly off steep slopes, vertical walls, and open air!
    if (surfaceNormalY < 0.945f || totalLengthM_ <= 1.0f) {
        return 0.0f;
    }

    TrackSample smp = sampleAtS(trackS);
    // Keep water inside paved asphalt road margins (drains off outer shoulder edges)
    float edgeFade = 1.0f - smoothstepf(smp.halfWidthM - 0.55f, smp.halfWidthM + 0.15f, std::fabs(lateralOffsetM));
    if (edgeFade <= 0.001f) return 0.0f;

    // Subtle physical road-crown & banking drainage bias: water collects away from the raised crown peak
    // and slightly toward the lower banked side of the camber
    float crownDrain = smoothstepf(0.15f, 1.45f, std::fabs(lateralOffsetM - smp.bankRad * 14.0f));
    float gradeAtten = 1.0f - smoothstepf(0.065f, 0.135f, std::fabs(smp.slope));

    // Deterministic multi-scale depression noise (irregular connected pools, zero rectangular borders!)
    float nMacro = fbm2D(worldPos.x * 0.055f + 13.7f, worldPos.z * 0.055f - 9.1f, 4, 4041u);
    float nMed   = fbm2D(worldPos.x * 0.170f - 4.2f,  worldPos.z * 0.170f + 7.6f, 3, 8191u);
    float basinNoise = clampf(nMacro * 0.70f + nMed * 0.38f, 0.0f, 1.15f);

    float maxDepthMm = 0.0f;
    float maxDamp    = 0.0f;
    float sw = wrapPeriodic(trackS, totalLengthM_);

    for (const auto& wz : wetZones_) {
        if (sw < wz.startS - wz.dampMarginM * 4.0f || sw > wz.endS + wz.dampMarginM * 4.0f) {
            continue;
        }
        float midS = 0.5f * (wz.startS + wz.endS);
        float halfLen = std::max(1.0f, 0.5f * (wz.endS - wz.startS));
        // Irregular warped longitudinal & lateral distance
        float warpS   = (nMacro - 0.5f) * 14.0f;
        float warpLat = (nMed   - 0.5f) * 1.35f;

        float normS   = std::fabs((sw - midS) + warpS) / halfLen;
        float normLat = std::fabs((lateralOffsetM - wz.latCenterM) + warpLat) / std::max(0.5f, wz.latHalfSpanM);

        float radial = std::hypot(normS * 0.92f, normLat);
        float dampEnv = 1.0f - smoothstepf(0.82f, 1.35f, radial);
        if (dampEnv <= 0.001f) continue;

        float damp = dampEnv * smoothstepf(0.24f, 0.58f, basinNoise + 0.25f * dampEnv) * edgeFade;
        maxDamp = std::max(maxDamp, damp);

        float poolEnv = 1.0f - smoothstepf(0.35f, 1.02f, radial);
        if (poolEnv > 0.001f) {
            float depression = smoothstepf(0.36f, 0.86f, basinNoise * (0.68f + 0.52f * poolEnv));
            float depth = wz.peakDepthMm * poolEnv * depression * (0.58f + 0.42f * crownDrain) * gradeAtten * edgeFade;
            // Include shallow 0.4-1.4 mm wet film in damp transition zone around pool
            float film = 0.85f * damp * poolEnv;
            maxDepthMm = std::max(maxDepthMm, std::max(depth, film));
        }
    }

    maxDepthMm = clampf(maxDepthMm, 0.0f, kMaxWaterDepthMm);
    if (maxDepthMm > 0.1f) {
        maxDamp = std::max(maxDamp, smoothstepf(0.05f, 1.2f, maxDepthMm));
    }
    if (outDampness) *outDampness = saturate(maxDamp);
    return maxDepthMm;
}

void Track::buildSplineSamples() {
    initWetZones();

    const float kScaleXZ = 1.07f;
    std::vector<TrackControlPoint> ctrl = {
        {{ 215.0f, 34.2f,  200.0f},  0.0f, 10.8f, 0.0f}, // 0: Start/finish grid
        {{  65.0f, 23.0f,   50.0f},  0.0f, 10.8f, 0.0f}, // 1: Mid downhill straight
        {{ -95.0f, 12.0f, -110.0f},  0.0f, 10.8f, 0.0f}, // 2: End straight near sea
        {{-215.0f,  9.2f, -175.0f},  3.8f, 10.6f, 0.0f}, // 3: Seafront fast arc entry
        {{-355.0f,  8.5f, -155.0f},  4.8f, 10.6f, 0.0f}, // 4: Capo Azzurro apex
        {{-440.0f, 11.2f,  -55.0f},  3.2f, 10.6f, 0.0f}, // 5: Seafront exit
        {{-365.0f, 16.5f,   45.0f}, -3.0f, 10.4f, 0.0f}, // 6: S-bend 1 (left)
        {{-438.0f, 22.0f,  150.0f},  3.5f, 10.4f, 0.0f}, // 7: S-bend 2 (right, shaded cliff cut)
        {{-345.0f, 27.0f,  250.0f}, -2.2f, 10.5f, 0.0f}, // 8: S-bend 3 exit into braking zone
        {{-320.0f, 31.2f,  365.0f},  0.0f, 10.8f, 0.0f}, // 9: Hairpin braking zone (150/100/50m)
        {{-295.0f, 35.0f,  480.0f},  1.5f, 11.2f, 0.0f}, // 10: Hairpin turn-in
        {{-284.0f, 36.2f,  522.0f},  3.5f, 11.6f, 0.0f}, // 11: Hairpin apex-in
        {{-246.0f, 36.8f,  522.0f},  3.5f, 11.6f, 0.0f}, // 12: Hairpin apex-out
        {{-236.0f, 38.0f,  476.0f},  1.5f, 11.2f, 0.0f}, // 13: Hairpin exit
        {{-195.0f, 41.0f,  365.0f}, -3.2f, 10.6f, 0.0f}, // 14: Valley sweep into mountain climb
        {{ -75.0f, 46.8f,  395.0f},  1.5f, 10.4f, 1.0f}, // 15: Gallery entry (covered)
        {{  65.0f, 53.5f,  455.0f},  2.5f, 10.4f, 1.0f}, // 16: Gallery crest (53.5m)
        {{ 200.0f, 52.0f,  432.0f},  2.2f, 10.5f, 0.6f}, // 17: Gallery exit
        {{ 308.0f, 45.0f,  345.0f},  3.8f, 10.6f, 0.0f}, // 18: Ridge descent right sweep
        {{ 275.0f, 39.8f,  260.0f},  1.5f, 10.8f, 0.0f}  // 19: Collinear lead-in onto straight
    };

    for (auto& cp : ctrl) {
        cp.pos.x *= kScaleXZ;
        cp.pos.z *= kScaleXZ;
    }

    const int kFineSteps = 12000;
    const float uMax = static_cast<float>(ctrl.size());
    std::vector<float> fineU(kFineSteps + 1);
    std::vector<float> fineS(kFineSteps + 1);
    fineU[0] = 0.0f;
    fineS[0] = 0.0f;
    Vec3 prevPos = evalPeriodicCubicBSpline(ctrl, 0.0f).pos;

    for (int i = 1; i <= kFineSteps; ++i) {
        float u = (static_cast<float>(i) / static_cast<float>(kFineSteps)) * uMax;
        Vec3 p = evalPeriodicCubicBSpline(ctrl, u).pos;
        fineU[i] = u;
        fineS[i] = fineS[i - 1] + (p - prevPos).length();
        prevPos = p;
    }
    totalLengthM_ = fineS[kFineSteps];

    const int numRings = static_cast<int>(std::round(totalLengthM_ / 2.0f));
    const float ds = totalLengthM_ / static_cast<float>(numRings);
    samples_.resize(numRings);

    minElevationM_ =  1e30f;
    maxElevationM_ = -1e30f;

    int fineCursor = 0;
    for (int i = 0; i < numRings; ++i) {
        float targetS = static_cast<float>(i) * ds;
        while (fineCursor < kFineSteps - 1 && fineS[fineCursor + 1] < targetS) {
            ++fineCursor;
        }
        float segLen = std::max(fineS[fineCursor + 1] - fineS[fineCursor], 1e-6f);
        float alpha = saturate((targetS - fineS[fineCursor]) / segLen);
        float u = lerpf(fineU[fineCursor], fineU[fineCursor + 1], alpha);

        TrackControlPoint eval = evalPeriodicCubicBSpline(ctrl, u);
        Vec3 deriv = evalPeriodicCubicBSplineDerivative(ctrl, u);

        TrackSample& smp = samples_[i];
        smp.s          = targetS;
        smp.center     = eval.pos;
        smp.forward    = deriv.normalized(Vec3(0.0f, 0.0f, -1.0f));
        smp.bankRad    = eval.bankDeg * kDeg2Rad;
        smp.halfWidthM = clampf(eval.roadWidthM * 0.5f, 4.6f, 6.0f);
        smp.gallery    = smoothstepf(0.42f, 0.58f, eval.gallery);
        smp.slope      = smp.forward.y;

        Vec3 horizRight = cross(smp.forward, Vec3(0.0f, 1.0f, 0.0f)).normalized(Vec3(1.0f, 0.0f, 0.0f));
        Vec3 unbankedUp = cross(horizRight, smp.forward).normalized();
        float cb = std::cos(smp.bankRad);
        float sb = std::sin(smp.bankRad);
        smp.right = (horizRight * cb + unbankedUp * sb).normalized();
        smp.up    = cross(smp.right, smp.forward).normalized();

        minElevationM_ = std::min(minElevationM_, smp.center.y);
        maxElevationM_ = std::max(maxElevationM_, smp.center.y);
    }

    float maxCurv = 0.0f;
    int hairpinIdx = 0;
    for (int i = 0; i < numRings; ++i) {
        int iPrev = (i - 1 + numRings) % numRings;
        int iNext = (i + 1) % numRings;
        Vec3 dFwd = samples_[iNext].forward - samples_[iPrev].forward;
        float signedK = dot(dFwd, samples_[i].right) / (2.0f * ds);
        samples_[i].curvature = signedK;

        if (samples_[i].s > totalLengthM_ * 0.45f && samples_[i].s < totalLengthM_ * 0.78f) {
            if (std::fabs(signedK) > maxCurv) {
                maxCurv = std::fabs(signedK);
                hairpinIdx = i;
            }
        }
    }
    hairpinApexS_ = samples_[hairpinIdx].s;

    int bestRun = 0, curRun = 0;
    for (int pass = 0; pass < 2 * numRings; ++pass) {
        int i = pass % numRings;
        if (std::fabs(samples_[i].curvature) < 0.0028f) {
            ++curRun;
            bestRun = std::max(bestRun, std::min(curRun, numRings));
        } else {
            curRun = 0;
        }
    }
    longestStraightM_ = static_cast<float>(bestRun) * ds;

    std::vector<float> rawLine(numRings, 0.0f);
    for (int i = 0; i < numRings; ++i) {
        rawLine[i] = clampf(samples_[i].curvature * 22.0f, -0.72f, 0.72f);
    }
    for (int iter = 0; iter < 12; ++iter) {
        std::vector<float> tmp(numRings);
        for (int i = 0; i < numRings; ++i) {
            tmp[i] = 0.25f * rawLine[(i - 2 + numRings) % numRings]
                   + 0.50f * rawLine[i]
                   + 0.25f * rawLine[(i + 2) % numRings];
        }
        rawLine.swap(tmp);
    }
    for (int i = 0; i < numRings; ++i) {
        samples_[i].racingOffset = rawLine[i];
        float maxDampAtRing = 0.0f;
        for (float latFrac : {-0.65f, -0.32f, 0.0f, 0.32f, 0.65f}) {
            float damp = 0.0f;
            float latM = latFrac * samples_[i].halfWidthM;
            Vec3 wp = samples_[i].center + samples_[i].right * latM;
            evaluateRoadWaterDepthMm(samples_[i].s, latM, wp, samples_[i].up.y, &damp);
            maxDampAtRing = std::max(maxDampAtRing, damp);
        }
        samples_[i].wetness = maxDampAtRing;
    }

    // 150m, 100m, 50m braking distance boards before hairpin entry
    float hairpinEntryS = wrapPeriodic(hairpinApexS_ - 26.0f, totalLengthM_);
    brakingBoards_.clear();
    for (int distM : {150, 100, 50}) {
        float bs = wrapPeriodic(hairpinEntryS - static_cast<float>(distM), totalLengthM_);
        TrackSample bsmp = sampleAtS(bs);
        Vec3 pos = bsmp.center - bsmp.right * (bsmp.halfWidthM + 1.55f);
        brakingBoards_.push_back({distM, bs, pos});
    }

    // Register Planar Reflection planes for every wet zone (for raster fallback mirror camera!)
    wetPatches_.clear();
    for (const auto& wz : wetZones_) {
        float midS = 0.5f * (wz.startS + wz.endS);
        TrackSample ws = sampleAtS(midS);
        Vec3 pCtr = ws.center + ws.right * wz.latCenterM;
        float rad = std::max(28.0f, 0.55f * (wz.endS - wz.startS) + 12.0f);
        wetPatches_.push_back({pCtr, ws.up, rad});
    }

    // Start arch & covered gallery luminaires
    trackLights_.clear();
    {
        TrackSample as = sampleAtS(14.0f);
        trackLights_.push_back({as.center + as.up * 5.6f - as.right * 2.5f, 24.0f, Vec3(1.0f, 0.95f, 0.86f), 4.5f});
        trackLights_.push_back({as.center + as.up * 5.6f + as.right * 2.5f, 24.0f, Vec3(1.0f, 0.95f, 0.86f), 4.5f});
    }
    for (int i = 0; i < numRings; i += 8) {
        if (samples_[i].gallery > 0.5f) {
            const auto& gs = samples_[i];
            trackLights_.push_back({
                gs.center + gs.up * 4.55f + gs.right * (gs.halfWidthM * 0.25f),
                24.0f,
                Vec3(1.0f, 0.72f, 0.34f),
                3.8f
            });
        }
    }
}

TrackSample Track::sampleAtS(float s) const {
    if (samples_.empty()) return TrackSample{};
    const int n = static_cast<int>(samples_.size());
    float sw = wrapPeriodic(s, totalLengthM_);
    float ds = totalLengthM_ / static_cast<float>(n);
    float fIdx = sw / ds;
    int i0 = static_cast<int>(std::floor(fIdx)) % n;
    int i1 = (i0 + 1) % n;
    float t = fIdx - std::floor(fIdx);

    const TrackSample& a = samples_[i0];
    const TrackSample& b = samples_[i1];
    TrackSample out;
    out.s            = sw;
    out.center       = lerp(a.center, b.center, t);
    out.forward      = lerp(a.forward, b.forward, t).normalized(a.forward);
    out.right        = lerp(a.right, b.right, t).normalized(a.right);
    out.up           = cross(out.right, out.forward).normalized(a.up);
    out.bankRad      = lerpf(a.bankRad, b.bankRad, t);
    out.halfWidthM   = lerpf(a.halfWidthM, b.halfWidthM, t);
    out.curvature    = lerpf(a.curvature, b.curvature, t);
    out.slope        = lerpf(a.slope, b.slope, t);
    out.gallery      = lerpf(a.gallery, b.gallery, t);
    out.wetness      = lerpf(a.wetness, b.wetness, t);
    out.racingOffset = lerpf(a.racingOffset, b.racingOffset, t);
    return out;
}

float Track::findNearestTrackS(const Vec3& worldPos, float* outLateralOffset, float* outHeightDiff) const {
    if (samples_.empty()) return 0.0f;
    const int n = static_cast<int>(samples_.size());

    int bestIdx = 0;
    float bestDistSq = 1e30f;
    for (int i = 0; i < n; i += 8) {
        Vec3 d = worldPos - samples_[i].center;
        float dSq = d.x * d.x + d.z * d.z + 2.5f * d.y * d.y;
        if (dSq < bestDistSq) {
            bestDistSq = dSq;
            bestIdx = i;
        }
    }
    for (int offset = -10; offset <= 10; ++offset) {
        int idx = (bestIdx + offset + n) % n;
        Vec3 d = worldPos - samples_[idx].center;
        float dSq = d.x * d.x + d.z * d.z + 2.5f * d.y * d.y;
        if (dSq < bestDistSq) {
            bestDistSq = dSq;
            bestIdx = idx;
        }
    }

    int iPrev = (bestIdx - 1 + n) % n;
    int iNext = (bestIdx + 1) % n;
    float tSeg = 0.0f;
    Vec3 pA = closestPointOnSegment(samples_[iPrev].center, samples_[bestIdx].center, worldPos, &tSeg);
    float tSegB = 0.0f;
    Vec3 pB = closestPointOnSegment(samples_[bestIdx].center, samples_[iNext].center, worldPos, &tSegB);

    float ds = totalLengthM_ / static_cast<float>(n);
    float sFound = 0.0f;
    if ((worldPos - pA).lengthSq() < (worldPos - pB).lengthSq()) {
        sFound = wrapPeriodic(samples_[iPrev].s + tSeg * ds, totalLengthM_);
    } else {
        sFound = wrapPeriodic(samples_[bestIdx].s + tSegB * ds, totalLengthM_);
    }

    if (outLateralOffset || outHeightDiff) {
        TrackSample smp = sampleAtS(sFound);
        Vec3 rel = worldPos - smp.center;
        if (outLateralOffset) *outLateralOffset = dot(rel, smp.right);
        if (outHeightDiff)    *outHeightDiff    = dot(rel, smp.up);
    }
    return sFound;
}

void Track::getStartPose(Vec3& outPos, Quat& outRot) const {
    getGridSlotPose(0, 1, outPos, outRot);
}

void Track::getGridSlotPose(int gridIndex, int totalCars, Vec3& outPos, Quat& outRot) const {
    if (totalCars <= 1) {
        TrackSample gs = sampleAtS(totalLengthM_ - 6.0f);
        outPos = gs.center + gs.right * 1.6f + gs.up * 0.50f;
        outRot = Quat::fromBasis(gs.right, gs.up, -gs.forward);
        return;
    }

    // Staggered two-column starting grid behind s = 0:
    // P1 (idx 0, Yellow): s = L - 6.5m,  left  (-2.15m)
    // P2 (idx 1, Green) : s = L - 14.7m, right (+2.15m)  [8.2m > 4.66m car length + 2.0m!]
    // P3 (idx 2, Blue)  : s = L - 22.9m, left  (-2.15m)
    // P4 (idx 3, Player): s = L - 31.1m, right (+2.15m)  [4.30m lateral separation > 1.98m width + mirror clearance!]
    int clampedSlot = std::clamp(gridIndex, 0, 7);
    float backDist = 6.5f + static_cast<float>(clampedSlot) * 8.2f;
    float latOffset = ((clampedSlot % 2) == 0) ? -2.15f : 2.15f;

    TrackSample gs = sampleAtS(totalLengthM_ - backDist);
    outPos = gs.center + gs.right * latOffset + gs.up * 0.50f;
    outRot = Quat::fromBasis(gs.right, gs.up, -gs.forward);
}

int Track::gridCoordX(float x) const {
    int cx = static_cast<int>(std::floor((x - gridMinX_) / gridCellSize_));
    return std::clamp(cx, 0, gridCols_ - 1);
}

int Track::gridCoordZ(float z) const {
    int cz = static_cast<int>(std::floor((z - gridMinZ_) / gridCellSize_));
    return std::clamp(cz, 0, gridRows_ - 1);
}

void Track::addTriToGrid(uint32_t triIdx) {
    const AABB& b = tris_[triIdx].bounds;
    int x0 = gridCoordX(b.min.x), x1 = gridCoordX(b.max.x);
    int z0 = gridCoordZ(b.min.z), z1 = gridCoordZ(b.max.z);
    for (int z = z0; z <= z1; ++z) {
        for (int x = x0; x <= x1; ++x) {
            grid_[static_cast<size_t>(z * gridCols_ + x)].triIndices.push_back(triIdx);
        }
    }
}

void Track::addWallToGrid(uint32_t wallIdx) {
    const AABB& b = walls_[wallIdx].bounds;
    int x0 = gridCoordX(b.min.x), x1 = gridCoordX(b.max.x);
    int z0 = gridCoordZ(b.min.z), z1 = gridCoordZ(b.max.z);
    for (int z = z0; z <= z1; ++z) {
        for (int x = x0; x <= x1; ++x) {
            grid_[static_cast<size_t>(z * gridCols_ + x)].wallIndices.push_back(wallIdx);
        }
    }
}

namespace {
// 13 lateral vertices across the corridor (8 fine road strips + 2 curbs + 2 shoulders)
// so water depth & road crown match smoothly between collision and rendering!
struct CrossProfile13 {
    static constexpr int kNumPts    = 13;
    static constexpr int kNumStrips = 12;
    Vec3        pts[kNumPts];
    float       latM[kNumPts];
    SurfaceType stripSurf[kNumStrips];
    bool        hasLeftCurb  = false;
    bool        hasRightCurb = false;
};

CrossProfile13 buildCrossProfile13(const TrackSample& smp) {
    CrossProfile13 cp{};
    const float hw = smp.halfWidthM;
    const float curbW = 1.05f;
    const float shoulderL = (smp.gallery > 0.5f) ? 1.15f : ((smp.curvature > 0.008f) ? 3.2f : 2.2f);
    const float shoulderR = (smp.gallery > 0.5f) ? 1.15f : ((smp.curvature < -0.008f) ? 3.2f : 2.2f);

    cp.hasLeftCurb  = (std::fabs(smp.curvature) > 0.0055f) && (smp.gallery < 0.5f);
    cp.hasRightCurb = (std::fabs(smp.curvature) > 0.0055f) && (smp.gallery < 0.5f);

    const float spanL = hw + curbW + shoulderL;
    const float spanR = hw + curbW + shoulderR;
    const float curbRaiseL = cp.hasLeftCurb  ? 0.044f : -0.015f;
    const float curbRaiseR = cp.hasRightCurb ? 0.044f : -0.015f;
    const float shDrop     = (smp.gallery > 0.5f) ? 0.02f : -0.05f;

    // 0: Left barrier, 1: Left curb outer, 2..10: 9 road points (-1.0 .. +1.0 * hw), 11: Right curb outer, 12: Right barrier
    cp.latM[0]  = -spanL;
    cp.latM[1]  = -(hw + curbW);
    for (int r = 0; r <= 8; ++r) {
        float u = -1.0f + 0.25f * static_cast<float>(r);
        cp.latM[2 + r] = u * hw;
    }
    cp.latM[11] = (hw + curbW);
    cp.latM[12] = spanR;

    for (int k = 0; k < CrossProfile13::kNumPts; ++k) {
        float h = 0.0f;
        if (k == 0 || k == 12) {
            h = shDrop;
        } else if (k == 1) {
            h = curbRaiseL;
        } else if (k == 11) {
            h = curbRaiseR;
        } else {
            float u = cp.latM[k] / hw;
            h = 0.022f * (1.0f - u * u); // Smooth parabolic 2.2 cm drainage crown
        }
        cp.pts[k] = smp.center + smp.right * cp.latM[k] + smp.up * h;
    }

    SurfaceType outL = (smp.curvature > 0.007f)  ? SurfaceType::Gravel : SurfaceType::Grass;
    SurfaceType outR = (smp.curvature < -0.007f) ? SurfaceType::Gravel : SurfaceType::Grass;
    if (smp.gallery > 0.5f) {
        outL = SurfaceType::DryAsphalt;
        outR = SurfaceType::DryAsphalt;
    }

    cp.stripSurf[0]  = outL;
    cp.stripSurf[1]  = cp.hasLeftCurb ? SurfaceType::Curb : outL;
    for (int s = 2; s <= 9; ++s) cp.stripSurf[s] = SurfaceType::DryAsphalt;
    cp.stripSurf[10] = cp.hasRightCurb ? SurfaceType::Curb : outR;
    cp.stripSurf[11] = outR;
    return cp;
}
} // namespace

void Track::buildCollisionAndGrid() {
    tris_.clear();
    walls_.clear();

    AABB trackBox;
    for (const auto& s : samples_) {
        trackBox.expand(s.center - Vec3(25.0f, 10.0f, 25.0f));
        trackBox.expand(s.center + Vec3(25.0f, 15.0f, 25.0f));
    }
    gridMinX_ = trackBox.min.x - 20.0f;
    gridMinZ_ = trackBox.min.z - 20.0f;
    gridCellSize_ = 14.0f;
    gridCols_ = std::max(16, static_cast<int>(std::ceil((trackBox.max.x + 20.0f - gridMinX_) / gridCellSize_)));
    gridRows_ = std::max(16, static_cast<int>(std::ceil((trackBox.max.z + 20.0f - gridMinZ_) / gridCellSize_)));
    grid_.assign(static_cast<size_t>(gridCols_ * gridRows_), GridCell{});

    const int n = static_cast<int>(samples_.size());
    std::vector<CrossProfile13> profiles(n);
    for (int i = 0; i < n; ++i) {
        profiles[i] = buildCrossProfile13(samples_[i]);
    }

    tris_.reserve(static_cast<size_t>(n) * 24);
    walls_.reserve(static_cast<size_t>(n) * 2);

    auto pushTri = [&](const Vec3& a, const Vec3& b, const Vec3& c, SurfaceType surf, float sVal, float midLat) {
        Vec3 nrm = cross(b - a, c - a);
        if (nrm.lengthSq() < 1e-10f) return;
        nrm = nrm.normalized();
        if (nrm.y < 0.0f) nrm = -nrm;

        float damp = 0.0f;
        float depthMm = 0.0f;
        if (surf == SurfaceType::DryAsphalt) {
            Vec3 ctr = (a + b + c) * (1.0f / 3.0f);
            depthMm = evaluateRoadWaterDepthMm(sVal, midLat, ctr, nrm.y, &damp);
            if (damp > 0.35f || depthMm > 0.3f) {
                surf = SurfaceType::WetAsphalt;
            }
        }

        CollisionTri ct;
        ct.v0 = a; ct.v1 = b; ct.v2 = c;
        ct.normal       = nrm;
        ct.surface      = surf;
        ct.waterDepthMm = depthMm;
        ct.wetness      = damp;
        ct.trackS       = sVal;
        ct.bounds.expand(a);
        ct.bounds.expand(b);
        ct.bounds.expand(c);
        uint32_t idx = static_cast<uint32_t>(tris_.size());
        tris_.push_back(ct);
        addTriToGrid(idx);
    };

    auto pushWall = [&](const Vec3& p0, const Vec3& p1, const Vec3& inwardNormal, float height, bool isMetal) {
        CollisionWall w;
        w.p0 = p0;
        w.p1 = p1;
        w.normal = inwardNormal.normalized();
        w.bottomY = std::min(p0.y, p1.y) - 0.5f;
        w.topY    = std::max(p0.y, p1.y) + height;
        w.isMetal = isMetal;
        w.bounds.expand(Vec3(p0.x, w.bottomY, p0.z));
        w.bounds.expand(Vec3(p1.x, w.topY,    p1.z));
        w.bounds.min -= Vec3(0.5f, 0.2f, 0.5f);
        w.bounds.max += Vec3(0.5f, 0.2f, 0.5f);
        uint32_t idx = static_cast<uint32_t>(walls_.size());
        walls_.push_back(w);
        addWallToGrid(idx);
    };

    for (int i = 0; i < n; ++i) {
        int j = (i + 1) % n;
        const CrossProfile13& c0 = profiles[i];
        const CrossProfile13& c1 = profiles[j];
        float sVal = samples_[i].s;
        bool inGallery = (samples_[i].gallery > 0.5f || samples_[j].gallery > 0.5f);

        for (int k = 0; k < CrossProfile13::kNumStrips; ++k) {
            float midLat = 0.5f * (c0.latM[k] + c0.latM[k + 1]);
            pushTri(c0.pts[k], c0.pts[k + 1], c1.pts[k + 1], c0.stripSurf[k], sVal, midLat);
            pushTri(c0.pts[k], c1.pts[k + 1], c1.pts[k],     c0.stripSurf[k], sVal, midLat);
        }

        float wallH = inGallery ? 4.8f : 1.35f;
        bool isMetal = !inGallery;
        Vec3 segL = (c1.pts[0] - c0.pts[0]).normalized(samples_[i].forward);
        Vec3 nrmL = cross(samples_[i].up, segL).normalized(samples_[i].right);
        if (dot(nrmL, samples_[i].right) < 0.0f) nrmL = -nrmL;
        pushWall(c0.pts[0], c1.pts[0], nrmL, wallH, isMetal);

        Vec3 segR = (c1.pts[12] - c0.pts[12]).normalized(samples_[i].forward);
        Vec3 nrmR = cross(segR, samples_[i].up).normalized(-samples_[i].right);
        if (dot(nrmR, -samples_[i].right) < 0.0f) nrmR = -nrmR;
        pushWall(c0.pts[12], c1.pts[12], nrmR, wallH, isMetal);
    }
}

void Track::buildCheckpoints() {
    gates_.clear();
    const uint32_t kNumGates = 20;
    for (uint32_t g = 0; g < kNumGates; ++g) {
        float gs = (static_cast<float>(g) / static_cast<float>(kNumGates)) * totalLengthM_;
        TrackSample smp = sampleAtS(gs);

        CheckpointGate gate;
        gate.index       = g;
        gate.trackS      = gs;
        gate.center      = smp.center + smp.up * 1.2f;
        gate.forward     = smp.forward;
        gate.right       = smp.right;
        gate.up          = smp.up;
        gate.halfWidthM  = smp.halfWidthM + 3.6f;
        gate.halfHeightM = 4.6f;
        gate.respawnPos  = smp.center + smp.up * 0.52f;
        gate.respawnRot  = Quat::fromBasis(smp.right, smp.up, -smp.forward);
        gates_.push_back(gate);
    }
}

bool Track::raycastSurface(const Vec3& origin, const Vec3& dir, float maxDist, SurfaceHit& outHit) const {
    outHit = SurfaceHit{};
    if (grid_.empty()) return false;

    Vec3 endPt = origin + dir * maxDist;
    int x0 = gridCoordX(std::min(origin.x, endPt.x) - 0.5f);
    int x1 = gridCoordX(std::max(origin.x, endPt.x) + 0.5f);
    int z0 = gridCoordZ(std::min(origin.z, endPt.z) - 0.5f);
    int z1 = gridCoordZ(std::max(origin.z, endPt.z) + 0.5f);

    float bestT = maxDist + 1.0f;
    for (int z = z0; z <= z1; ++z) {
        for (int x = x0; x <= x1; ++x) {
            const GridCell& cell = grid_[static_cast<size_t>(z * gridCols_ + x)];
            for (uint32_t triIdx : cell.triIndices) {
                const CollisionTri& tri = tris_[triIdx];
                float t = 0.0f, u = 0.0f, v = 0.0f;
                if (intersectRayTriangle(origin, dir, tri.v0, tri.v1, tri.v2, maxDist, t, u, v)) {
                    if (t < bestT) {
                        bestT          = t;
                        outHit.hit     = true;
                        outHit.distance= t;
                        outHit.point   = origin + dir * t;
                        outHit.normal  = tri.normal;
                        outHit.surface = tri.surface;
                        outHit.trackS  = tri.trackS;
                    }
                }
            }
        }
    }

    // Evaluate continuous shared water-depth field at exact tire contact point!
    if (outHit.hit && (outHit.surface == SurfaceType::DryAsphalt || outHit.surface == SurfaceType::WetAsphalt)) {
        TrackSample smp = sampleAtS(outHit.trackS);
        float exactLat = dot(outHit.point - smp.center, smp.right);
        float exactS   = outHit.trackS + dot(outHit.point - smp.center, smp.forward);
        float damp = 0.0f;
        float depthMm = evaluateRoadWaterDepthMm(exactS, exactLat, outHit.point, outHit.normal.y, &damp);
        outHit.waterDepthMm = depthMm;
        outHit.wetness      = damp;
        outHit.surface      = (damp > 0.25f || depthMm > 0.20f) ? SurfaceType::WetAsphalt : SurfaceType::DryAsphalt;
    }
    return outHit.hit;
}

bool Track::raycastObstacle(const Vec3& origin, const Vec3& target, float& outHitFraction) const {
    outHitFraction = 1.0f;
    Vec3 delta = target - origin;
    float dist = delta.length();
    if (dist < 1e-4f || grid_.empty()) return false;
    Vec3 dir = delta / dist;

    bool anyHit = false;
    SurfaceHit sh;
    if (raycastSurface(origin, dir, dist, sh)) {
        outHitFraction = std::min(outHitFraction, sh.distance / dist);
        anyHit = true;
    }

    AABB rayBox;
    rayBox.expand(origin);
    rayBox.expand(target);
    int x0 = gridCoordX(rayBox.min.x);
    int x1 = gridCoordX(rayBox.max.x);
    int z0 = gridCoordZ(rayBox.min.z);
    int z1 = gridCoordZ(rayBox.max.z);

    Vec2 a0(origin.x, origin.z);
    Vec2 a1(target.x, target.z);
    for (int z = z0; z <= z1; ++z) {
        for (int x = x0; x <= x1; ++x) {
            const GridCell& cell = grid_[static_cast<size_t>(z * gridCols_ + x)];
            for (uint32_t wIdx : cell.wallIndices) {
                const CollisionWall& w = walls_[wIdx];
                float ta = 0.0f, tb = 0.0f;
                if (intersectSegments2D(a0, a1, Vec2(w.p0.x, w.p0.z), Vec2(w.p1.x, w.p1.z), ta, tb)) {
                    float hitY = lerpf(origin.y, target.y, ta);
                    if (hitY >= w.bottomY && hitY <= w.topY) {
                        if (ta < outHitFraction) {
                            outHitFraction = ta;
                            anyHit = true;
                        }
                    }
                }
            }
        }
    }

    float sEnd = findNearestTrackS(target);
    TrackSample gs = sampleAtS(sEnd);
    if (gs.gallery > 0.5f) {
        float ceilY = gs.center.y + 4.45f;
        if (target.y > ceilY && target.y > origin.y + 0.05f) {
            float tCeil = saturate((ceilY - origin.y) / (target.y - origin.y));
            if (tCeil < outHitFraction) {
                outHitFraction = tCeil;
                anyHit = true;
            }
        }
    }
    return anyHit;
}

void Track::queryNearbyWalls(const AABB& box, std::vector<const CollisionWall*>& outWalls) const {
    outWalls.clear();
    if (grid_.empty()) return;

    int x0 = gridCoordX(box.min.x);
    int x1 = gridCoordX(box.max.x);
    int z0 = gridCoordZ(box.min.z);
    int z1 = gridCoordZ(box.max.z);

    for (int z = z0; z <= z1; ++z) {
        for (int x = x0; x <= x1; ++x) {
            const GridCell& cell = grid_[static_cast<size_t>(z * gridCols_ + x)];
            for (uint32_t wIdx : cell.wallIndices) {
                const CollisionWall* wPtr = &walls_[wIdx];
                if (std::find(outWalls.begin(), outWalls.end(), wPtr) == outWalls.end()) {
                    outWalls.push_back(wPtr);
                }
            }
        }
    }
}

float Track::evaluateTerrainHeight(float x, float z) const {
    float coastalCoord = (x * 0.42f + z * 0.90f);
    float baseElevation = -6.0f + smoothstepf(-240.0f, 560.0f, coastalCoord) * 78.0f;

    // Terraced limestone strata & rocky coastal ridges for rich hillside relief (fixes smooth tan hillside!)
    float hills  = (fbm2D(x * 0.0032f + 11.3f, z * 0.0032f - 5.7f, 4, 2026u) - 0.42f) * 48.0f;
    float ridges = std::fabs(fbm2D(x * 0.011f + 3.1f, z * 0.011f - 2.4f, 3, 5501u) - 0.5f) * 14.0f;
    float detail = (fbm2D(x * 0.024f, z * 0.024f, 3, 7717u) - 0.5f) * 5.5f;

    float distCenter = std::sqrt(x * x + (z - 180.0f) * (z - 180.0f));
    float farMountainMask = smoothstepf(560.0f, 1650.0f, distCenter) * smoothstepf(-260.0f, 80.0f, coastalCoord);
    float farPeaks = farMountainMask * (85.0f + 165.0f * fbm2D(x * 0.0014f, z * 0.0014f, 5, 9091u));

    float seaBayMask = smoothstepf(-155.0f, -265.0f, coastalCoord);
    float rawH = lerpf(baseElevation + hills + ridges + detail + farPeaks, -14.0f, seaBayMask);

    if (!samples_.empty()) {
        int bestIdx = 0;
        float bestD2 = 1e30f;
        const int n = static_cast<int>(samples_.size());
        for (int i = 0; i < n; i += 4) {
            float dx = x - samples_[i].center.x;
            float dz = z - samples_[i].center.z;
            float d2 = dx * dx + dz * dz;
            if (d2 < bestD2) { bestD2 = d2; bestIdx = i; }
        }
        for (int off = -5; off <= 5; ++off) {
            int idx = (bestIdx + off + n) % n;
            float dx = x - samples_[idx].center.x;
            float dz = z - samples_[idx].center.z;
            float d2 = dx * dx + dz * dz;
            if (d2 < bestD2) { bestD2 = d2; bestIdx = idx; }
        }

        const TrackSample& ns = samples_[bestIdx];
        float dist = std::sqrt(bestD2);
        Vec3 rel(x - ns.center.x, 0.0f, z - ns.center.z);
        float side = dot(rel, ns.right);
        Vec3 outwardDir = (side >= 0.0f) ? ns.right : -ns.right;
        float mountainFacing = dot(outwardDir, Vec3(0.35f, 0.0f, 0.93f));
        if (ns.gallery > 0.3f) {
            mountainFacing = (side > 0.0f) ? 1.15f : -0.95f;
        }

        float shoulderEdge = ns.halfWidthM + 3.4f;
        if (dist < shoulderEdge) {
            return ns.center.y - 3.5f;
        } else if (dist < 68.0f) {
            float t = smoothstepf(shoulderEdge, 68.0f, dist);
            float rockSteps = (mountainFacing > 0.2f) ? (ridges * 0.45f) : 0.0f;
            float cliffSlope = (mountainFacing > 0.1f)
                ? (ns.center.y + (dist - shoulderEdge) * 0.58f * mountainFacing + rockSteps)
                : (ns.center.y - 0.35f - (dist - shoulderEdge) * 0.36f);
            float localTarget = lerpf(cliffSlope, rawH, t);
            return lerpf(ns.center.y - 0.18f, localTarget, smoothstepf(shoulderEdge, shoulderEdge + 5.5f, dist));
        }
    }
    return rawH;
}

void Track::buildFoliagePrototypes() {
    // 0. Organic Multi-Branch Mediterranean Umbrella Pine (Pinus pinea — replaces Round 1 toy cone!)
    {
        MeshData& m0 = foliageLod0_[static_cast<size_t>(FoliageType::UmbrellaPine)];
        MeshData& m1 = foliageLod1_[static_cast<size_t>(FoliageType::UmbrellaPine)];
        m0.clear(); m1.clear();
        Vec4 barkDark{0.34f, 0.22f, 0.15f, 0.0f};
        Vec4 barkWarm{0.46f, 0.30f, 0.20f, 0.0f};
        Vec4 pineDeep{0.11f, 0.25f, 0.11f, 0.0f};
        Vec4 pineSun {0.25f, 0.44f, 0.17f, 0.0f};

        // Curved trunk + 4 spreading structural limbs
        appendCylinder(m0, {0.0f, 0.0f, 0.0f},  {0.15f, 3.2f, 0.05f}, 0.34f, 0.25f, 8, barkDark, MaterialId::TreeBarkWood, false);
        appendCylinder(m0, {0.15f, 3.2f, 0.05f},{0.28f, 5.8f, 0.10f}, 0.25f, 0.17f, 7, barkWarm, MaterialId::TreeBarkWood, false);
        appendCylinder(m0, {0.24f, 5.0f, 0.08f},{-1.95f,7.1f, 0.75f}, 0.15f, 0.06f, 6, barkWarm, MaterialId::TreeBarkWood, false);
        appendCylinder(m0, {0.26f, 5.2f, 0.08f},{ 2.15f,7.3f,-0.65f}, 0.15f, 0.06f, 6, barkWarm, MaterialId::TreeBarkWood, false);
        appendCylinder(m0, {0.26f, 5.3f, 0.08f},{ 0.35f,7.4f, 1.95f}, 0.14f, 0.06f, 6, barkWarm, MaterialId::TreeBarkWood, false);
        appendCylinder(m0, {0.26f, 5.4f, 0.08f},{-0.45f,7.2f,-1.85f}, 0.14f, 0.06f, 6, barkWarm, MaterialId::TreeBarkWood, false);

        // 5 irregular displaced umbrella foliage pads with dappled gaps between sub-crowns!
        appendCanopyCluster(m0, { 0.25f, 8.15f,  0.05f}, {2.85f, 1.15f, 2.70f}, 6, 10, 1101u, pineDeep, pineSun, MaterialId::TreeFoliagePine);
        appendCanopyCluster(m0, {-1.95f, 7.45f,  0.80f}, {2.05f, 0.88f, 1.95f}, 5, 9,  1102u, pineDeep, pineSun, MaterialId::TreeFoliagePine);
        appendCanopyCluster(m0, { 2.15f, 7.60f, -0.65f}, {2.10f, 0.90f, 1.90f}, 5, 9,  1103u, pineDeep, pineSun, MaterialId::TreeFoliagePine);
        appendCanopyCluster(m0, { 0.35f, 7.70f,  1.95f}, {1.95f, 0.85f, 1.85f}, 5, 9,  1104u, pineDeep, pineSun, MaterialId::TreeFoliagePine);
        appendCanopyCluster(m0, {-0.45f, 7.50f, -1.85f}, {1.90f, 0.82f, 1.80f}, 5, 9,  1105u, pineDeep, pineSun, MaterialId::TreeFoliagePine);
        m0.computeTangents();

        // Streamlined LOD1
        appendCylinder(m1, {0, 0, 0}, {0.25f, 6.6f, 0.0f}, 0.32f, 0.16f, 5, barkDark, MaterialId::TreeBarkWood, false);
        appendCanopyCluster(m1, { 0.20f, 7.85f, 0.0f}, {3.55f, 1.35f, 3.45f}, 4, 7, 1106u, pineDeep, pineSun, MaterialId::TreeFoliagePine);
        m1.computeTangents();
    }

    // 1. Multi-Tiered Coastal Maritime Conifer (replaces flat stacked cones!)
    {
        MeshData& m0 = foliageLod0_[static_cast<size_t>(FoliageType::MountainPine)];
        MeshData& m1 = foliageLod1_[static_cast<size_t>(FoliageType::MountainPine)];
        m0.clear(); m1.clear();
        Vec4 barkCol{0.34f, 0.23f, 0.16f, 0.0f};
        Vec4 pineLo {0.09f, 0.23f, 0.12f, 0.0f};
        Vec4 pineHi {0.20f, 0.39f, 0.18f, 0.0f};

        appendCylinder(m0, {0, 0, 0}, {0.05f, 7.6f, 0.0f}, 0.29f, 0.08f, 7, barkCol, MaterialId::TreeBarkWood, false);
        appendCanopyCluster(m0, { 0.12f, 2.8f,  0.08f}, {2.25f, 1.05f, 2.15f}, 5, 9, 2201u, pineLo, pineHi, MaterialId::TreeFoliagePine);
        appendCanopyCluster(m0, {-0.14f, 4.4f, -0.10f}, {1.85f, 1.00f, 1.80f}, 5, 9, 2202u, pineLo, pineHi, MaterialId::TreeFoliagePine);
        appendCanopyCluster(m0, { 0.10f, 5.9f,  0.06f}, {1.42f, 0.95f, 1.38f}, 5, 8, 2203u, pineLo, pineHi, MaterialId::TreeFoliagePine);
        appendCanopyCluster(m0, { 0.02f, 7.4f, -0.04f}, {0.92f, 1.15f, 0.90f}, 5, 8, 2204u, pineLo, pineHi, MaterialId::TreeFoliagePine);
        m0.computeTangents();

        appendCylinder(m1, {0, 0, 0}, {0, 6.8f, 0}, 0.27f, 0.10f, 4, barkCol, MaterialId::TreeBarkWood, false);
        appendCanopyCluster(m1, {0, 3.6f, 0}, {2.10f, 1.65f, 2.10f}, 4, 6, 2205u, pineLo, pineHi, MaterialId::TreeFoliagePine);
        appendCanopyCluster(m1, {0, 6.4f, 0}, {1.25f, 1.75f, 1.25f}, 4, 6, 2206u, pineLo, pineHi, MaterialId::TreeFoliagePine);
        m1.computeTangents();
    }

    // 2. Sculpted Mediterranean Cypress
    {
        MeshData& m0 = foliageLod0_[static_cast<size_t>(FoliageType::Cypress)];
        MeshData& m1 = foliageLod1_[static_cast<size_t>(FoliageType::Cypress)];
        m0.clear(); m1.clear();
        Vec4 barkCol{0.32f, 0.24f, 0.17f, 0.0f};
        Vec4 cypLo  {0.08f, 0.19f, 0.10f, 0.0f};
        Vec4 cypHi  {0.15f, 0.31f, 0.15f, 0.0f};

        appendCylinder(m0, {0, 0, 0}, {0, 2.0f, 0}, 0.22f, 0.16f, 6, barkCol, MaterialId::TreeBarkWood, false);
        appendCanopyCluster(m0, {0.0f,  3.1f, 0.0f}, {0.95f, 2.10f, 0.95f}, 5, 9, 3301u, cypLo, cypHi, MaterialId::TreeFoliagePine);
        appendCanopyCluster(m0, {0.03f, 6.0f, 0.0f}, {0.88f, 2.25f, 0.88f}, 5, 9, 3302u, cypLo, cypHi, MaterialId::TreeFoliagePine);
        appendCanopyCluster(m0, {0.0f,  8.8f, 0.0f}, {0.58f, 1.95f, 0.58f}, 5, 8, 3303u, cypLo, cypHi, MaterialId::TreeFoliagePine);
        m0.computeTangents();

        appendCylinder(m1, {0, 0, 0}, {0, 1.6f, 0}, 0.20f, 0.15f, 4, barkCol, MaterialId::TreeBarkWood, false);
        appendCanopyCluster(m1, {0.0f, 5.8f, 0.0f}, {0.92f, 4.6f, 0.92f}, 5, 6, 3304u, cypLo, cypHi, MaterialId::TreeFoliagePine);
        m1.computeTangents();
    }

    // 3. Coastal Limestone Boulder & Scrub Cluster (breaks up open hillsides!)
    {
        MeshData& m0 = foliageLod0_[static_cast<size_t>(FoliageType::CoastalScrub)];
        MeshData& m1 = foliageLod1_[static_cast<size_t>(FoliageType::CoastalScrub)];
        m0.clear(); m1.clear();
        Vec4 bushLo {0.16f, 0.27f, 0.12f, 0.0f};
        Vec4 bushHi {0.30f, 0.43f, 0.19f, 0.0f};
        Vec4 rockLo {0.58f, 0.54f, 0.48f, 0.0f};
        Vec4 rockHi {0.82f, 0.78f, 0.70f, 0.0f};

        appendCanopyCluster(m0, {-0.35f, 0.55f, 0.10f}, {1.25f, 0.72f, 1.15f}, 4, 8, 4401u, bushLo, bushHi, MaterialId::TreeFoliagePine);
        appendCanopyCluster(m0, { 0.85f, 0.48f, 0.35f}, {1.05f, 0.78f, 0.90f}, 4, 7, 4402u, rockLo, rockHi, MaterialId::CliffLimestone);
        m0.computeTangents();

        appendCanopyCluster(m1, {0.15f, 0.52f, 0.15f}, {1.45f, 0.75f, 1.30f}, 3, 6, 4403u, bushLo, bushHi, MaterialId::TreeFoliagePine);
        m1.computeTangents();
    }
}

void Track::buildVisuals(uint64_t seed) {
    sections_.clear();
    terrainChunks_.clear();
    startArchMesh_.clear();
    seaMesh_.clear();
    for (auto& inst : foliageInstances_) inst.clear();

    buildFoliagePrototypes();

    const int n = static_cast<int>(samples_.size());
    std::vector<CrossProfile13> profiles(n);
    for (int i = 0; i < n; ++i) profiles[i] = buildCrossProfile13(samples_[i]);

    const int kNumSections = 32;
    sections_.resize(kNumSections);

    auto buildRoadRange = [&](MeshData& dst, int ringStart, int ringEnd, int step, bool detailedProps) {
        const float uCoord[13] = {
            -1.80f, -1.18f,
            -1.00f, -0.75f, -0.50f, -0.25f, 0.00f, 0.25f, 0.50f, 0.75f, 1.00f,
             1.18f,  1.80f
        };

        for (int idx = ringStart; idx < ringEnd; idx += step) {
            int i0 = idx % n;
            int i1 = (idx + step) % n;
            if (idx + step > ringEnd && ringEnd < n) i1 = ringEnd % n;

            const TrackSample& s0 = samples_[i0];
            const TrackSample& s1 = samples_[i1];
            const CrossProfile13& c0 = profiles[i0];
            const CrossProfile13& c1 = profiles[i1];

            float v0 = s0.s * 0.18f;
            float v1 = (i1 == 0 ? totalLengthM_ : s1.s) * 0.18f;
            if (v1 < v0) v1 += totalLengthM_ * 0.18f;

            bool inGallery = (s0.gallery > 0.5f || s1.gallery > 0.5f);

            for (int k = 0; k < CrossProfile13::kNumStrips; ++k) {
                bool isPavedRoad = (k >= 2 && k <= 9);
                float d00 = 0.0f, d10 = 0.0f, d11 = 0.0f, d01 = 0.0f;
                float damp00 = 0.0f, damp10 = 0.0f, damp11 = 0.0f, damp01 = 0.0f;

                if (isPavedRoad) {
                    d00 = evaluateRoadWaterDepthMm(s0.s, c0.latM[k],     c0.pts[k],     s0.up.y, &damp00);
                    d10 = evaluateRoadWaterDepthMm(s0.s, c0.latM[k + 1], c0.pts[k + 1], s0.up.y, &damp10);
                    d11 = evaluateRoadWaterDepthMm(s1.s, c1.latM[k + 1], c1.pts[k + 1], s1.up.y, &damp11);
                    d01 = evaluateRoadWaterDepthMm(s1.s, c1.latM[k],     c1.pts[k],     s1.up.y, &damp01);
                }

                MaterialId mat = MaterialId::AsphaltDry;
                if (isPavedRoad) {
                    float maxStripWater = std::max(std::max(d00, d10), std::max(d11, d01));
                    float maxStripDamp  = std::max(std::max(damp00, damp10), std::max(damp11, damp01));
                    mat = (maxStripWater > 0.05f || maxStripDamp > 0.05f) ? MaterialId::AsphaltWet : MaterialId::AsphaltDry;
                } else if (k == 1 && c0.hasLeftCurb) {
                    mat = MaterialId::CurbRibbed;
                } else if (k == 10 && c0.hasRightCurb) {
                    mat = MaterialId::CurbRibbed;
                } else if (c0.stripSurf[k] == SurfaceType::Gravel) {
                    mat = MaterialId::GravelShoulder;
                } else if (inGallery) {
                    mat = MaterialId::ConcreteStruct;
                } else {
                    mat = MaterialId::GrassTerrain;
                }

                auto vertColor = [&](const TrackSample& sm, float uNorm, float waterMm, float dampVal) -> Vec4 {
                    if (isPavedRoad) {
                        float distGroove = std::fabs(uNorm - sm.racingOffset);
                        float rubberDark = 1.0f - 0.18f * std::exp(-distGroove * distGroove * 5.5f);
                        float patchNoise = 0.94f + 0.11f * valueNoise2D(sm.center.x * 0.08f, sm.center.z * 0.08f, 515u);
                        float shade = rubberDark * patchNoise;
                        // Encode normalized water depth (0..1 => 0..12 mm) + damp floor (0.04) in alpha!
                        float packedWater = (waterMm > 0.05f)
                            ? clampf(0.06f + 0.94f * (waterMm / kMaxWaterDepthMm), 0.06f, 1.0f)
                            : (dampVal * 0.055f);
                        return Vec4(shade, shade, shade * 1.01f, packedWater);
                    }
                    if (mat == MaterialId::CurbRibbed) {
                        int block = static_cast<int>(std::floor(sm.s / 1.8f));
                        bool isRed = (block & 1) == 0;
                        return isRed ? Vec4(0.84f, 0.16f, 0.13f, 0.0f) : Vec4(0.92f, 0.91f, 0.88f, 0.0f);
                    }
                    return Vec4(1.0f, 1.0f, 1.0f, 0.0f);
                };

                Vec4 col00 = vertColor(s0, uCoord[k],     d00, damp00);
                Vec4 col10 = vertColor(s0, uCoord[k + 1], d10, damp10);
                Vec4 col11 = vertColor(s1, uCoord[k + 1], d11, damp11);
                Vec4 col01 = vertColor(s1, uCoord[k],     d01, damp01);

                uint32_t base = static_cast<uint32_t>(dst.vertices.size());
                uint32_t mId  = static_cast<uint32_t>(mat);
                Vec3 nA = s0.up;
                Vec3 nB = s1.up;
                Vec4 tA(s0.right, 1.0f);
                Vec4 tB(s1.right, 1.0f);

                dst.vertices.push_back({c0.pts[k],     nA, tA, {uCoord[k],     v0}, col00, mId});
                dst.vertices.push_back({c0.pts[k + 1], nA, tA, {uCoord[k + 1], v0}, col10, mId});
                dst.vertices.push_back({c1.pts[k + 1], nB, tB, {uCoord[k + 1], v1}, col11, mId});
                dst.vertices.push_back({c1.pts[k],     nB, tB, {uCoord[k],     v1}, col01, mId});
                dst.indices.push_back(base + 0); dst.indices.push_back(base + 1); dst.indices.push_back(base + 2);
                dst.indices.push_back(base + 0); dst.indices.push_back(base + 2); dst.indices.push_back(base + 3);
                dst.bounds.expand(c0.pts[k]); dst.bounds.expand(c0.pts[k + 1]);
                dst.bounds.expand(c1.pts[k]); dst.bounds.expand(c1.pts[k + 1]);
            }

            // Road markings (edge lines & dashed centerline, preserving water depth alpha so puddles cover paint!)
            if (detailedProps) {
                float wear = 0.80f + 0.20f * valueNoise2D(s0.s * 0.18f, 3.1f, 901u);
                float lineLift = 0.008f;
                for (float side : {-1.0f, 1.0f}) {
                    float latLine = side * (s0.halfWidthM - 0.23f);
                    float wMm = evaluateRoadWaterDepthMm(s0.s, latLine, s0.center + s0.right * latLine, s0.up.y);
                    Vec4 lineCol(0.92f * wear, 0.91f * wear, 0.87f * wear, clampf(wMm / kMaxWaterDepthMm, 0.0f, 1.0f));
                    Vec3 e0L = s0.center + s0.right * (side * (s0.halfWidthM - 0.31f)) + s0.up * lineLift;
                    Vec3 e0R = s0.center + s0.right * (side * (s0.halfWidthM - 0.15f)) + s0.up * lineLift;
                    Vec3 e1R = s1.center + s1.right * (side * (s1.halfWidthM - 0.15f)) + s1.up * lineLift;
                    Vec3 e1L = s1.center + s1.right * (side * (s1.halfWidthM - 0.31f)) + s1.up * lineLift;
                    if (side < 0.0f) appendQuad(dst, e0L, e0R, e1R, e1L, {0,0}, {1,0}, {1,1}, {0,1}, lineCol, MaterialId::RoadMarkings);
                    else             appendQuad(dst, e0R, e0L, e1L, e1R, {0,0}, {1,0}, {1,1}, {0,1}, lineCol, MaterialId::RoadMarkings);
                }
                if (s0.s > 25.0f && s0.s < totalLengthM_ - 38.0f && std::fmod(s0.s, 10.0f) < 3.6f) {
                    float wMm = evaluateRoadWaterDepthMm(s0.s, 0.0f, s0.center, s0.up.y);
                    Vec4 lineCol(0.92f * wear, 0.91f * wear, 0.87f * wear, clampf(wMm / kMaxWaterDepthMm, 0.0f, 1.0f));
                    Vec3 d0L = s0.center - s0.right * 0.075f + s0.up * (0.022f + lineLift);
                    Vec3 d0R = s0.center + s0.right * 0.075f + s0.up * (0.022f + lineLift);
                    Vec3 d1R = s1.center + s1.right * 0.075f + s1.up * (0.022f + lineLift);
                    Vec3 d1L = s1.center - s1.right * 0.075f + s1.up * (0.022f + lineLift);
                    appendQuad(dst, d0L, d0R, d1R, d1L, {0,0}, {1,0}, {1,1}, {0,1}, lineCol, MaterialId::RoadMarkings);
                }
            }

            // Covered Coastal Rock Gallery (with rhythmic transverse ceiling ribs & wall safety markers!)
            if (inGallery) {
                Vec4 concWall{0.72f, 0.70f, 0.66f, 0.0f};
                Vec4 concBeam{0.55f, 0.53f, 0.50f, 0.0f};
                Vec4 concRoof{0.62f, 0.60f, 0.57f, 0.0f};
                float hCeil = 4.85f;
                Vec3 in0  = c0.pts[12];
                Vec3 in1  = c1.pts[12];
                Vec3 out0 = c0.pts[0];
                Vec3 out1 = c1.pts[0];

                // Solid inner wall + amber hazard band + cable conduit
                appendQuad(dst, in1, in0, in0 + s0.up * hCeil, in1 + s1.up * hCeil,
                           {0, 0}, {1, 0}, {1, 2}, {0, 2}, concWall, MaterialId::ConcreteStruct);
                if (detailedProps) {
                    // Reflective safety stripe at bumper height along inner gallery wall
                    Vec3 st0 = in0 - s0.right * 0.03f;
                    Vec3 st1 = in1 - s1.right * 0.03f;
                    appendQuad(dst, st1 + s1.up * 0.85f, st0 + s0.up * 0.85f,
                               st0 + s0.up * 1.05f, st1 + s1.up * 1.05f,
                               {0,0}, {1,0}, {1,1}, {0,1}, Vec4(0.95f, 0.68f, 0.08f, 0.0f), MaterialId::SignageReflective);

                    Vec4 cableCol{0.15f, 0.15f, 0.16f, 0.0f};
                    appendCylinder(dst, in0 + s0.up * 3.6f - s0.right * 0.12f,
                                        in1 + s1.up * 3.6f - s1.right * 0.12f,
                                   0.055f, 0.055f, 5, cableCol, MaterialId::CarMatteCarbon, false);

                    if ((i0 % 6) == 0) {
                        Vec3 lampPos = in0 + s0.up * 4.18f - s0.right * 0.24f;
                        appendBox(dst, lampPos, s0.forward, s0.up, -s0.right,
                                  Vec3(0.58f, 0.12f, 0.16f), Vec4(1.0f, 0.75f, 0.34f, 1.0f), MaterialId::EmissiveWarmLamp);
                    }
                }

                // Ceiling slab + rhythmic transverse structural portal beams every 10 m (5 rings)!
                Vec3 rL0 = out0 + s0.up * hCeil - s0.right * 0.8f;
                Vec3 rR0 = in0  + s0.up * hCeil + s0.right * 1.5f;
                Vec3 rL1 = out1 + s1.up * hCeil - s1.right * 0.8f;
                Vec3 rR1 = in1  + s1.up * hCeil + s1.right * 0.8f;
                appendQuad(dst, rR0, rL0, rL1, rR1, {0,0}, {4,0}, {4,1}, {0,1}, concRoof, MaterialId::ConcreteStruct);
                Vec3 tL0 = rL0 + s0.up * 1.4f;
                Vec3 tR0 = rR0 + s0.up * 1.8f;
                Vec3 tL1 = rL1 + s1.up * 1.4f;
                Vec3 tR1 = rR1 + s1.up * 1.8f;
                appendQuad(dst, tL0, tR0, tR1, tL1, {0,0}, {4,0}, {4,1}, {0,1}, concWall, MaterialId::CliffLimestone);
                appendQuad(dst, rL0, tL0, tL1, rL1, {0,0}, {1,0}, {1,1}, {0,1}, concWall, MaterialId::ConcreteStruct);

                // Sea-side parapet + colonnade pillars + transverse overhead beam ribs!
                appendQuad(dst, out0, out1, out1 + s1.up * 1.05f, out0 + s0.up * 1.05f,
                           {0,0}, {1,0}, {1,1}, {0,1}, concWall, MaterialId::ConcreteStruct);
                appendQuad(dst, out0 - s0.right * 0.45f + s0.up * 1.05f, out0 + s0.up * 1.05f,
                           out1 + s1.up * 1.05f, out1 - s1.right * 0.45f + s1.up * 1.05f,
                           {0,0}, {1,0}, {1,1}, {0,1}, concWall, MaterialId::ConcreteStruct);
                if ((i0 % 5) == 0) {
                    Vec3 pilCenter = out0 - s0.right * 0.22f + s0.up * (hCeil * 0.5f);
                    appendBox(dst, pilCenter, s0.right, s0.up, -s0.forward,
                              Vec3(0.38f, hCeil * 0.5f, 0.52f), concWall, MaterialId::ConcreteStruct);
                    // Transverse concrete ceiling portal beam connecting pillar across roof to inner wall!
                    float spanW = (in0 - out0).length() * 0.5f + 0.3f;
                    Vec3 beamCtr = (out0 + in0) * 0.5f + s0.up * (hCeil - 0.22f);
                    appendBox(dst, beamCtr, s0.right, s0.up, -s0.forward,
                              Vec3(spanW, 0.24f, 0.42f), concBeam, MaterialId::ConcreteStruct);
                }
            } else {
                Vec4 railCol{0.78f, 0.80f, 0.83f, 0.0f};
                auto buildGuardrail = [&](const Vec3& b0, const Vec3& b1, const Vec3& inward0, const Vec3& inward1, bool leftSide) {
                    Vec3 rBot0 = b0 + s0.up * 0.42f;
                    Vec3 rTop0 = b0 + s0.up * 0.76f;
                    Vec3 rBot1 = b1 + s1.up * 0.42f;
                    Vec3 rTop1 = b1 + s1.up * 0.76f;
                    if (leftSide) {
                        appendQuad(dst, rBot0, rBot1, rTop1, rTop0, {0,0}, {2,0}, {2,1}, {0,1}, railCol, MaterialId::GuardrailMetal);
                        appendQuad(dst, rTop0, rTop1, rTop1 - inward1 * 0.14f, rTop0 - inward0 * 0.14f, {0,0}, {2,0}, {2,1}, {0,1}, railCol, MaterialId::GuardrailMetal);
                    } else {
                        appendQuad(dst, rBot1, rBot0, rTop0, rTop1, {0,0}, {2,0}, {2,1}, {0,1}, railCol, MaterialId::GuardrailMetal);
                        appendQuad(dst, rTop1, rTop0, rTop0 - inward0 * 0.14f, rTop1 - inward1 * 0.14f, {0,0}, {2,0}, {2,1}, {0,1}, railCol, MaterialId::GuardrailMetal);
                    }
                    if (detailedProps && (i0 % 2) == 0) {
                        Vec3 postCtr = b0 - inward0 * 0.09f + s0.up * 0.40f;
                        appendBox(dst, postCtr, inward0, s0.up, s0.forward, Vec3(0.06f, 0.42f, 0.06f), railCol, MaterialId::GuardrailMetal);
                        Vec4 reflCol = leftSide ? Vec4(0.95f, 0.92f, 0.85f, 0.0f) : Vec4(0.95f, 0.18f, 0.12f, 0.0f);
                        appendBox(dst, b0 + inward0 * 0.03f + s0.up * 0.60f, inward0, s0.up, s0.forward,
                                  Vec3(0.02f, 0.06f, 0.08f), reflCol, MaterialId::SignageReflective);
                    }
                };
                buildGuardrail(c0.pts[0],  c1.pts[0],   s0.right,  s1.right, true);
                buildGuardrail(c0.pts[12], c1.pts[12], -s0.right, -s1.right, false);

                if (detailedProps) {
                    if (std::fabs(s0.curvature) > 0.014f && (i0 % 7) == 0) {
                        bool rightTurn = (s0.curvature > 0.0f);
                        Vec3 basePos = rightTurn ? (c0.pts[0] - s0.right * 0.4f) : (c0.pts[12] + s0.right * 0.4f);
                        Vec3 faceNrm = (-s0.forward + (rightTurn ? s0.right : -s0.right) * 0.45f).normalized();
                        Vec3 boardRight = cross(s0.up, faceNrm).normalized();
                        appendCylinder(dst, basePos, basePos + s0.up * 1.45f, 0.05f, 0.05f, 5, railCol, MaterialId::GuardrailMetal, false);
                        appendBox(dst, basePos + s0.up * 1.55f, boardRight, s0.up, faceNrm,
                                  Vec3(0.65f, 0.36f, 0.04f), Vec4(0.98f, 0.76f, 0.06f, 0.0f), MaterialId::SignageReflective);
                        appendBox(dst, basePos + s0.up * 1.55f + faceNrm * 0.03f, boardRight, s0.up, faceNrm,
                                  Vec3(0.22f, 0.32f, 0.02f), Vec4(0.10f, 0.10f, 0.11f, 0.0f), MaterialId::CarMatteCarbon);
                    }
                    if ((i0 % 18) == 3) {
                        Vec3 lampBase = c0.pts[12] + s0.right * 0.55f;
                        appendCylinder(dst, lampBase, lampBase + s0.up * 6.2f, 0.09f, 0.06f, 6, railCol, MaterialId::GuardrailMetal, false);
                        Vec3 armEnd = lampBase + s0.up * 6.2f - s0.right * 1.8f;
                        appendCylinder(dst, lampBase + s0.up * 6.0f, armEnd, 0.055f, 0.045f, 5, railCol, MaterialId::GuardrailMetal, false);
                        appendBox(dst, armEnd - s0.up * 0.08f, s0.right, s0.up, s0.forward,
                                  Vec3(0.32f, 0.06f, 0.16f), Vec4(1.0f, 0.88f, 0.65f, 0.3f), MaterialId::GuardrailMetal);
                    }
                }
            }

            // High-res roadside terrain skirt blending out to ±28 m
            auto addSkirtSide = [&](const Vec3& b0, const Vec3& b1, const Vec3& out0, const Vec3& out1, bool flipWinding) {
                float dMid = 8.5f;
                float dFar = 28.0f;
                Vec3 m0 = b0 + out0 * dMid; m0.y = evaluateTerrainHeight(m0.x, m0.z);
                Vec3 m1 = b1 + out1 * dMid; m1.y = evaluateTerrainHeight(m1.x, m1.z);
                Vec3 f0 = b0 + out0 * dFar; f0.y = evaluateTerrainHeight(f0.x, f0.z);
                Vec3 f1 = b1 + out1 * dFar; f1.y = evaluateTerrainHeight(f1.x, f1.z);

                bool steepCliff = (std::fabs(m0.y - b0.y) > 2.6f) || (std::fabs(f0.y - m0.y) > 6.2f);
                MaterialId skMat = steepCliff ? MaterialId::CliffLimestone : MaterialId::GrassTerrain;
                Vec4 skCol = steepCliff ? Vec4(0.84f, 0.79f, 0.70f, 0.0f) : Vec4(0.42f, 0.52f, 0.27f, 0.0f);

                if (!flipWinding) {
                    appendQuad(dst, b0, m0, m1, b1, {0,0}, {1,0}, {1,1}, {0,1}, skCol, skMat);
                    appendQuad(dst, m0, f0, f1, m1, {1,0}, {3,0}, {3,1}, {1,1}, skCol, skMat);
                } else {
                    appendQuad(dst, m0, b0, b1, m1, {0,0}, {1,0}, {1,1}, {0,1}, skCol, skMat);
                    appendQuad(dst, f0, m0, m1, f1, {1,0}, {3,0}, {3,1}, {1,1}, skCol, skMat);
                }
            };
            addSkirtSide(c0.pts[0],  c1.pts[0],  -s0.right, -s1.right, true);
            addSkirtSide(c0.pts[12], c1.pts[12],  s0.right,  s1.right, false);
        }
        dst.recomputeBounds();
    };

    for (int sec = 0; sec < kNumSections; ++sec) {
        int r0 = (sec * n) / kNumSections;
        int r1 = ((sec + 1) * n) / kNumSections;
        buildRoadRange(sections_[sec].lod0, r0, r1, 1, true);
        buildRoadRange(sections_[sec].lod1, r0, r1, 3, false);
        sections_[sec].bounds = sections_[sec].lod0.bounds;
        sections_[sec].bounds.expand(sections_[sec].lod1.bounds);
    }

    // Start/Finish Arch, Checkered Line, Staggered 2-Column Painted Grid Slots & 150/100/50m Boards
    {
        TrackSample fs = sampleAtS(0.0f);
        int numChecks = 16;
        float checkW = (fs.halfWidthM * 2.0f) / static_cast<float>(numChecks);
        for (int row = 0; row < 2; ++row) {
            for (int col = 0; col < numChecks; ++col) {
                bool isWhite = ((row + col) & 1) == 0;
                Vec4 cCol = isWhite ? Vec4(0.95f, 0.95f, 0.94f, 0.0f) : Vec4(0.11f, 0.11f, 0.12f, 0.0f);
                float xL = -fs.halfWidthM + static_cast<float>(col) * checkW;
                float xR = xL + checkW;
                float z0 = -0.55f + static_cast<float>(row) * 0.55f;
                float z1 = z0 + 0.55f;
                Vec3 p0 = fs.center + fs.right * xL + fs.forward * z0 + fs.up * 0.026f;
                Vec3 p1 = fs.center + fs.right * xR + fs.forward * z0 + fs.up * 0.026f;
                Vec3 p2 = fs.center + fs.right * xR + fs.forward * z1 + fs.up * 0.026f;
                Vec3 p3 = fs.center + fs.right * xL + fs.forward * z1 + fs.up * 0.026f;
                appendQuad(startArchMesh_, p0, p1, p2, p3, {0,0}, {1,0}, {1,1}, {0,1}, cCol, MaterialId::RoadMarkings);
            }
        }

        // 6 painted grid U-boxes aligned with the exact staggered 4-car grid slots (6.5m + slot * 8.2m, ±2.15m)!
        for (int slot = 0; slot < 6; ++slot) {
            float gs = totalLengthM_ - (6.5f + static_cast<float>(slot) * 8.2f);
            TrackSample gsmp = sampleAtS(gs);
            float side = ((slot % 2) == 0) ? -2.15f : 2.15f;
            Vec3 boxCtr = gsmp.center + gsmp.right * side + gsmp.up * 0.025f;
            Vec4 gCol(0.92f, 0.91f, 0.88f, 0.0f);
            appendBox(startArchMesh_, boxCtr + gsmp.forward * 2.45f, gsmp.right, gsmp.up, -gsmp.forward,
                      Vec3(1.18f, 0.006f, 0.09f), gCol, MaterialId::RoadMarkings);
            appendBox(startArchMesh_, boxCtr - gsmp.right * 1.13f + gsmp.forward * 1.60f, gsmp.right, gsmp.up, -gsmp.forward,
                      Vec3(0.08f, 0.006f, 0.90f), gCol, MaterialId::RoadMarkings);
            appendBox(startArchMesh_, boxCtr + gsmp.right * 1.13f + gsmp.forward * 1.60f, gsmp.right, gsmp.up, -gsmp.forward,
                      Vec3(0.08f, 0.006f, 0.90f), gCol, MaterialId::RoadMarkings);
        }

        // Start Arch at s = 14.0 m
        TrackSample as = sampleAtS(14.0f);
        float spanHalf = as.halfWidthM + 2.4f;
        float archH    = 6.2f;
        Vec4 archPaint{0.15f, 0.17f, 0.22f, 0.0f};
        Vec4 archAccent{0.84f, 0.17f, 0.14f, 0.0f};
        Vec4 archGlow{1.0f, 0.95f, 0.85f, 1.0f};

        for (float side : {-1.0f, 1.0f}) {
            Vec3 towerBase = as.center + as.right * (side * spanHalf);
            appendBox(startArchMesh_, towerBase + as.up * (archH * 0.5f), as.right, as.up, -as.forward,
                      Vec3(0.65f, archH * 0.5f, 1.35f), archPaint, MaterialId::GuardrailMetal);
            appendBox(startArchMesh_, towerBase + as.up * (archH * 0.5f) - as.right * (side * 0.67f), as.right, as.up, -as.forward,
                      Vec3(0.05f, archH * 0.44f, 0.45f), archAccent, MaterialId::SignageReflective);
        }
        appendBox(startArchMesh_, as.center + as.up * (archH + 0.65f), as.right, as.up, -as.forward,
                  Vec3(spanHalf + 0.7f, 0.72f, 1.45f), archPaint, MaterialId::GuardrailMetal);
        appendBox(startArchMesh_, as.center + as.up * (archH + 0.65f) - as.forward * 1.48f, as.right, as.up, -as.forward,
                  Vec3(spanHalf * 0.88f, 0.52f, 0.05f), archAccent, MaterialId::SignageReflective);

        for (int bar = -2; bar <= 2; ++bar) {
            Vec3 barPos = as.center + as.up * (archH - 0.08f) + as.forward * (static_cast<float>(bar) * 0.52f);
            appendBox(startArchMesh_, barPos, as.right, as.up, -as.forward,
                      Vec3(spanHalf * 0.86f, 0.05f, 0.11f), archGlow, MaterialId::EmissiveWarmLamp);
        }

        // 150 m, 100 m, 50 m Braking Boards
        for (const auto& bb : brakingBoards_) {
            TrackSample bs = sampleAtS(bb.trackS);
            Vec3 base = bb.worldPos;
            base.y = bs.center.y;
            Vec3 faceNrm = (-bs.forward + bs.right * 0.18f).normalized();
            Vec3 bRight = cross(bs.up, faceNrm).normalized();
            appendCylinder(startArchMesh_, base - bRight * 0.55f, base - bRight * 0.55f + bs.up * 2.15f,
                           0.05f, 0.05f, 6, Vec4(0.75f, 0.77f, 0.80f, 0.0f), MaterialId::GuardrailMetal, false);
            appendCylinder(startArchMesh_, base + bRight * 0.55f, base + bRight * 0.55f + bs.up * 2.15f,
                           0.05f, 0.05f, 6, Vec4(0.75f, 0.77f, 0.80f, 0.0f), MaterialId::GuardrailMetal, false);
            Vec4 boardBg = (bb.distanceMeters == 50) ? Vec4(0.78f, 0.14f, 0.11f, 0.0f)
                         : (bb.distanceMeters == 100 ? Vec4(0.11f, 0.34f, 0.68f, 0.0f)
                                                     : Vec4(0.10f, 0.44f, 0.22f, 0.0f));
            Vec3 boardCtr = base + bs.up * 1.65f;
            appendBox(startArchMesh_, boardCtr, bRight, bs.up, faceNrm,
                      Vec3(0.85f, 0.52f, 0.04f), boardBg, MaterialId::SignageReflective);
            appendNumberOnBoard(startArchMesh_, bb.distanceMeters, boardCtr, bRight, bs.up, faceNrm);
        }

        auto addCoastalBuilding = [&](float wx, float wz, float yawDeg, float w, float d, float h, bool isTower) {
            float wy = evaluateTerrainHeight(wx, wz);
            if (wy < 2.5f) return;
            float yr = yawDeg * kDeg2Rad;
            Vec3 r(std::cos(yr), 0.0f, -std::sin(yr));
            Vec3 u(0.0f, 1.0f, 0.0f);
            Vec3 b(std::sin(yr), 0.0f,  std::cos(yr));
            Vec3 ctr(wx, wy + h * 0.5f - 0.8f, wz);
            Vec4 wallCol = isTower ? Vec4(0.92f, 0.90f, 0.84f, 0.0f) : Vec4(0.93f, 0.84f, 0.70f, 0.0f);
            Vec4 roofCol{0.72f, 0.31f, 0.18f, 0.0f};
            appendBox(startArchMesh_, ctr, r, u, b, Vec3(w * 0.5f, h * 0.5f + 0.8f, d * 0.5f), wallCol, MaterialId::BuildingPlaster);
            appendBox(startArchMesh_, ctr + u * (h * 0.5f + 0.95f), r, u, b, Vec3(w * 0.54f, 0.35f, d * 0.54f), roofCol, MaterialId::BuildingPlaster);
            if (isTower) {
                appendCylinder(startArchMesh_, ctr + u * (h * 0.5f + 1.2f), ctr + u * (h * 0.5f + 3.4f),
                               w * 0.28f, w * 0.24f, 8, wallCol, MaterialId::BuildingPlaster, true);
                appendCylinder(startArchMesh_, ctr + u * (h * 0.5f + 3.4f), ctr + u * (h * 0.5f + 4.4f),
                               w * 0.22f, 0.05f, 8, Vec4(1.0f, 0.88f, 0.55f, 1.0f), MaterialId::EmissiveWarmLamp, true);
            }
        };
        addCoastalBuilding(-315.0f, -95.0f,  28.0f,  9.5f,  9.5f, 14.0f, true);
        addCoastalBuilding( 135.0f, 245.0f, -35.0f, 16.0f, 11.0f,  8.5f, false);
        addCoastalBuilding(  45.0f, 290.0f,  15.0f, 13.0f, 10.0f,  7.5f, false);
        addCoastalBuilding(-185.0f, 235.0f,  52.0f, 14.0f, 11.0f,  9.0f, false);
        addCoastalBuilding(-160.0f, 560.0f, -10.0f,  8.5f,  8.5f, 12.0f, true);

        startArchMesh_.computeTangents();
        startArchMesh_.recomputeBounds();
    }

    // Outer Coastal Terrain & Limestone Cliff Amphitheater Chunks
    {
        const int chunksX = 6, chunksZ = 6;
        const float minX = -1500.0f, maxX = 1500.0f;
        const float minZ = -1100.0f, maxZ = 1900.0f;
        const int cellsPerChunk = 24;

        terrainChunks_.resize(chunksX * chunksZ);
        for (int cz = 0; cz < chunksZ; ++cz) {
            for (int cx = 0; cx < chunksX; ++cx) {
                TrackSectionVisual& chunk = terrainChunks_[cz * chunksX + cx];
                float xStart = lerpf(minX, maxX, static_cast<float>(cx) / chunksX);
                float xEnd   = lerpf(minX, maxX, static_cast<float>(cx + 1) / chunksX);
                float zStart = lerpf(minZ, maxZ, static_cast<float>(cz) / chunksZ);
                float zEnd   = lerpf(minZ, maxZ, static_cast<float>(cz + 1) / chunksZ);

                auto buildGrid = [&](MeshData& m, int div) {
                    const int stride = div + 1;
                    uint32_t base = static_cast<uint32_t>(m.vertices.size());
                    for (int gz = 0; gz <= div; ++gz) {
                        float wz = lerpf(zStart, zEnd, static_cast<float>(gz) / div);
                        for (int gx = 0; gx <= div; ++gx) {
                            float wx = lerpf(xStart, xEnd, static_cast<float>(gx) / div);
                            float wy = evaluateTerrainHeight(wx, wz);

                            float eps = 3.2f;
                            float hL = evaluateTerrainHeight(wx - eps, wz);
                            float hR = evaluateTerrainHeight(wx + eps, wz);
                            float hD = evaluateTerrainHeight(wx, wz - eps);
                            float hU = evaluateTerrainHeight(wx, wz + eps);
                            Vec3 nrm = Vec3(hL - hR, 2.0f * eps, hD - hU).normalized();

                            bool isShore = (wy < 3.2f);
                            bool isSteep = (nrm.y < 0.80f) || (wy > 100.0f);
                            MaterialId mat = (isShore || isSteep) ? MaterialId::CliffLimestone : MaterialId::GrassTerrain;
                            Vec4 col = isShore ? Vec4(0.86f, 0.80f, 0.66f, 0.0f)
                                     : (isSteep ? Vec4(0.82f, 0.78f, 0.70f, 0.0f)
                                                : Vec4(0.36f + 0.14f * valueNoise2D(wx * 0.02f, wz * 0.02f, 33u),
                                                       0.48f + 0.12f * valueNoise2D(wx * 0.02f, wz * 0.02f, 77u),
                                                       0.23f, 0.0f));
                            m.vertices.push_back({Vec3(wx, wy, wz), nrm, Vec4(1, 0, 0, 1),
                                                  Vec2(wx * 0.05f, wz * 0.05f), col, static_cast<uint32_t>(mat)});
                            m.bounds.expand(Vec3(wx, wy, wz));
                        }
                    }
                    for (int gz = 0; gz < div; ++gz) {
                        for (int gx = 0; gx < div; ++gx) {
                            uint32_t i00 = base + static_cast<uint32_t>(gz * stride + gx);
                            uint32_t i10 = i00 + 1;
                            uint32_t i01 = i00 + static_cast<uint32_t>(stride);
                            uint32_t i11 = i01 + 1;

                            bool overlapsCorridor = false;
                            const uint32_t qIdxs[4] = {i00, i10, i01, i11};
                            for (int c = 0; c < 4; ++c) {
                                float latC = 0.0f;
                                findNearestTrackS(m.vertices[qIdxs[c]].pos, &latC, nullptr);
                                if (std::fabs(latC) < 25.0f) {
                                    overlapsCorridor = true;
                                    break;
                                }
                            }
                            if (!overlapsCorridor) {
                                Vec3 quadCtr = (m.vertices[i00].pos + m.vertices[i10].pos + m.vertices[i01].pos + m.vertices[i11].pos) * 0.25f;
                                float latOff = 0.0f;
                                findNearestTrackS(quadCtr, &latOff, nullptr);
                                if (std::fabs(latOff) < 25.5f) overlapsCorridor = true;
                            }
                            if (overlapsCorridor) continue;

                            m.indices.push_back(i00); m.indices.push_back(i01); m.indices.push_back(i10);
                            m.indices.push_back(i10); m.indices.push_back(i01); m.indices.push_back(i11);
                        }
                    }
                };
                buildGrid(chunk.lod0, cellsPerChunk);
                buildGrid(chunk.lod1, cellsPerChunk / 2);
                chunk.bounds = chunk.lod0.bounds;
            }
        }
    }

    // Coastal Sea Mesh
    {
        const int seaDiv = 80;
        const float sMinX = -5200.0f, sMaxX = 5200.0f;
        const float sMinZ = -5600.0f, sMaxZ = 1800.0f;
        const int stride = seaDiv + 1;
        for (int gz = 0; gz <= seaDiv; ++gz) {
            float wz = lerpf(sMinZ, sMaxZ, static_cast<float>(gz) / seaDiv);
            for (int gx = 0; gx <= seaDiv; ++gx) {
                float wx = lerpf(sMinX, sMaxX, static_cast<float>(gx) / seaDiv);
                float terrainH = evaluateTerrainHeight(wx, wz);
                float waterDepth = clampf(-terrainH, 0.0f, 30.0f);
                seaMesh_.vertices.push_back({
                    Vec3(wx, 0.0f, wz), Vec3(0.0f, 1.0f, 0.0f), Vec4(1.0f, 0.0f, 0.0f, 1.0f),
                    Vec2(wx * 0.02f, wz * 0.02f), Vec4(waterDepth / 30.0f, 0.0f, 0.0f, 0.0f), 0
                });
                seaMesh_.bounds.expand(Vec3(wx, 0.0f, wz));
            }
        }
        for (int gz = 0; gz < seaDiv; ++gz) {
            for (int gx = 0; gx < seaDiv; ++gx) {
                uint32_t i00 = static_cast<uint32_t>(gz * stride + gx);
                uint32_t i10 = i00 + 1;
                uint32_t i01 = i00 + static_cast<uint32_t>(stride);
                uint32_t i11 = i01 + 1;
                seaMesh_.indices.push_back(i00); seaMesh_.indices.push_back(i01); seaMesh_.indices.push_back(i10);
                seaMesh_.indices.push_back(i10); seaMesh_.indices.push_back(i01); seaMesh_.indices.push_back(i11);
            }
        }
    }

    // Instanced Mediterranean Flora & Rock Outcrops (separate visual RNG stream!)
    {
        DeterministicRng rng(seed, 42ULL);

        auto tryPlaceFlora = [&](float wx, float wz, bool nearTrackDensity) {
            float wy = evaluateTerrainHeight(wx, wz);
            if (wy < 2.6f || wy > 118.0f) return;

            float latOff = 0.0f, hDiff = 0.0f;
            float sNear = findNearestTrackS(Vec3(wx, wy, wz), &latOff, &hDiff);
            TrackSample ns = sampleAtS(sNear);
            float clearance = ns.halfWidthM + 5.0f;
            if (std::fabs(latOff) < clearance) return;
            if (ns.gallery > 0.25f && std::fabs(latOff) < ns.halfWidthM + 12.0f) return;

            float hL = evaluateTerrainHeight(wx - 2.0f, wz);
            float hR = evaluateTerrainHeight(wx + 2.0f, wz);
            float hD = evaluateTerrainHeight(wx, wz - 2.0f);
            float hU = evaluateTerrainHeight(wx, wz + 2.0f);
            Vec3 nrm = Vec3(hL - hR, 4.0f, hD - hU).normalized();
            if (nrm.y < 0.66f) return;

            float rollChoice = rng.nextFloat01();
            FoliageType fType = FoliageType::UmbrellaPine;
            if (nrm.y < 0.76f) {
                fType = FoliageType::CoastalScrub; // Boulders & scrub on steeper rocky cuts!
            } else if (rollChoice < 0.34f) {
                fType = FoliageType::UmbrellaPine;
            } else if (rollChoice < 0.62f) {
                fType = FoliageType::MountainPine;
            } else if (rollChoice < 0.78f) {
                fType = FoliageType::Cypress;
            } else {
                fType = FoliageType::CoastalScrub;
            }

            float scale = nearTrackDensity ? rng.range(0.78f, 1.38f) : rng.range(0.88f, 1.60f);
            float yaw   = rng.range(0.0f, kTwoPi);
            float tiltX = rng.range(-0.06f, 0.06f);
            float tiltZ = rng.range(-0.06f, 0.06f);

            Quat q = Quat::fromAxisAngle(Vec3(1, 0, 0), tiltX)
                   * Quat::fromAxisAngle(Vec3(0, 0, 1), tiltZ)
                   * Quat::fromAxisAngle(Vec3(0, 1, 0), yaw);
            Mat3 rotScale = q.toMat3() * Mat3::diagonal(scale, scale * rng.range(0.90f, 1.16f), scale);
            Mat4 world = Mat4::fromMat3Translation(rotScale, Vec3(wx, wy - 0.25f, wz));

            Vec4 tint(
                rng.range(0.82f, 1.18f),
                rng.range(0.85f, 1.15f),
                rng.range(0.80f, 1.12f),
                1.0f
            );
            foliageInstances_[static_cast<size_t>(fType)].push_back({world, tint});
        };

        for (int i = 0; i < n; ++i) {
            const TrackSample& sm = samples_[i];
            bool heroZone = (sm.s < 360.0f || sm.s > totalLengthM_ - 90.0f ||
                             std::fabs(sm.s - hairpinApexS_) < 200.0f);
            int attempts = heroZone ? 4 : 2;
            for (int a = 0; a < attempts; ++a) {
                float side = (rng.nextFloat01() < 0.5f) ? -1.0f : 1.0f;
                float dist = rng.range(sm.halfWidthM + 5.5f, heroZone ? 50.0f : 40.0f);
                float jFwd = rng.range(-2.0f, 2.0f);
                Vec3 cand = sm.center + sm.right * (side * dist) + sm.forward * jFwd;
                tryPlaceFlora(cand.x, cand.z, true);
            }
        }

        for (int k = 0; k < 1800; ++k) {
            float wx = rng.range(-950.0f, 950.0f);
            float wz = rng.range(-550.0f, 1150.0f);
            tryPlaceFlora(wx, wz, false);
        }
    }
}

void Track::generate(bool buildVisualMeshes, uint64_t seed) {
    buildSplineSamples();
    buildCollisionAndGrid();
    buildCheckpoints();
    if (buildVisualMeshes) {
        buildVisuals(seed);
    }
}

} // namespace cv
