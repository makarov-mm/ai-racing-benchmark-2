#include "water.h"

#include <algorithm>

#include "track.h"

namespace hr {

namespace {

struct ZoneDef {
    WetZone z;
    float relief;        // scale of the micro-relief inside this zone (deeper pools need rougher ground)
    float flow = 1.0f;   // how much the water runs to the low side of the road (1 = a pool, near 0 = a film)
};

}  // namespace

float WaterField::sampleMm(float s, float d) const {
    if (data_.empty()) return -kDampMm;
    float fs = s / length_ * static_cast<float>(kNs) - 0.5f;
    float fd = (d - kDMin) / (kDMax - kDMin) * static_cast<float>(kNd) - 0.5f;
    float fl = std::floor(fs);
    int i0 = static_cast<int>(fl);
    float ts = fs - fl;
    fd = clampf(fd, 0.0f, static_cast<float>(kNd - 1));
    int j0 = std::min(static_cast<int>(fd), kNd - 2);
    float td = fd - static_cast<float>(j0);
    i0 = ((i0 % kNs) + kNs) % kNs;
    int i1 = (i0 + 1) % kNs;
    const uint8_t* r0 = &data_[static_cast<size_t>(j0) * kNs];
    const uint8_t* r1 = r0 + kNs;
    float a = lerpf(static_cast<float>(r0[i0]), static_cast<float>(r0[i1]), ts);
    float b = lerpf(static_cast<float>(r1[i0]), static_cast<float>(r1[i1]), ts);
    return lerpf(a, b, td) * ((kDampMm + kMaxMm) / 255.0f) - kDampMm;
}

void WaterField::build(const Track& t) {
    length_ = t.totalLength();
    const float L = length_;
    const float seg8 = t.segmentStart(8), hp = t.hairpinS(), hp2 = t.hairpin2S(), climb = t.segmentStart(14), sBend2 = t.segmentStart(6);
    const float gal1 = t.galleryS1();

    // ---- the wet zones of the lap (the rest of the track is dry). Lateral ranges leave a dry
    // passage of at least a car width plus margin beside every pool.
    std::vector<ZoneDef> defs;
    auto add = [&](const char* name, const char* where, float s0, float s1, float d0, float d1, float level, float relief, uint32_t seed) {
        ZoneDef zd;
        zd.z.name = name;
        zd.z.where = where;
        zd.z.s0 = t.wrapS(s0);
        zd.z.s1 = zd.z.s0 + (s1 - s0);
        zd.z.d0 = d0;
        zd.z.d1 = d1;
        zd.z.levelMm = level;
        zd.z.seed = seed;
        zd.relief = relief;
        defs.push_back(zd);
    };
    // Z1 is the one zone without a dry line: a film of about a millimetre across the whole road, shallow
    // enough to be driven through. Every car crosses it at each start and again at full speed on lap two.
    add("Z1 start film", "shallow film across the road after the start line", 62.0f, 104.0f, -7.0f, 7.0f, 0.46f, 0.135f, 11u);
    defs.back().flow = 0.10f;      // a film clings to the texture of the asphalt: it hardly runs to the low side
    add("Z2 gallery seep", "shaded seepage inside the sea-side gallery", gal1 - 34.0f, gal1 - 8.0f, -0.5f, 4.6f, 2.4f, 0.90f, 23u);
    add("Z3 S-bend shade", "shaded patch below the rock wall in the second S-bend", sBend2 + 6.0f, sBend2 + 30.0f, 0.6f, 4.9f, 1.8f, 0.80f, 37u);
    add("Z4 straight pool, left", "uneven pair on the back straight: the larger, deeper left pool", seg8 + 24.0f, seg8 + 52.0f, -4.8f, -1.0f, 3.4f, 1.15f, 41u);
    add("Z5 straight pool, right", "uneven pair on the back straight: the smaller right pool", seg8 + 62.0f, seg8 + 90.0f, 0.9f, 4.5f, 1.9f, 0.90f, 53u);
    add("Z6 braking zone", "partially wet braking zone before the first hairpin (right half of the road)", hp - 80.0f, hp - 30.0f, 0.2f, 4.9f, 2.3f, 1.00f, 67u);
    add("Z7 apex pool", "deep puddle at the apex of the first hairpin (inside kerb)", hp + 24.0f, hp + 46.0f, 2.3f, 5.3f, 5.0f, 1.30f, 71u);
    add("Z8 exit patch", "shallow patch on the exit of the second hairpin (inside)", hp2 + 78.0f, hp2 + 100.0f, -4.8f, -0.3f, 1.1f, 0.65f, 83u);
    defs.back().flow = 0.20f;      // on the slope of the exit the water spreads out instead of collecting in one deep corner
    add("Z9 climb shade", "damp shade under the trees on the last climb", climb + 92.0f, climb + 124.0f, 0.4f, 4.8f, 1.7f, 0.80f, 97u);

    data_.assign(static_cast<size_t>(kNs) * kNd, 0);
    const float cellS = L / static_cast<float>(kNs), cellD = (kDMax - kDMin) / static_cast<float>(kNd);
    const float ds = t.spacing();

    // micro-relief of the asphalt in millimetres (positive = higher than the nominal surface)
    auto relief = [&](float s, float d, float lineOffset) {
        float h = (fbm(s / 9.0f, d / 3.2f, 3, 7001u) - 0.5f) * 3.6f;
        h += (valueNoise(s / 2.3f, d / 1.1f, 7002u) - 0.5f) * 1.5f;
        h += (valueNoise(s / 0.62f, d / 0.47f, 7003u) - 0.5f) * 0.6f;
        // shallow ruts worn by the two wheel tracks of the usual driving line
        float a = (d - (lineOffset - 0.80f)) / 0.42f, b = (d - (lineOffset + 0.80f)) / 0.42f;
        h -= 0.8f * (std::exp(-a * a) + std::exp(-b * b));
        return h;
    };

    for (ZoneDef& zd : defs) {
        WetZone& z = zd.z;
        const float mid = (z.s0 + z.s1) * 0.5f, half = (z.s1 - z.s0) * 0.5f;
        const float dm = (z.d0 + z.d1) * 0.5f, dh = (z.d1 - z.d0) * 0.5f;
        int i0 = static_cast<int>(std::floor((z.s0 - 3.0f) / cellS)), i1 = static_cast<int>(std::ceil((z.s1 + 3.0f) / cellS));
        for (int ii = i0; ii <= i1; ++ii) {
            int is = ((ii % kNs) + kNs) % kNs;
            float s = (static_cast<float>(ii) + 0.5f) * cellS;        // un-wrapped: zones may straddle the start line
            const TrackSample& sm = t.sample(static_cast<int>(std::floor(t.wrapS(s) / ds)));
            float u = (s - mid) / half;
            // water runs to the lower edge of a banked road and to the downhill end of the hollow
            float crossFall = clampf(sm.bank * 22.0f, -1.3f, 1.3f);    // mm per metre towards +d
            float downhill = clampf(-sm.tangent.y * 6.0f, -0.25f, 0.25f);   // mm per metre along +s
            for (int j = 0; j < kNd; ++j) {
                float d = kDMin + (static_cast<float>(j) + 0.5f) * cellD;
                float v = (d - dm) / dh;
                float warp = (fbm(s / 6.0f + static_cast<float>(z.seed), d / 2.1f, 2, 7100u + z.seed) - 0.5f) * 0.55f;
                float bs = 1.0f - smoothstep(0.52f, 1.0f, std::fabs(u) + warp * 0.5f);
                float bd = 1.0f - smoothstep(0.55f, 1.0f, std::fabs(v) + warp);
                float B = bs * bd;
                if (B <= 0.0f) continue;
                float level = z.levelMm * B - (1.0f - B) * 9.0f;
                float h = relief(s, d, sm.lineOffset) * zd.relief - (crossFall * (d - dm) + downhill * (s - mid)) * zd.flow;
                float mm = level - h;
                // keep the edge lines and the kerbs out of the water
                float edge = smoothstep(sm.halfWidth - 0.55f, sm.halfWidth - 0.15f, std::fabs(d));
                mm = lerpf(mm, -kDampMm, edge);
                mm = clampf(mm, -kDampMm, kMaxMm);
                uint8_t q = static_cast<uint8_t>(std::lround((mm + kDampMm) / (kDampMm + kMaxMm) * 255.0f));
                uint8_t& cell = data_[static_cast<size_t>(j) * kNs + is];
                if (q > cell) cell = q;
            }
        }
    }

    // ---- measurements per zone (documented in the README, checked by the tests)
    zones_.clear();
    for (ZoneDef& zd : defs) {
        WetZone z = zd.z;
        z.maxDepthMm = 0.0f;
        z.pooledArea = 0.0f;
        z.dryCorridor = 1e9f;
        int i0 = static_cast<int>(std::floor(z.s0 / cellS)), i1 = static_cast<int>(std::ceil(z.s1 / cellS));
        for (int ii = i0; ii <= i1; ++ii) {
            int is = ((ii % kNs) + kNs) % kNs;
            float s = t.wrapS((static_cast<float>(ii) + 0.5f) * cellS);
            const TrackSample& sm = t.sample(static_cast<int>(std::floor(s / ds)));
            float run = 0.0f, best = 0.0f;
            for (int j = 0; j < kNd; ++j) {
                float d = kDMin + (static_cast<float>(j) + 0.5f) * cellD;
                float mm = decode(data_[static_cast<size_t>(j) * kNs + is]);
                bool onRoad = std::fabs(d) < sm.halfWidth - 0.30f;
                if (mm > 0.0f && d > z.d0 - 1.0f && d < z.d1 + 1.0f) {
                    z.maxDepthMm = std::max(z.maxDepthMm, mm);
                    z.pooledArea += cellS * cellD;
                }
                if (onRoad && mm <= 0.0f) { run += cellD; best = std::max(best, run); }
                else run = 0.0f;
            }
            z.dryCorridor = std::min(z.dryCorridor, best);
        }
        zones_.push_back(z);
    }

    // ---- reflection planes: neighbouring zones that lie in one road plane share a group
    groups_.clear();
    for (size_t k = 0; k < zones_.size(); ++k) {
        WetZone& z = zones_[k];
        float sMid = (z.s0 + z.s1) * 0.5f, dMid = (z.d0 + z.d1) * 0.5f;
        TrackSample f = t.frameAt(sMid);
        Vec3 c = f.pos + f.right * dMid;
        float radius = (z.s1 - z.s0) * 0.5f + 6.0f;
        int found = -1;
        for (size_t g = 0; g < groups_.size(); ++g) {
            WetGroup& wg = groups_[g];
            if (std::fabs(t.deltaS(sMid, wg.sMid)) > 110.0f) continue;
            if (dot(wg.normal, f.up) < 0.99985f) continue;
            if (std::fabs(dot(c - wg.center, wg.normal)) > 0.07f) continue;
            found = static_cast<int>(g);
            break;
        }
        if (found < 0) {
            WetGroup wg;
            wg.center = c;
            wg.normal = f.up;
            wg.radius = radius;
            wg.sMid = sMid;
            groups_.push_back(wg);
            z.group = static_cast<int>(groups_.size()) - 1;
        } else {
            WetGroup& wg = groups_[static_cast<size_t>(found)];
            Vec3 nc = (wg.center + c) * 0.5f;
            wg.radius = std::max(length(wg.center - nc) + wg.radius, length(c - nc) + radius);
            wg.center = nc - wg.normal * dot(nc - wg.center, wg.normal);   // stay in the first zone's plane
            wg.sMid = t.wrapS(wg.sMid + t.deltaS(sMid, wg.sMid) * 0.5f);
            z.group = found;
        }
    }
}

}  // namespace hr
