#include "world_gen.h"

#include <cmath>

namespace hr {

float World::heightAt(float x, float z) const {
    if (heights.empty()) return 0.0f;
    float fx = clampf((x - hX0) / hCell, 0.0f, static_cast<float>(hW - 1) - 0.001f);
    float fz = clampf((z - hZ0) / hCell, 0.0f, static_cast<float>(hH - 1) - 0.001f);
    int ix = static_cast<int>(fx), iz = static_cast<int>(fz);
    float tx = fx - static_cast<float>(ix), tz = fz - static_cast<float>(iz);
    auto H = [&](int a, int b) { return heights[static_cast<size_t>(b * hW + a)]; };
    return lerpf(lerpf(H(ix, iz), H(ix + 1, iz), tx), lerpf(H(ix, iz + 1), H(ix + 1, iz + 1), tx), tz);
}

int sectionOf(const Track& track, float s, int sectionCount) {
    int k = static_cast<int>(track.wrapS(s) / track.totalLength() * static_cast<float>(sectionCount));
    return std::clamp(k, 0, sectionCount - 1);
}

namespace {

constexpr int kSections = 48;

// ------------------------------------------------------------------------------------------
// Terrain height field
// ------------------------------------------------------------------------------------------
struct TerrainField {
    struct Ctl { Vec3 pos; Vec2 right; float slope; int sample; };
    const Track& t;
    uint32_t seed;
    std::vector<Ctl> ctl;
    std::vector<Vec2> coast;
    Vec2 lo, hi;   // inner domain

    TerrainField(const Track& track, uint32_t sd) : t(track), seed(sd) {
        for (int i = 0; i < t.count(); i += 6) {
            const TrackSample& sm = t.sample(i);
            ctl.push_back({sm.pos, normalize(Vec2{sm.right.x, sm.right.z}), sm.crossSlope, i});
        }
        // coast line, land on the left when walking along it (west -> east -> north)
        const float c[][2] = {{-6000, 560}, {-900, 548}, {-600, 540}, {-330, 522}, {-180, 548}, {-40, 566}, {90, 552}, {210, 524},
                              {320, 474}, {405, 404}, {452, 312}, {464, 222}, {442, 140}, {456, 60}, {520, -20}, {640, -120},
                              {800, -300}, {1100, -700}, {2200, -2400}, {4000, -6000}};
        for (const auto& p : c) coast.push_back({p[0], p[1]});
        Aabb b = t.bounds();
        lo = {b.lo.x - 250.0f, b.lo.z - 250.0f};
        hi = {b.hi.x + 250.0f, b.hi.z + 250.0f};
    }

    float coastDist(float x, float z) const {   // > 0 inland
        Vec2 p{x, z};
        float best = 1e18f, sign = 1.0f;
        for (size_t k = 0; k + 1 < coast.size(); ++k) {
            Vec2 a = coast[k], b = coast[k + 1], ab = b - a;
            float tt = clampf(dot(p - a, ab) / dot(ab, ab), 0.0f, 1.0f);
            Vec2 q = a + ab * tt;
            float d = dot(p - q, p - q);
            if (d < best) { best = d; sign = cross(ab, p - a) < 0.0f ? 1.0f : -1.0f; }
        }
        return std::sqrt(best) * sign;
    }

    float macro(float x, float z) const {
        float n1 = fbm(x * 0.0026f + 3.1f, z * 0.0026f - 1.7f, 5, seed + 11);
        float n2 = fbm(x * 0.0009f - 5.0f, z * 0.0009f + 2.0f, 4, seed + 12);
        float north = 430.0f - z;
        float h = 22.0f + std::max(0.0f, north) * 0.112f;
        float mnt = std::max(0.0f, north - 440.0f);
        h += 0.30f * (0.35f + 1.3f * n2) * mnt * mnt / (mnt + 180.0f);   // mountains behind the circuit (smooth onset)
        h += (n1 - 0.5f) * 34.0f;
        h += std::max(0.0f, -x - 500.0f) * 0.05f * (0.5f + n2);
        return h;
    }

    struct Q {
        float h = 0;        // final height
        float edge = 1e9f;  // distance beyond the barrier line (< 0 inside the road corridor)
        float dmin = 1e9f;  // distance to the centre line
        float coast = 0;    // signed coast distance
        int sample = 0;
        float lateral = 0;
        bool rockSide = false;
    };

    static float transitionWidth(WallType w) {
        switch (w) {
            case WallType::RockWall: return 5.5f;
            case WallType::GalleryWall: return 4.5f;
            case WallType::Concrete: return 7.5f;
            case WallType::Guardrail: return 11.0f;
            default: return 9.0f;
        }
    }

    Q query(float x, float z) const {
        Q q;
        // inverse-distance blend of the tilted road-side planes -> natural ground near the circuit
        float sw = 0.0f, sv = 0.0f, best = 1e18f;
        size_t bi = 0;
        for (size_t k = 0; k < ctl.size(); ++k) {
            const Ctl& c = ctl[k];
            float dx = x - c.pos.x, dz = z - c.pos.z;
            float d2 = dx * dx + dz * dz;
            if (d2 < best) { best = d2; bi = k; }
            float e = d2 + 36.0f;
            float w = 1.0f / (e * std::sqrt(e));
            float lat = clampf(dx * c.right.x + dz * c.right.y, -45.0f, 45.0f);
            sw += w;
            sv += w * (c.pos.y + c.slope * lat);
        }
        float idw = sv / sw;
        // exact nearest sample
        int si = ctl[bi].sample;
        float bd = 1e18f;
        int bs = si;
        for (int k = -6; k <= 6; ++k) {
            const TrackSample& sm = t.sample(si + k);
            float dx = x - sm.pos.x, dz = z - sm.pos.z;
            float d2 = dx * dx + dz * dz;
            if (d2 < bd) { bd = d2; bs = t.wrap(si + k); }
        }
        const TrackSample& sm = t.sample(bs);
        Vec3 rel{x - sm.pos.x, 0.0f, z - sm.pos.z};
        Vec2 rh = normalize(Vec2{sm.right.x, sm.right.z});
        Vec2 th = normalize(Vec2{sm.tangent.x, sm.tangent.z});
        float lat = rel.x * rh.x + rel.z * rh.y;
        float along = rel.x * th.x + rel.z * th.y;
        q.sample = bs;
        q.lateral = lat;
        q.dmin = std::sqrt(bd);
        float wall = lat < 0.0f ? sm.wallL : sm.wallR;
        WallType wt = lat < 0.0f ? sm.typeL : sm.typeR;
        q.rockSide = wt == WallType::RockWall || wt == WallType::GalleryWall;
        q.edge = std::fabs(lat) - wall;
        float slopeLat = sm.right.y / std::max(1e-3f, std::sqrt(sm.right.x * sm.right.x + sm.right.z * sm.right.z));
        float slopeAlong = sm.tangent.y / std::max(1e-3f, std::sqrt(sm.tangent.x * sm.tangent.x + sm.tangent.z * sm.tangent.z));
        float plane = sm.pos.y + slopeLat * clampf(lat, -wall, wall) + slopeAlong * along;

        float border = std::min(std::min(x - lo.x, hi.x - x), std::min(z - lo.y, hi.y - z));
        float borderFade = smoothstep(0.0f, 90.0f, border);
        float nat = lerpf(idw, macro(x, z), smoothstep(60.0f, 220.0f, q.dmin));
        float amp = smoothstep(14.0f, 80.0f, q.dmin) * 5.5f + smoothstep(150.0f, 500.0f, q.dmin) * 16.0f;
        nat += (fbm(x * 0.011f, z * 0.011f, 5, seed + 21) - 0.5f) * 2.0f * amp * borderFade;
        nat += (fbm(x * 0.06f, z * 0.06f, 3, seed + 22) - 0.5f) * 1.2f * smoothstep(8.0f, 30.0f, q.dmin) * borderFade;

        float h;
        if (q.edge <= 0.0f) {
            h = plane - 0.6f;   // hidden below the road surface
        } else {
            float tt = smoothstep(0.0f, transitionWidth(wt), q.edge);
            h = lerpf(plane - 0.05f, nat, tt);
        }
        // coast: cliffs down to the sea bed, a few rocky islets
        q.coast = coastDist(x, z);
        float land = smoothstep(-3.0f, 30.0f, q.coast + (fbm(x * 0.03f, z * 0.03f, 3, seed + 31) - 0.5f) * 14.0f);
        float bed = -2.5f - 0.10f * clampf(-q.coast, 0.0f, 160.0f) - (fbm(x * 0.02f, z * 0.02f, 3, seed + 32)) * 2.0f;
        const float islets[][4] = {{525, 335, 24, 15}, {566, 182, 15, 9}, {150, 648, 27, 17}, {-118, 694, 19, 10}, {610, 420, 12, 6}};
        for (const auto& is : islets) {
            float d = std::sqrt((x - is[0]) * (x - is[0]) + (z - is[1]) * (z - is[1])) / is[2];
            if (d < 1.4f) bed = std::max(bed, is[3] * (1.0f - d * d) * (0.7f + 0.6f * fbm(x * 0.15f, z * 0.15f, 3, seed + 33)));
        }
        q.h = lerpf(bed, h, q.edge <= 0.0f ? 1.0f : land);
        return q;
    }
};

Mat4 basisAt(Vec3 pos, Vec3 ax, Vec3 ay, Vec3 az) {
    Mat4 m;
    m.setCol(0, Vec4{ax, 0});
    m.setCol(1, Vec4{ay, 0});
    m.setCol(2, Vec4{az, 0});
    m.setCol(3, Vec4{pos, 1});
    return m;
}

struct Builder {
    World& w;
    const Track& t;
    uint32_t seed;
    std::vector<MeshData> secWorld, secRoad;
    MeshData global;      // world-pass geometry not bound to a section
    Builder(World& ww, const Track& tt, uint32_t sd) : w(ww), t(tt), seed(sd), secWorld(kSections), secRoad(kSections) {}

    void pushBatch(const MeshData& m, WorldPass pass, bool shadow, bool refl, float maxDist = 0.0f) {
        if (m.i.empty()) return;
        uint32_t vbase = static_cast<uint32_t>(w.mesh.v.size());
        StaticBatch b;
        b.firstIndex = static_cast<uint32_t>(w.mesh.i.size());
        b.indexCount = static_cast<uint32_t>(m.i.size());
        b.pass = pass;
        b.castShadow = shadow;
        b.inReflections = refl;
        b.maxDistance = maxDist;
        for (const Vertex& v : m.v) { w.mesh.v.push_back(v); b.box.add({v.px, v.py, v.pz}); }
        for (uint32_t k : m.i) w.mesh.i.push_back(vbase + k);
        w.batches.push_back(b);
    }

    // ---------------------------------------------------------------- road surface
    void buildRoad() {
        const auto& sv = t.surfVertices();
        const int N = t.count();
        const float L = t.totalLength();
        auto skyVis = [&](float s) {
            float mid = (t.galleryS0() + t.galleryS1()) * 0.5f, half = (t.galleryS1() - t.galleryS0()) * 0.5f;
            float d = std::fabs(t.deltaS(s, mid));
            return 1.0f - 0.78f * (1.0f - smoothstep(half - 7.0f, half + 2.0f, d));
        };
        for (int i = 0; i < N; ++i) {
            int i1 = (i + 1) % N;
            const TrackSample& sm = t.sample(i);
            const TrackSample& sn = t.sample(i1);
            MeshData& m = secRoad[static_cast<size_t>(sectionOf(t, sm.s, kSections))];
            float s0 = sm.s, s1 = i1 == 0 ? L : sn.s;
            float vis0 = skyVis(s0), vis1 = skyVis(s1);
            bool gallery = (sm.flags & kFlagGallery) != 0;
            auto rubber = [&](const TrackSample& f, float d) {
                float corner = saturate(std::fabs(f.curvature) * 45.0f);
                float grid = 1.0f - smoothstep(20.0f, 60.0f, std::fabs(t.deltaS(f.s, L - 20.0f)));
                float line = std::exp(-sqr((d - f.lineOffset) / 1.7f));
                return saturate(line * (0.35f + 0.65f * corner) + 0.5f * grid * std::exp(-sqr((std::fabs(d) - 1.75f) / 1.0f)));
            };
            for (int k = 0; k + 1 < kStations; ++k) {
                const SurfVertex &a = sv[static_cast<size_t>(i * kStations + k)], &b = sv[static_cast<size_t>(i * kStations + k + 1)];
                const SurfVertex &c = sv[static_cast<size_t>(i1 * kStations + k)], &d = sv[static_cast<size_t>(i1 * kStations + k + 1)];
                if (std::fabs(b.d - a.d) < 1e-4f && std::fabs(d.d - c.d) < 1e-4f && std::fabs(a.pos.y - b.pos.y) < 1e-4f) continue;
                uint8_t kind;
                if (k >= 3 && k <= kStations - 5) kind = 0;
                else if (gallery) kind = 4;
                else if (k == 2) kind = sm.kerbL > 0.0f ? 1 : 2;
                else if (k == kStations - 4) kind = sm.kerbR > 0.0f ? 1 : 2;
                else if (k == 1 || k == kStations - 3) kind = 2;
                else kind = 3;
                auto put = [&](const SurfVertex& p, float s, float vis, const TrackSample& f) {
                    Mat mt;
                    mt.m0 = kind;
                    // interpolated attributes travel in the vertex colour: r = half width code, g = dampness (coarse), b = rubber
                    float wetV = kind == 0 ? WaterField::dampOf(t.water().sampleMm(s, p.d)) : 0.0f;   // coarse copy; the shader reads the water texture
                    float rubV = kind == 0 ? rubber(f, p.d) : 0.0f;
                    Vec3 n = p.normal;
                    bool vertical = std::fabs(b.d - a.d) < 1e-4f;   // kerb face of the gallery walkway
                    if (vertical) n = normalize(f.right * (p.d < 0.0f ? 1.0f : -1.0f));
                    return m.add(p.pos, n, {p.d, s}, rgba(saturate((f.halfWidth - 4.0f) / 2.5f), saturate(wetV), saturate(rubV), vis), mt);
                };
                uint32_t ia = put(a, s0, vis0, sm), ib = put(b, s0, vis0, sm), ic = put(c, s1, vis1, sn), id = put(d, s1, vis1, sn);
                m.tri(ia, ib, ic);
                m.tri(ib, id, ic);
            }
            // skirts hide the seam between the road edge and the terrain
            for (int side = 0; side < 2; ++side) {
                int k = side == 0 ? 0 : kStations - 1;
                const SurfVertex &a = sv[static_cast<size_t>(i * kStations + k)], &c = sv[static_cast<size_t>(i1 * kStations + k)];
                Vec3 down{0.0f, -0.9f, 0.0f};
                Mat mt{static_cast<uint8_t>(gallery ? 4 : 3), 0, 0, 0};
                Vec3 n = sm.right * (side == 0 ? -1.0f : 1.0f);
                uint32_t i0 = m.add(a.pos, n, {a.d, s0}, rgba(1, 1, 1, vis0), mt), i1v = m.add(c.pos, n, {c.d, s1}, rgba(1, 1, 1, vis1), mt);
                uint32_t i2 = m.add(c.pos + down, n, {c.d, s1}, rgba(1, 1, 1, vis1 * 0.6f), mt), i3 = m.add(a.pos + down, n, {a.d, s0}, rgba(1, 1, 1, vis0 * 0.6f), mt);
                if (side == 0) m.quad(i0, i1v, i2, i3); else m.quad(i0, i3, i2, i1v);
            }
        }
    }

    // ---------------------------------------------------------------- barriers
    struct SideFrame { Vec3 pos, out, fwd; float s; };
    SideFrame sideFrame(int i, int side, float lift = 0.0f) const {
        const TrackSample& sm = t.sample(i);
        float sign = side == 1 ? 1.0f : -1.0f;
        float wall = side == 1 ? sm.wallR : sm.wallL;
        SideFrame f;
        f.pos = sm.pos + sm.right * (sign * wall) + sm.up * (Track::profileHeight(sm, sign * wall) + lift);
        f.out = normalize(Vec3{sm.right.x, 0.0f, sm.right.z}) * sign;
        f.fwd = normalize(Vec3{sm.tangent.x, 0.0f, sm.tangent.z});
        f.s = sm.s;
        return f;
    }
    // Sweep a profile (x = away from the track, y = up) along sample indices [i0, i1] of one side.
    void sweepSide(int i0, int i1, int side, int step, const std::vector<Vec2>& prof, Rgba col, Mat mat, float uvScale, bool caps,
                   const std::vector<float>* segAo = nullptr, float lift = 0.0f) {
        const int chunk = 24;
        for (int a = i0; a < i1; a += chunk) {
            int b = std::min(a + chunk, i1);
            std::vector<SweepFrame> path;
            for (int i = a; i <= b; i += step) {
                int idx = std::min(i, b);
                SideFrame f = sideFrame(idx, side, lift);
                path.push_back({f.pos, f.out, {0, 1, 0}, static_cast<float>(idx) * t.spacing() * uvScale, 1.0f});
                if (idx == b) break;
            }
            if ((b - a) % step != 0) {
                SideFrame f = sideFrame(b, side, lift);
                path.push_back({f.pos, f.out, {0, 1, 0}, static_cast<float>(b) * t.spacing() * uvScale, 1.0f});
            }
            if (side == 0) std::reverse(path.begin(), path.end());   // keep "x = outward" on the right of the path
            MeshData& m = secWorld[static_cast<size_t>(sectionOf(t, t.sample((a + b) / 2).s, kSections))];
            size_t v0 = m.v.size();
            bool capA = caps && a == i0, capB = caps && b == i1;
            addSweep(m, path, prof, true, col, mat, true, false);
            if (segAo) {   // per profile-segment sky visibility (two vertices per frame and segment)
                size_t perSeg = path.size() * 2;
                for (size_t sgi = 0; sgi < prof.size(); ++sgi)
                    for (size_t k = 0; k < perSeg; ++k) {
                        Vertex& v = m.v[v0 + sgi * perSeg + k];
                        v.a = static_cast<uint8_t>(static_cast<float>(v.a) * (*segAo)[sgi]);
                    }
            }
            for (size_t k = v0; k < m.v.size(); ++k) m.v[k].u *= uvScale;
            if (capA || capB) {   // flat end caps
                for (int e = 0; e < 2; ++e) {
                    bool first = e == 0;
                    if (!(first ? (side == 1 ? capA : capB) : (side == 1 ? capB : capA))) continue;
                    const SweepFrame& f = first ? path.front() : path.back();
                    Vec3 fw = normalize(cross(f.up, f.right));
                    Vec3 n = first ? -fw : fw;
                    uint32_t base = static_cast<uint32_t>(m.v.size());
                    for (Vec2 p : prof) m.add(f.pos + f.right * p.x + f.up * p.y, n, p * uvScale, col, mat);
                    for (uint32_t k = 1; k + 1 < prof.size(); ++k) {
                        if (first) m.tri(base, base + k, base + k + 1); else m.tri(base, base + k + 1, base + k);
                    }
                }
            }
        }
    }

    void guardrail(int i0, int i1, int side) {
        const Rgba steel = rgba(0.66f, 0.68f, 0.70f);
        const Mat metal = matFlat(0.42f, 0.9f);
        const std::vector<Vec2> beam = {{0.060f, 0.40f}, {0.072f, 0.40f}, {0.032f, 0.455f}, {0.072f, 0.51f}, {0.032f, 0.565f},
                                        {0.072f, 0.62f}, {0.060f, 0.62f}, {0.020f, 0.565f}, {0.060f, 0.51f}, {0.020f, 0.455f}};
        sweepSide(i0, i1, side, 2, beam, steel, metal, 1.0f, true);
        for (int i = i0; i <= i1; ++i) {
            SideFrame f = sideFrame(i, side);
            MeshData& m = secWorld[static_cast<size_t>(sectionOf(t, f.s, kSections))];
            if ((i % 2) == 0)   // posts every 2 m
                addBox(m, basisAt(f.pos + f.out * 0.115f + Vec3{0, 0.16f, 0}, f.out, {0, 1, 0}, cross(f.out, Vec3{0, 1, 0})), {0.035f, 0.50f, 0.05f},
                       scaleRgb(steel, 0.9f), metal, 63, 1.0f, 0.45f);
            if ((i % 8) == 3) {  // reflectors facing the traffic
                Rgba rc = side == 1 ? rgba(1.0f, 0.2f, 0.1f) : rgba(1.0f, 0.95f, 0.85f);
                Mat rm{kModeReflector, 0, 128, 0};
                addBox(m, basisAt(f.pos + f.out * 0.045f + Vec3{0, 0.51f, 0}, f.out, {0, 1, 0}, cross(f.out, Vec3{0, 1, 0})), {0.012f, 0.03f, 0.045f}, rc, rm);
            }
        }
    }

    void concreteWall(int i0, int i1, int side) {
        const std::vector<Vec2> prof = {{0.0f, 0.0f}, {0.56f, 0.0f}, {0.56f, 0.08f}, {0.46f, 0.30f}, {0.39f, 0.86f}, {0.17f, 0.86f}, {0.10f, 0.30f}, {0.0f, 0.08f}};
        const std::vector<float> ao = {0.5f, 0.75f, 0.9f, 1.0f, 1.0f, 1.0f, 0.9f, 0.7f};
        sweepSide(i0, i1, side, 2, prof, rgba(0.93f, 0.93f, 0.92f), matTex(kTexConcrete), 1.0f / 3.0f, true, &ao);
        // red/white painted top stripe near the start, catch fence along the start straight
        for (int i = i0; i < i1; ++i) {
            const TrackSample& sm = t.sample(i);
            if (!(sm.flags & kFlagStartStraight) || side != 0) continue;
            SideFrame f = sideFrame(i, side), g = sideFrame(i + 1, side);
            MeshData& m = secWorld[static_cast<size_t>(sectionOf(t, f.s, kSections))];
            Vec3 up{0, 1, 0};
            if ((i % 4) == 0) {
                Vec3 base = f.pos + f.out * 0.28f + up * 0.86f;
                addCylinder(m, base, base + up * 2.5f, 0.035f, 0.035f, 6, rgba(0.55f, 0.57f, 0.60f), matFlat(0.5f, 0.8f), false, false);
                addCylinder(m, base + up * 2.5f, base + up * 3.0f - f.out * 0.45f, 0.035f, 0.035f, 6, rgba(0.55f, 0.57f, 0.60f), matFlat(0.5f, 0.8f), false, true);
            }
            Vec3 a = f.pos + f.out * 0.28f + up * 0.90f, b = g.pos + g.out * 0.28f + up * 0.90f;
            Mat fm{kModeFence, 0, 128, 0};
            float u0 = static_cast<float>(i), u1 = static_cast<float>(i + 1);
            Vec3 n = -f.out;
            uint32_t q0 = m.add(a, n, {u0, 0.0f}, rgba(0.62f, 0.64f, 0.66f), fm), q1 = m.add(b, n, {u1, 0.0f}, rgba(0.62f, 0.64f, 0.66f), fm);
            uint32_t q2 = m.add(b + up * 2.4f, n, {u1, 2.4f}, rgba(0.62f, 0.64f, 0.66f), fm), q3 = m.add(a + up * 2.4f, n, {u0, 2.4f}, rgba(0.62f, 0.64f, 0.66f), fm);
            m.quad(q0, q1, q2, q3);
            m.quad(q0, q3, q2, q1);
        }
    }

    void rockWall(int i0, int i1, int side) {
        const std::vector<Vec2> prof = {{0.0f, 0.0f}, {0.60f, 0.0f}, {0.60f, 1.25f}, {0.10f, 1.25f}};
        const std::vector<float> ao = {0.5f, 1.0f, 1.0f, 0.95f};
        sweepSide(i0, i1, side, 2, prof, rgba(0.86f, 0.83f, 0.78f), matTri(kTexRock), 1.0f, true, &ao);
        const std::vector<Vec2> cope = {{-0.03f, 1.25f}, {0.66f, 1.25f}, {0.66f, 1.36f}, {-0.03f, 1.36f}};
        sweepSide(i0, i1, side, 2, cope, rgba(0.90f, 0.89f, 0.86f), matTex(kTexConcrete), 1.0f / 3.0f, true);
        // drain grates in the gutter in front of the wall
        for (int i = i0 + 9; i < i1; i += 26) {
            SideFrame f = sideFrame(i, side, 0.012f);
            MeshData& m = secWorld[static_cast<size_t>(sectionOf(t, f.s, kSections))];
            Vec3 c = f.pos - f.out * 0.55f;
            Vec3 ax = f.fwd * 0.45f, az = f.out * 0.22f;
            addQuad(m, c - ax - az, c - ax + az, c + ax + az, c + ax - az, rgba(0.07f, 0.07f, 0.075f), matFlat(0.5f, 0.8f));
        }
    }

    void tyreWall(int i0, int i1, int side) {
        Rng rng(seed + 900u + static_cast<uint32_t>(side));
        float acc = 0.0f;
        int stack = 0;
        for (int i = i0; i < i1; ++i) {
            SideFrame f = sideFrame(i, side), g = sideFrame(i + 1, side);
            float seg = length(g.pos - f.pos);
            MeshData& m = secWorld[static_cast<size_t>(sectionOf(t, f.s, kSections))];
            while (acc < seg) {
                float tt = acc / seg;
                Vec3 p = lerp(f.pos, g.pos, tt) + lerp(f.out, g.out, tt) * 0.34f;
                bool painted = (stack % 4) < 2;
                for (int k = 0; k < 3; ++k) {
                    Rgba c = (painted && k > 0) ? (((stack / 4) & 1) ? rgba(0.75f, 0.08f, 0.06f) : rgba(0.88f, 0.88f, 0.86f)) : rgba(0.045f, 0.045f, 0.05f);
                    Vec3 a = p + Vec3{rng.range(-0.015f, 0.015f), 0.215f * static_cast<float>(k), rng.range(-0.015f, 0.015f)};
                    addCylinder(m, a, a + Vec3{0, 0.21f, 0}, 0.315f, 0.315f, 10, withAlpha(c, k == 0 ? 0.7f : 1.0f), matFlat(0.85f, 0.0f), false, k == 2, k == 0 ? 0.55f : 1.0f);
                }
                acc += 0.66f;
                ++stack;
            }
            acc -= seg;
        }
        // plain concrete backing wall behind the tyres
        const std::vector<Vec2> prof = {{0.68f, 0.0f}, {0.98f, 0.0f}, {0.98f, 0.9f}, {0.68f, 0.9f}};
        sweepSide(i0, i1, side, 2, prof, rgba(0.9f, 0.9f, 0.9f), matTex(kTexConcrete), 1.0f / 3.0f, true);
    }

    void gallery() {
        int i0 = static_cast<int>(std::ceil(t.galleryS0() / t.spacing())), i1 = static_cast<int>(std::floor(t.galleryS1() / t.spacing()));
        const float H = 5.7f, roofT = 0.6f, inner = 0.13f;   // inner = sky visibility of interior faces
        const Rgba conc = rgba(0.92f, 0.91f, 0.89f);
        // mountain side: solid wall (right)
        {
            const std::vector<Vec2> prof = {{0.0f, 0.0f}, {0.8f, 0.0f}, {0.8f, H}, {0.0f, H}};
            const std::vector<float> ao = {0.4f, 1.0f, 1.0f, inner};
            sweepSide(i0, i1, 1, 3, prof, conc, matTex(kTexConcrete), 1.0f / 3.0f, true, &ao);
        }
        // sea side: parapet, lintel and columns (left)
        {
            const std::vector<Vec2> parapet = {{0.0f, 0.0f}, {0.55f, 0.0f}, {0.55f, 0.95f}, {0.0f, 0.95f}};
            const std::vector<float> ao1 = {0.4f, 1.0f, 0.6f, inner * 1.6f};
            sweepSide(i0, i1, 0, 3, parapet, conc, matTex(kTexConcrete), 1.0f / 3.0f, true, &ao1);
            const std::vector<Vec2> lintel = {{0.0f, 4.55f}, {0.8f, 4.55f}, {0.8f, H}, {0.0f, H}};
            const std::vector<float> ao2 = {0.35f, 1.0f, 1.0f, inner};
            sweepSide(i0, i1, 0, 3, lintel, conc, matTex(kTexConcrete), 1.0f / 3.0f, true, &ao2);
        }
        for (int i = i0; i <= i1; ++i) {
            const TrackSample& sm = t.sample(i);
            MeshData& m = secWorld[static_cast<size_t>(sectionOf(t, sm.s, kSections))];
            Vec3 rh = normalize(Vec3{sm.right.x, 0, sm.right.z}), fw = normalize(Vec3{sm.tangent.x, 0, sm.tangent.z}), up{0, 1, 0};
            Vec3 base = sm.pos + up * 0.12f;
            int rel = i - i0;
            bool portal = rel == 0 || i == i1;
            if (rel % 6 == 0 || i == i1) {   // columns between the openings
                SideFrame f = sideFrame(i, 0);
                float halfL = portal ? 0.7f : 0.36f;
                addBox(m, basisAt(f.pos + f.out * 0.4f + up * 2.75f, f.out, up, cross(f.out, up)), {0.4f, 1.8f, halfL}, withAlpha(conc, 0.55f), matTex(kTexConcrete), 63, 1.0f / 3.0f);
                // ceiling rib
                addBox(m, basisAt(base + up * (H - 0.12f - 0.2f), rh, up, cross(rh, up)), {(sm.wallL + sm.wallR) * 0.5f + 0.1f, 0.2f, 0.22f},
                       withAlpha(conc, inner), matTex(kTexConcrete), 63 & ~4u, 1.0f / 3.0f);
            }
            if (rel % 12 == 6) {   // ceiling lamp
                Vec3 lp = base + up * (H - 0.60f);
                addBox(m, basisAt(lp, rh, up, cross(rh, up)), {0.16f, 0.05f, 0.75f}, rgba(1.0f, 0.82f, 0.55f), matEmissive(9.0f));
                addBox(m, basisAt(lp + up * 0.09f, rh, up, cross(rh, up)), {0.20f, 0.04f, 0.8f}, rgba(0.2f, 0.2f, 0.21f), matFlat(0.5f, 0.6f));
                w.lights.push_back({lp - up * 0.25f, Vec3{1.0f, 0.74f, 0.46f} * 46.0f, 19.0f});
                w.glows.push_back({lp - up * 0.08f, Vec3{1.0f, 0.75f, 0.45f} * 3.0f, 0.9f});
            }
            if (rel % 15 == 4) {   // amber signal lights on the mountain wall
                SideFrame f = sideFrame(i, 1);
                Vec3 sp = f.pos - f.out * 0.07f + up * 2.1f;
                addBox(m, basisAt(sp, f.out, up, cross(f.out, up)), {0.07f, 0.14f, 0.14f}, rgba(0.1f, 0.1f, 0.1f), matFlat(0.6f, 0.2f));
                addBox(m, basisAt(sp - f.out * 0.075f, f.out, up, cross(f.out, up)), {0.01f, 0.09f, 0.09f}, rgba(1.0f, 0.55f, 0.08f), matEmissive(14.0f));
                w.glows.push_back({sp - f.out * 0.12f, Vec3{1.0f, 0.5f, 0.06f} * 4.0f, 0.55f});
            }
            if (portal) {   // portal frame with a hazard band
                float dir = rel == 0 ? -1.0f : 1.0f;
                Vec3 c = base + fw * (dir * 0.35f);
                float halfW = (sm.wallL + sm.wallR) * 0.5f + 1.0f;
                Vec3 mid = c + rh * ((sm.wallR - sm.wallL) * 0.5f);
                addBox(m, basisAt(mid + up * (H + 0.3f), rh, up, cross(rh, up)), {halfW, 0.75f, 0.55f}, conc, matTex(kTexConcrete), 63, 1.0f / 3.0f);
                for (int k = 0; k < 14; ++k) {
                    float x0 = -halfW + 2.0f * halfW * static_cast<float>(k) / 14.0f, x1 = x0 + 2.0f * halfW / 14.0f;
                    Rgba hc = (k & 1) ? rgba(0.05f, 0.05f, 0.05f) : rgba(0.95f, 0.72f, 0.05f);
                    Vec3 o = mid + up * (H - 0.38f) + fw * (dir * 0.56f);
                    Vec3 a = o + rh * x0, b = o + rh * x1;
                    if (dir < 0) addQuad(m, a, b, b + up * 0.3f, a + up * 0.3f, hc, matFlat(0.6f)); else addQuad(m, b, a, a + up * 0.3f, b + up * 0.3f, hc, matFlat(0.6f));
                }
            }
        }
        // roof slab over the whole width (track frame; x = right, y = up)
        for (int a = i0; a < i1; a += 18) {
            int b = std::min(a + 18, i1);
            std::vector<SweepFrame> path;
            float wl = 0, wr = 0;
            for (int i = a; i <= b; i += 3) {
                const TrackSample& sm = t.sample(std::min(i, b));
                path.push_back({sm.pos + Vec3{0, 0.12f, 0}, normalize(Vec3{sm.right.x, 0, sm.right.z}), {0, 1, 0}, sm.s / 3.0f, 1.0f});
                wl = sm.wallL; wr = sm.wallR;
            }
            MeshData& m = secWorld[static_cast<size_t>(sectionOf(t, t.sample((a + b) / 2).s, kSections))];
            const std::vector<Vec2> slab = {{-wl - 1.1f, H}, {wr + 1.0f, H}, {wr + 1.0f, H + roofT}, {-wl - 1.1f, H + roofT}};
            size_t v0 = m.v.size();
            addSweep(m, path, slab, true, conc, matTex(kTexConcrete), true, true);
            size_t perSeg = path.size() * 2;
            for (size_t k = 0; k < perSeg; ++k) m.v[v0 + k].a = static_cast<uint8_t>(255.0f * inner);   // underside
            for (size_t k = v0; k < m.v.size(); ++k) m.v[k].u /= 3.0f;
        }
    }

    void buildBarriers() {
        const int N = t.count();
        for (int side = 0; side < 2; ++side) {
            auto typeAt = [&](int i) { return side == 0 ? t.sample(i).typeL : t.sample(i).typeR; };
            int start = 0;
            while (start < N && typeAt(start) == typeAt(start - 1)) ++start;   // begin at a type change
            if (start == N) start = 0;
            int i = start;
            while (i < start + N) {
                WallType wt = typeAt(i);
                int j = i;
                while (j < start + N && typeAt(j) == wt) ++j;
                switch (wt) {
                    case WallType::Guardrail: guardrail(i, j, side); break;
                    case WallType::Concrete: concreteWall(i, j, side); break;
                    case WallType::RockWall: rockWall(i, j, side); break;
                    case WallType::TyreWall: tyreWall(i, j, side); break;
                    default: break;   // gallery sides are built separately
                }
                i = j;
            }
        }
        gallery();
    }

    // ---------------------------------------------------------------- terrain, sea
    void buildTerrain(TerrainField& tf) {
        const float cell = 2.0f;
        w.hCell = cell;
        w.hX0 = tf.lo.x; w.hZ0 = tf.lo.y;
        w.hW = static_cast<int>((tf.hi.x - tf.lo.x) / cell) + 1;
        w.hH = static_cast<int>((tf.hi.y - tf.lo.y) / cell) + 1;
        const int W = w.hW, Hh = w.hH;
        w.heights.assign(static_cast<size_t>(W * Hh), 0.0f);
        std::vector<float> edge(static_cast<size_t>(W * Hh)), dmin(static_cast<size_t>(W * Hh));
        for (int z = 0; z < Hh; ++z)
            for (int x = 0; x < W; ++x) {
                TerrainField::Q q = tf.query(w.hX0 + static_cast<float>(x) * cell, w.hZ0 + static_cast<float>(z) * cell);
                size_t i = static_cast<size_t>(z * W + x);
                w.heights[i] = q.h;
                edge[i] = q.edge;
                dmin[i] = q.dmin;
            }
        auto H = [&](int x, int z) { return w.heights[static_cast<size_t>(std::clamp(z, 0, Hh - 1) * W + std::clamp(x, 0, W - 1))]; };
        auto E = [&](int x, int z) { return edge[static_cast<size_t>(std::clamp(z, 0, Hh - 1) * W + std::clamp(x, 0, W - 1))]; };
        auto vert = [&](MeshData& m, int x, int z, float drop) {
            float e = E(x, z);
            float sink = 0.5f * (1.0f - smoothstep(10.0f, 12.5f, e));   // stay below the track-aligned verge strips
            Vec3 p{w.hX0 + static_cast<float>(x) * cell, H(x, z) - sink - drop, w.hZ0 + static_cast<float>(z) * cell};
            Vec3 n = normalize(Vec3{H(x - 1, z) - H(x + 1, z), 2.0f * cell, H(x, z - 1) - H(x, z + 1)});
            return m.add(p, n, {p.x, p.z}, rgba(saturate(1.0f - e / 9.0f), 0, 0, 1), Mat{});
        };
        const int CH = 32;
        for (int cz = 0; cz * CH < Hh - 1; ++cz)
            for (int cx = 0; cx * CH < W - 1; ++cx) {
                int x0 = cx * CH, z0 = cz * CH, x1 = std::min(x0 + CH, W - 1), z1 = std::min(z0 + CH, Hh - 1);
                float dm = 1e9f;
                for (int z = z0; z <= z1; z += 8)
                    for (int x = x0; x <= x1; x += 8) dm = std::min(dm, dmin[static_cast<size_t>(z * W + x)]);
                int step = dm < 110.0f ? 1 : (dm < 300.0f ? 2 : 4);
                MeshData m;
                int nx = (x1 - x0) / step + 1, nz = (z1 - z0) / step + 1;
                std::vector<uint32_t> idx(static_cast<size_t>(nx * nz), 0xFFFFFFFFu);
                auto get = [&](int ix, int iz) {
                    uint32_t& r = idx[static_cast<size_t>(iz * nx + ix)];
                    if (r == 0xFFFFFFFFu) r = vert(m, x0 + ix * step, z0 + iz * step, 0.0f);
                    return r;
                };
                bool any = false;
                for (int iz = 0; iz + 1 < nz; ++iz)
                    for (int ix = 0; ix + 1 < nx; ++ix) {
                        int gx = x0 + ix * step, gz = z0 + iz * step;
                        float emax = std::max(std::max(E(gx, gz), E(gx + step, gz)), std::max(E(gx, gz + step), E(gx + step, gz + step)));
                        if (emax < 10.5f) continue;   // covered by the road corridor and its verge strips
                        // skip flat sea bed far from the shore
                        float hmax = std::max(std::max(H(gx, gz), H(gx + step, gz)), std::max(H(gx, gz + step), H(gx + step, gz + step)));
                        if (hmax < -6.0f) continue;
                        uint32_t a = get(ix, iz), b = get(ix + 1, iz), c = get(ix, iz + 1), d = get(ix + 1, iz + 1);
                        m.tri(a, c, b);
                        m.tri(b, c, d);
                        any = true;
                    }
                if (!any) continue;
                // skirts along the chunk border hide LOD cracks
                auto skirt = [&](int ax, int az, int bx, int bz) {
                    uint32_t a = vert(m, ax, az, 0.0f), b = vert(m, bx, bz, 0.0f), c = vert(m, bx, bz, 3.0f), d = vert(m, ax, az, 3.0f);
                    m.quad(a, b, c, d);
                    m.quad(a, d, c, b);
                };
                for (int x = x0; x < x1; x += step) { skirt(x, z0, std::min(x + step, x1), z0); skirt(x, z1, std::min(x + step, x1), z1); }
                for (int z = z0; z < z1; z += step) { skirt(x0, z, x0, std::min(z + step, z1)); skirt(x1, z, x1, std::min(z + step, z1)); }
                pushBatch(m, WorldPass::Terrain, true, dm < 260.0f);
            }

        // --- verge strips: track-aligned ground from the barrier line outwards (cut / fill slopes)
        const float offs[] = {0.0f, 0.5f, 1.2f, 2.5f, 4.5f, 7.5f, 11.5f};
        const int NO = static_cast<int>(sizeof(offs) / sizeof(offs[0]));
        const int N = t.count();
        std::vector<MeshData> strips(kSections);
        for (int side = 0; side < 2; ++side) {
            float sign = side == 1 ? 1.0f : -1.0f;
            std::vector<uint32_t> prevRow, row(static_cast<size_t>(NO));
            int prevSec = -1;
            for (int ii = 0; ii <= N; ii += 2) {
                int i = ii % N;
                const TrackSample& sm = t.sample(i);
                int sec = sectionOf(t, sm.s, kSections);
                if (ii == N) sec = kSections - 1;
                MeshData& m = strips[static_cast<size_t>(sec)];
                Vec3 rh = normalize(Vec3{sm.right.x, 0, sm.right.z});
                float wall = side == 1 ? sm.wallR : sm.wallL;
                bool gal = (sm.flags & kFlagGallery) != 0;
                auto makeRow = [&](MeshData& mm, std::vector<uint32_t>& out) {
                    for (int k = 0; k < NO; ++k) {
                        Vec3 p;
                        if (k == 0) p = sm.pos + sm.right * (sign * wall) + sm.up * Track::profileHeight(sm, sign * wall);
                        else {
                            p = sm.pos + rh * (sign * (wall + offs[k]));
                            p.y = tf.query(p.x, p.z).h;
                        }
                        float e = 0.6f;
                        float hx = tf.query(p.x + e, p.z).h - tf.query(p.x - e, p.z).h, hz = tf.query(p.x, p.z + e).h - tf.query(p.x, p.z - e).h;
                        Vec3 n = k == 0 ? sm.up : normalize(Vec3{-hx, 2.0f * e, -hz});
                        float vis = gal && k < 3 ? 0.35f : 1.0f;
                        out[static_cast<size_t>(k)] = mm.add(p, n, {p.x, p.z}, rgba(saturate(1.0f - offs[k] / 9.0f), 0, 0, vis), Mat{});
                    }
                };
                makeRow(m, row);
                if (!prevRow.empty()) {
                    std::vector<uint32_t> prevHere = prevRow;
                    if (sec != prevSec) {   // the previous row lives in another section buffer: rebuild it here
                        int ip = (ii - 2 + N) % N;
                        const TrackSample& sp = t.sample(ip);
                        Vec3 rhp = normalize(Vec3{sp.right.x, 0, sp.right.z});
                        float wallp = side == 1 ? sp.wallR : sp.wallL;
                        for (int k = 0; k < NO; ++k) {
                            Vec3 p;
                            if (k == 0) p = sp.pos + sp.right * (sign * wallp) + sp.up * Track::profileHeight(sp, sign * wallp);
                            else { p = sp.pos + rhp * (sign * (wallp + offs[k])); p.y = tf.query(p.x, p.z).h; }
                            float e = 0.6f;
                            float hx = tf.query(p.x + e, p.z).h - tf.query(p.x - e, p.z).h, hz = tf.query(p.x, p.z + e).h - tf.query(p.x, p.z - e).h;
                            Vec3 n = k == 0 ? sp.up : normalize(Vec3{-hx, 2.0f * e, -hz});
                            prevHere[static_cast<size_t>(k)] = m.add(p, n, {p.x, p.z}, rgba(saturate(1.0f - offs[k] / 9.0f), 0, 0, 1), Mat{});
                        }
                    }
                    for (int k = 0; k + 1 < NO; ++k) {
                        uint32_t a = prevHere[static_cast<size_t>(k)], b = prevHere[static_cast<size_t>(k + 1)], c = row[static_cast<size_t>(k)], d = row[static_cast<size_t>(k + 1)];
                        if (side == 1) { m.tri(a, b, c); m.tri(b, d, c); } else { m.tri(a, c, b); m.tri(b, c, d); }
                    }
                    // outer skirt
                    uint32_t a = prevHere[static_cast<size_t>(NO - 1)], c = row[static_cast<size_t>(NO - 1)];
                    Vec3 pa = m.pos(a), pc = m.pos(c);
                    uint32_t a2 = m.add(pa - Vec3{0, 1.6f, 0}, {0, 1, 0}, {pa.x, pa.z}, rgba(0, 0, 0, 1), Mat{});
                    uint32_t c2 = m.add(pc - Vec3{0, 1.6f, 0}, {0, 1, 0}, {pc.x, pc.z}, rgba(0, 0, 0, 1), Mat{});
                    m.quad(a, c, c2, a2);
                    m.quad(a, a2, c2, c);
                }
                prevRow = row;
                prevSec = sec;
            }
        }
        for (const MeshData& m : strips) pushBatch(m, WorldPass::Terrain, true, true);

        // --- far terrain ring (same field sampled coarsely) and the sea
        {
            MeshData m;
            const float cs = 100.0f;
            const int gx0 = -42, gx1 = 42, gz0 = -42, gz1 = 11;
            int nx = gx1 - gx0 + 1, nz = gz1 - gz0 + 1;
            std::vector<float> hh(static_cast<size_t>(nx * nz));
            for (int z = 0; z < nz; ++z)
                for (int x = 0; x < nx; ++x) hh[static_cast<size_t>(z * nx + x)] = tf.query(static_cast<float>(gx0 + x) * cs, static_cast<float>(gz0 + z) * cs).h;
            auto HH = [&](int x, int z) { return hh[static_cast<size_t>(std::clamp(z, 0, nz - 1) * nx + std::clamp(x, 0, nx - 1))]; };
            std::vector<uint32_t> idx(static_cast<size_t>(nx * nz), 0xFFFFFFFFu);
            auto get = [&](int x, int z) {
                uint32_t& r = idx[static_cast<size_t>(z * nx + x)];
                if (r == 0xFFFFFFFFu) {
                    Vec3 p{static_cast<float>(gx0 + x) * cs, HH(x, z) - 0.8f, static_cast<float>(gz0 + z) * cs};
                    // vertices under the detailed terrain sink well below it, so a coarse cell can never
                    // poke through the fine mesh (it used to show as a flat shelf at the shore)
                    if (p.x > tf.lo.x + 1.0f && p.x < tf.hi.x - 1.0f && p.z > tf.lo.y + 1.0f && p.z < tf.hi.y - 1.0f) p.y -= 9.0f;
                    Vec3 n = normalize(Vec3{HH(x - 1, z) - HH(x + 1, z), 2.0f * cs, HH(x, z - 1) - HH(x, z + 1)});
                    r = m.add(p, n, {p.x, p.z}, rgba(0, 0, 0, 1), Mat{});
                }
                return r;
            };
            for (int z = 0; z + 1 < nz; ++z)
                for (int x = 0; x + 1 < nx; ++x) {
                    float xa = static_cast<float>(gx0 + x) * cs, za = static_cast<float>(gz0 + z) * cs;
                    bool inside = xa >= tf.lo.x + 2.0f && xa + cs <= tf.hi.x - 2.0f && za >= tf.lo.y + 2.0f && za + cs <= tf.hi.y - 2.0f;
                    if (inside) continue;
                    if (std::max(std::max(HH(x, z), HH(x + 1, z)), std::max(HH(x, z + 1), HH(x + 1, z + 1))) < -4.0f) continue;
                    uint32_t a = get(x, z), b = get(x + 1, z), c = get(x, z + 1), d = get(x + 1, z + 1);
                    m.tri(a, c, b);
                    m.tri(b, c, d);
                }
            pushBatch(m, WorldPass::Terrain, false, true);
        }
        {
            MeshData m;
            const float R = 12000.0f;
            Mat mt{};
            uint32_t a = m.add({-R, 0, -R}, {0, 1, 0}, {0, 0}, rgba(1, 1, 1), mt), b = m.add({R, 0, -R}, {0, 1, 0}, {1, 0}, rgba(1, 1, 1), mt);
            uint32_t c = m.add({R, 0, R}, {0, 1, 0}, {1, 1}, rgba(1, 1, 1), mt), d = m.add({-R, 0, R}, {0, 1, 0}, {0, 1}, rgba(1, 1, 1), mt);
            m.quad(a, d, c, b);
            pushBatch(m, WorldPass::Sea, false, true);
        }
    }

    // ---------------------------------------------------------------- vegetation placement
    void placeTrees(TerrainField& tf) {
        Rng rng(seed + 4242u);
        struct Excl { float x, z, r; };
        std::vector<Excl> excl = {{420, 290, 16}, {-150, -105, 30}, {-60, -80, 26}};   // lighthouse, paddock buildings
        const float cellSize = 5.5f;
        const int chunkCells = 32;   // matches the 64 m terrain chunks
        struct Bin { std::vector<TreeInstance> inst[4]; };
        int binsX = (w.hW - 1) / chunkCells + 1, binsZ = (w.hH - 1) / chunkCells + 1;
        std::vector<Bin> bins(static_cast<size_t>(binsX * binsZ));
        float x1 = w.hX0 + static_cast<float>(w.hW - 1) * w.hCell, z1 = w.hZ0 + static_cast<float>(w.hH - 1) * w.hCell;
        for (float gz = w.hZ0 + 4.0f; gz < z1 - 4.0f; gz += cellSize)
            for (float gx = w.hX0 + 4.0f; gx < x1 - 4.0f; gx += cellSize) {
                float x = gx + rng.range(0.0f, cellSize), z = gz + rng.range(0.0f, cellSize);
                float r1 = rng.uniform(), r2 = rng.uniform(), r3 = rng.uniform(), r4 = rng.uniform(), r5 = rng.uniform();
                TerrainField::Q q = tf.query(x, z);
                if (q.edge < 3.2f) continue;                 // never on the road, the verge or the barrier
                if (q.coast < 5.0f || q.h < 1.2f) continue;   // not in the sea
                bool skip = false;
                for (const Excl& e : excl) if (sqr(x - e.x) + sqr(z - e.z) < e.r * e.r) skip = true;
                if (skip) continue;
                float e = 1.5f;
                float gxh = (tf.query(x + e, z).h - tf.query(x - e, z).h) / (2.0f * e), gzh = (tf.query(x, z + e).h - tf.query(x, z - e).h) / (2.0f * e);
                float slope = std::sqrt(gxh * gxh + gzh * gzh);
                float forest = fbm(x * 0.012f, z * 0.012f, 3, seed + 51);
                float density = smoothstep(0.32f, 0.62f, forest) * 0.75f + 0.12f;
                if (q.dmin > 260.0f) density *= 0.55f;       // thinner far away (cheaper, hides nothing important)
                density *= 1.0f - smoothstep(0.55f, 0.95f, slope);
                // keep the sea view from the main straight and the first corner open
                const TrackSample& sm = t.sample(q.sample);
                if ((sm.flags & kFlagStartStraight) && q.lateral > 0.0f && q.edge < 60.0f) density *= 0.25f;
                int type;
                float scale;
                if (r1 < density) {
                    float kind = fbm(x * 0.03f, z * 0.03f, 2, seed + 52);
                    if (q.edge < 7.0f && q.rockSide) { type = 3; scale = 0.7f + 0.8f * r3; }
                    else if (kind > 0.60f && slope < 0.35f) { type = 2; scale = 0.75f + 0.6f * r3; }   // cypress groups
                    else if (kind > 0.42f) { type = 0; scale = 0.8f + 0.55f * r3; }                      // stone pine
                    else { type = 1; scale = 0.75f + 0.6f * r3; }                                        // Aleppo pine
                    if (q.edge < 6.0f && type != 3) continue;   // larger trees keep their crowns off the road
                } else if (r2 < 0.30f * (1.0f - smoothstep(0.9f, 1.3f, slope))) {
                    type = 3; scale = 0.6f + 0.9f * r3;         // shrubs also grow on the steep rock
                } else {
                    continue;
                }
                TreeInstance ti;
                ti.x = x; ti.y = q.h - 0.12f; ti.z = z; ti.scale = scale;
                ti.yaw = r4 * kTwoPi;
                ti.tiltX = (r5 - 0.5f) * 0.14f - gxh * 0.10f;   // lean a little, away from the slope
                ti.tiltZ = (rng.uniform() - 0.5f) * 0.14f - gzh * 0.10f;
                ti.hue = rng.uniform();
                int bx = std::clamp(static_cast<int>((x - w.hX0) / (w.hCell * static_cast<float>(chunkCells))), 0, binsX - 1);
                int bz = std::clamp(static_cast<int>((z - w.hZ0) / (w.hCell * static_cast<float>(chunkCells))), 0, binsZ - 1);
                bins[static_cast<size_t>(bz * binsX + bx)].inst[type].push_back(ti);
            }
        // avenue of cypresses along the outside of the last climb, a classic of coastal roads
        for (int i = 0; i < t.count(); ++i) {
            const TrackSample& sm = t.sample(i);
            (void)sm;
        }
        for (const Bin& b : bins)
            for (int ty = 0; ty < 4; ++ty) {
                if (b.inst[ty].empty()) continue;
                TreeBatch tb;
                tb.type = ty;
                tb.first = static_cast<uint32_t>(w.trees.size());
                tb.count = static_cast<uint32_t>(b.inst[ty].size());
                const TreeType& tt = w.treeTypes[static_cast<size_t>(ty)];
                for (const TreeInstance& ti : b.inst[ty]) {
                    w.trees.push_back(ti);
                    float r = tt.radius * ti.scale * 1.2f;
                    tb.box.add({ti.x - r, ti.y - 1.0f, ti.z - r});
                    tb.box.add({ti.x + r, ti.y + tt.height * ti.scale * 1.1f, ti.z + r});
                }
                w.treeBatches.push_back(tb);
            }
    }
};

}  // namespace

void buildWorld(World& w, const Track& track, uint32_t seed) {
    w = World{};
    // late afternoon sun in the west-south-west, 24 degrees above the horizon (roughly along the gallery axis)
    {
        float az = 163.0f * kDeg2Rad, el = 24.0f * kDeg2Rad;   // azimuth measured like the track heading (+X towards +Z)
        w.sunDir = normalize(Vec3{std::cos(az) * std::cos(el), std::sin(el), std::sin(az) * std::cos(el)});
    }
    Builder b(w, track, seed);
    TerrainField tf(track, seed);
    b.buildRoad();
    b.buildBarriers();
    b.buildTerrain(tf);
    buildProps(w, track, b.secWorld, b.global, seed);
    for (const MeshData& m : b.secRoad) b.pushBatch(m, WorldPass::Road, false, true);
    for (const MeshData& m : b.secWorld) b.pushBatch(m, WorldPass::World, true, true);
    b.pushBatch(b.global, WorldPass::World, true, true);
    buildTreeTypes(w, seed);
    b.placeTrees(tf);
    // vegetation that ray-traced reflections can show: everything within 70 m of the centre line
    {
        const int n = track.count();
        for (size_t i = 0; i < w.trees.size(); ++i) {
            const TreeInstance& tr = w.trees[i];
            float best = 1e30f;
            for (int k = 0; k < n; k += 8) {
                const Vec3& p = track.sample(k).pos;
                best = std::min(best, sqr(p.x - tr.x) + sqr(p.z - tr.z));
            }
            if (best < sqr(70.0f)) w.reflectTrees.push_back(static_cast<uint32_t>(i));
        }
    }
    // mirror planes of the raster puddle reflections: one per group of pools that share a local plane
    for (const WetGroup& g : track.water().groups()) w.wetPlanes.push_back({g.center, g.normal, g.radius});
}

}  // namespace hr
