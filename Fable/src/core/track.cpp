#include "track.h"

#include <cstdio>

namespace hr {

const char* surfaceName(Surface s) {
    switch (s) {
        case Surface::Asphalt: return "ASPHALT";
        case Surface::WetAsphalt: return "WET";
        case Surface::Kerb: return "KERB";
        case Surface::Gravel: return "GRAVEL";
        case Surface::Grass: return "GRASS";
        case Surface::Concrete: return "CONCR";
        default: return "?";
    }
}

namespace {

// ----------------------------------------------------------------------------------------
// Layout description: straight lines and circular arcs. The control polygon generated from it
// feeds a closed uniform cubic B-spline (C2), which is then re-sampled by arc length.
// Heading is measured from +X (east) towards +Z (south); a positive arc angle turns right.
// ----------------------------------------------------------------------------------------
struct Seg {
    char kind;        // 'L' line (a = length), 'A' arc (a = radius, b = angle in degrees)
    float a, b;
    float endH;       // road height at the end of the segment
    float hw;         // asphalt half width
    WallType wl, wr;  // wall types left / right
    float offL, offR; // wall distance beyond the asphalt edge
    float kerbL, kerbR;
    uint8_t flags;
    bool freeLen;     // length solved so that the loop closes
    float crossSlope; // natural terrain rise per metre towards the right (scenery only)
};

constexpr float kStartHeading = 20.0f;
constexpr float kStartHeight = 60.0f;
constexpr WallType GR = WallType::Guardrail, CO = WallType::Concrete, RW = WallType::RockWall,
                   GW = WallType::GalleryWall, GC = WallType::GalleryColumns, TW = WallType::TyreWall;

// clang-format off
const Seg kLayout[] = {
    // kind  a      b      endH   hw    wl  wr  offL offR kerbL kerbR flags                 free
    {'L', 300.0f,   0.0f, 50.0f, 5.75f, CO, GR, 1.9f, 2.6f, 0.0f, 0.0f, kFlagStartStraight, false, -0.13f},  // main straight (after the line)
    {'A', 150.0f, 135.0f, 24.0f, 5.40f, GR, RW, 2.6f, 2.3f, 0.0f, 1.2f, 0,                  false, 0.20f},  // fast downhill sweeper
    {'L',  40.0f,   0.0f, 22.5f, 5.20f, GR, RW, 2.4f, 2.2f, 0.0f, 0.0f, 0,                  false, 0.38f},
    {'L',  90.0f,   0.0f, 21.0f, 5.00f, GC, GW, 0.9f, 0.9f, 0.0f, 0.0f, kFlagGallery,       false, 0.55f},  // sea-side gallery
    {'L',  30.0f,   0.0f, 20.5f, 5.20f, GR, RW, 2.4f, 2.2f, 0.0f, 0.0f, 0,                  false, 0.38f},
    {'A',  62.0f,  58.0f, 19.8f, 5.25f, GR, RW, 2.6f, 2.0f, 0.0f, 1.2f, 0,                  false, 0.34f},  // S-bend 1 (right)
    {'A',  56.0f, -78.0f, 19.4f, 5.25f, GR, RW, 2.0f, 2.6f, 1.2f, 0.0f, 0,                  false, 0.34f},  // S-bend 2 (left)
    {'A',  62.0f,  55.0f, 19.0f, 5.25f, GR, RW, 2.6f, 2.0f, 0.0f, 1.2f, 0,                  false, 0.32f},  // S-bend 3 (right)
    {'L', 215.0f,   0.0f, 16.0f, 5.25f, GR, RW, 2.4f, 2.2f, 0.0f, 0.0f, 0,                  false, 0.28f},  // braking straight
    {'A',  22.0f, 180.0f, 17.5f, 5.50f, TW, CO, 8.0f, 1.7f, 0.0f, 1.3f, kFlagHairpin | kFlagRunoffL, false, 0.14f},  // hairpin (right)
    {'L', 140.0f,   0.0f, 26.5f, 5.20f, RW, GR, 2.2f, 2.4f, 0.0f, 0.0f, 0,                  false, -0.20f},
    {'A',  26.0f,-170.0f, 30.5f, 5.50f, CO, TW, 1.7f, 7.0f, 1.3f, 0.0f, kFlagHairpin | kFlagRunoffR, false, -0.14f},  // second hairpin (left)
    {'L',   0.0f,   0.0f, 44.5f, 5.20f, GR, RW, 2.4f, 2.2f, 0.0f, 0.0f, 0,                  true , 0.20f},
    {'A',  60.0f,  90.0f, 50.0f, 5.25f, GR, RW, 2.6f, 2.0f, 0.0f, 1.2f, 0,                  false, 0.14f},
    {'L',   0.0f,   0.0f, 62.5f, 5.20f, RW, GR, 2.2f, 2.4f, 0.0f, 0.0f, 0,                  true , -0.10f},
    {'A',  55.0f,  90.0f, 65.0f, 5.40f, CO, GR, 2.6f, 2.2f, 0.0f, 1.2f, 0,                  false, -0.12f},
    {'L', 150.0f,   0.0f, kStartHeight, 5.75f, CO, GR, 1.9f, 2.6f, 0.0f, 0.0f, kFlagStartStraight, false, -0.13f},  // straight up to the line
};
// clang-format on
constexpr int kSegCount = static_cast<int>(sizeof(kLayout) / sizeof(kLayout[0]));
constexpr int kSegGallery = 3, kSegHairpin = 9, kSegHairpin2 = 11;

struct Ctrl {
    Vec3 pos;
    float hw, wallL, wallR, kerbL, kerbR, gravelL, gravelR, crossSlope;
    WallType typeL, typeR;
    uint8_t flags;
};

void segEnd(const Seg& sg, float len, float& x, float& z, float& th) {
    if (sg.kind == 'L') {
        x += std::cos(th * kDeg2Rad) * len;
        z += std::sin(th * kDeg2Rad) * len;
    } else {
        float thm = th + sg.b * 0.5f;
        float chord = 2.0f * sg.a * std::sin(std::fabs(sg.b) * kDeg2Rad * 0.5f);
        x += std::cos(thm * kDeg2Rad) * chord;
        z += std::sin(thm * kDeg2Rad) * chord;
        th += sg.b;
    }
}

bool rayTriUV(Vec3 o, Vec3 d, Vec3 a, Vec3 b, Vec3 c, float tMax, float& t, float& u, float& v) {
    Vec3 e1 = b - a, e2 = c - a;
    Vec3 p = cross(d, e2);
    float det = dot(e1, p);
    if (std::fabs(det) < 1e-10f) return false;
    float inv = 1.0f / det;
    Vec3 sv = o - a;
    u = dot(sv, p) * inv;
    if (u < -1e-4f || u > 1.0001f) return false;
    Vec3 q = cross(sv, e1);
    v = dot(d, q) * inv;
    if (v < -1e-4f || u + v > 1.0001f) return false;
    t = dot(e2, q) * inv;
    return t >= 0.0f && t <= tMax;
}

}  // namespace

bool FlatGround::raycast(Vec3 origin, Vec3 dir, float maxT, SurfaceHit& hit) const {
    if (dir.y >= -1e-6f) return false;
    float t = -origin.y / dir.y;
    if (t < 0.0f || t > maxT) return false;
    hit = SurfaceHit{};
    hit.t = t;
    hit.pos = origin + dir * t;
    hit.normal = {0, 1, 0};
    hit.surface = surface;
    hit.s = hit.pos.x;
    hit.d = hit.pos.z;
    if (surface == Surface::WetAsphalt) {            // legacy "wet asphalt" strip: a uniform 3 mm film
        hit.wet = 1.0f;
        hit.waterMm = 3.0f;
    } else if (surface == Surface::Asphalt && hit.pos.x >= waterMin.x && hit.pos.x <= waterMax.x && hit.pos.z >= waterMin.y && hit.pos.z <= waterMax.y) {
        hit.wet = waterMm > 0.0f ? 1.0f : damp;
        hit.waterMm = waterMm;
        if (hit.waterMm > 0.2f || hit.wet > 0.55f) hit.surface = Surface::WetAsphalt;
    }
    return true;
}

bool FlatGround::collideWalls(Vec3 p, int, WallHit& out) const {
    if (!hasWall) return false;
    float d = dot(p - wallPoint, wallNormal);
    if (d >= 0.0f || d < -4.0f) return false;
    out.normal = wallNormal;
    out.depth = -d;
    out.type = WallType::Concrete;
    return true;
}

// ------------------------------------------------------------------------------------------
void Track::build() {
    buildSamples();
    buildSurface();
    buildGrid();
    buildGates();
    water_.build(*this);
}

float Track::gridSlotS(int slot, float halfLength) const {
    return wrapS(length_ - (11.76f + 8.0f * static_cast<float>(slot)) - halfLength);
}
float Track::gridSlotD(int slot) const { return (slot & 1) ? 1.75f : -1.75f; }

void Track::buildSamples() {
    // ---- 1. solve the two free straight lengths so that the loop closes exactly
    float freeLen[kSegCount] = {};
    {
        float x = 0, z = 0, th = kStartHeading;
        Vec2 dirs[2];
        int freeIdx[2] = {-1, -1}, nf = 0;
        for (int i = 0; i < kSegCount; ++i) {
            const Seg& sg = kLayout[i];
            if (sg.freeLen && nf < 2) {
                dirs[nf] = {std::cos(th * kDeg2Rad), std::sin(th * kDeg2Rad)};
                freeIdx[nf++] = i;
                continue;
            }
            segEnd(sg, sg.a, x, z, th);
        }
        // x + a*d0 + b*d1 = 0
        float det = cross(dirs[0], dirs[1]);
        Vec2 e{-x, -z};
        float a = cross(e, dirs[1]) / det;
        float b = cross(dirs[0], e) / det;
        freeLen[freeIdx[0]] = a;
        freeLen[freeIdx[1]] = b;
    }

    // ---- 2. control polygon
    std::vector<Ctrl> ctrl;
    std::vector<int> segFirstCtrl(kSegCount + 1, 0);
    {
        float x = 0, z = 0, th = kStartHeading, h = kStartHeight;
        for (int i = 0; i < kSegCount; ++i) {
            const Seg& sg = kLayout[i];
            segFirstCtrl[static_cast<size_t>(i)] = static_cast<int>(ctrl.size());
            float len = sg.kind == 'L' ? (sg.freeLen ? freeLen[i] : sg.a) : sg.a * std::fabs(sg.b) * kDeg2Rad;
            // parametric positions (0..1, excluding 1: the end point belongs to the next segment)
            std::vector<float> us;
            if (sg.kind == 'L') {
                const float grade[] = {0.0f, 6.0f, 14.0f, 26.0f};
                std::vector<float> dist;
                for (float g : grade) if (g < len * 0.5f) dist.push_back(g);
                float inner0 = dist.back(), inner1 = len - dist.back();
                int nIn = static_cast<int>(std::ceil((inner1 - inner0) / 30.0f));
                for (int k = 1; k < nIn; ++k) dist.push_back(inner0 + (inner1 - inner0) * static_cast<float>(k) / static_cast<float>(nIn));
                for (int k = static_cast<int>(sizeof(grade) / sizeof(grade[0])) - 1; k >= 1; --k)
                    if (grade[k] < len * 0.5f) dist.push_back(len - grade[k]);
                for (float d : dist) us.push_back(d / len);
            } else {
                float stepDeg = std::min(15.0f, 9.0f / sg.a * kRad2Deg);
                int n = std::max(2, static_cast<int>(std::ceil(std::fabs(sg.b) / stepDeg)));
                for (int k = 0; k < n; ++k) us.push_back(static_cast<float>(k) / static_cast<float>(n));
            }
            for (float u : us) {
                Ctrl c;
                float px = x, pz = z;
                if (sg.kind == 'L') {
                    px += std::cos(th * kDeg2Rad) * len * u;
                    pz += std::sin(th * kDeg2Rad) * len * u;
                } else {
                    float ang = sg.b * u;
                    float thm = th + ang * 0.5f;
                    float chord = 2.0f * sg.a * std::sin(std::fabs(ang) * kDeg2Rad * 0.5f);
                    px += std::cos(thm * kDeg2Rad) * chord;
                    pz += std::sin(thm * kDeg2Rad) * chord;
                }
                c.pos = {px, h + (sg.endH - h) * u, pz};
                c.hw = sg.hw;
                c.wallL = sg.hw + sg.offL;
                c.wallR = sg.hw + sg.offR;
                c.kerbL = sg.kerbL;
                c.kerbR = sg.kerbR;
                bool gallery = (sg.flags & kFlagGallery) != 0;
                c.gravelL = gallery ? 0.0f : ((sg.flags & kFlagRunoffL) ? sg.offL - 0.4f : 1.0f);
                c.gravelR = gallery ? 0.0f : ((sg.flags & kFlagRunoffR) ? sg.offR - 0.4f : 1.0f);
                c.crossSlope = sg.crossSlope;
                c.typeL = sg.wl;
                c.typeR = sg.wr;
                c.flags = sg.flags;
                ctrl.push_back(c);
            }
            segEnd(sg, len, x, z, th);
            h = sg.endH;
        }
        segFirstCtrl[static_cast<size_t>(kSegCount)] = static_cast<int>(ctrl.size());
    }
    const int M = static_cast<int>(ctrl.size());
    auto C = [&](int i) -> const Ctrl& { return ctrl[static_cast<size_t>(((i % M) + M) % M)]; };

    // ---- 3. dense evaluation of the closed uniform cubic B-spline, arc-length table
    const int sub = 24;
    auto evalPos = [&](int span, float t) {
        float w[4];
        bsplineBasis(t, w);
        return C(span - 1).pos * w[0] + C(span).pos * w[1] + C(span + 1).pos * w[2] + C(span + 2).pos * w[3];
    };
    std::vector<float> cum(static_cast<size_t>(M * sub + 1), 0.0f);
    {
        Vec3 prev = evalPos(0, 0.0f);
        for (int k = 1; k <= M * sub; ++k) {
            Vec3 p = evalPos(k / sub, static_cast<float>(k % sub) / static_cast<float>(sub));
            cum[static_cast<size_t>(k)] = cum[static_cast<size_t>(k - 1)] + length(p - prev);
            prev = p;
        }
    }
    length_ = cum.back();
    const int N = static_cast<int>(std::lround(length_));
    ds_ = length_ / static_cast<float>(N);
    samples_.assign(static_cast<size_t>(N), TrackSample{});
    std::vector<float> ctrlS(static_cast<size_t>(M + 1), 0.0f);
    for (int k = 0; k <= M; ++k) ctrlS[static_cast<size_t>(k)] = cum[static_cast<size_t>(k * sub)];

    size_t cursor = 0;
    for (int i = 0; i < N; ++i) {
        float s = ds_ * static_cast<float>(i);
        while (cursor + 1 < cum.size() - 1 && cum[cursor + 1] < s) ++cursor;
        float seg = cum[cursor + 1] - cum[cursor];
        float f = seg > 1e-9f ? (s - cum[cursor]) / seg : 0.0f;
        float param = (static_cast<float>(cursor) + f) / static_cast<float>(sub);
        int span = std::min(static_cast<int>(param), M - 1);
        float t = param - static_cast<float>(span);
        float w[4];
        bsplineBasis(t, w);
        const Ctrl* c[4] = {&C(span - 1), &C(span), &C(span + 1), &C(span + 2)};
        TrackSample& sm = samples_[static_cast<size_t>(i)];
        sm.s = s;
        sm.pos = {};
        sm.halfWidth = sm.wallL = sm.wallR = sm.kerbL = sm.kerbR = sm.gravelL = sm.gravelR = sm.crossSlope = 0.0f;
        for (int k = 0; k < 4; ++k) {
            sm.pos += c[k]->pos * w[k];
            sm.halfWidth += c[k]->hw * w[k];
            sm.wallL += c[k]->wallL * w[k];
            sm.wallR += c[k]->wallR * w[k];
            sm.kerbL += c[k]->kerbL * w[k];
            sm.kerbR += c[k]->kerbR * w[k];
            sm.gravelL += c[k]->gravelL * w[k];
            sm.gravelR += c[k]->gravelR * w[k];
            sm.crossSlope += c[k]->crossSlope * w[k];
        }
        // derivative of the basis -> tangent
        float t2 = t * t, it = 1.0f - t;
        float dw[4] = {-0.5f * it * it, 0.5f * (3.0f * t2 - 4.0f * t), 0.5f * (-3.0f * t2 + 2.0f * t + 1.0f), 0.5f * t2};
        Vec3 d{};
        for (int k = 0; k < 4; ++k) d += c[k]->pos * dw[k];
        sm.tangent = normalize(d, {1, 0, 0});
        const Ctrl& near = t < 0.5f ? *c[1] : *c[2];
        sm.typeL = near.typeL;
        sm.typeR = near.typeR;
        sm.flags = near.flags;
        if (sm.kerbL < 0.08f) sm.kerbL = 0.0f;
        if (sm.kerbR < 0.08f) sm.kerbR = 0.0f;
        if (sm.gravelL < 0.05f) sm.gravelL = 0.0f;
        if (sm.gravelR < 0.05f) sm.gravelR = 0.0f;
    }
    segS_.clear();
    for (int k = 0; k <= kSegCount; ++k) segS_.push_back(ctrlS[static_cast<size_t>(segFirstCtrl[static_cast<size_t>(k)])]);
    galleryS0_ = ctrlS[static_cast<size_t>(segFirstCtrl[kSegGallery])];
    galleryS1_ = ctrlS[static_cast<size_t>(segFirstCtrl[kSegGallery + 1])];
    hairpinS_ = ctrlS[static_cast<size_t>(segFirstCtrl[kSegHairpin])];
    hairpin2S_ = ctrlS[static_cast<size_t>(segFirstCtrl[kSegHairpin2])];

    // ---- 4. curvature, bank, frames, driving line
    std::vector<float> curv(static_cast<size_t>(N)), tmp(static_cast<size_t>(N));
    auto heading = [&](int i) { const Vec3& t = sample(i).tangent; return std::atan2(t.z, t.x); };
    for (int i = 0; i < N; ++i) curv[static_cast<size_t>(i)] = wrapAngle(heading(i + 1) - heading(i - 1)) / (2.0f * ds_);
    auto smoothLoop = [&](std::vector<float>& v, int radius, int passes) {
        for (int p = 0; p < passes; ++p) {
            for (int i = 0; i < N; ++i) {
                float sum = 0.0f;
                for (int k = -radius; k <= radius; ++k) sum += v[static_cast<size_t>(wrap(i + k))];
                tmp[static_cast<size_t>(i)] = sum / static_cast<float>(2 * radius + 1);
            }
            v.swap(tmp);
        }
    };
    smoothLoop(curv, 2, 1);
    std::vector<float> wide = curv;
    smoothLoop(wide, 9, 2);
    for (int i = 0; i < N; ++i) {
        TrackSample& sm = samples_[static_cast<size_t>(i)];
        sm.curvature = curv[static_cast<size_t>(i)];
        float bank = clampf(wide[static_cast<size_t>(i)] * 10.0f, -0.075f, 0.075f);
        if (sm.flags & kFlagGallery) bank *= 0.3f;
        sm.bank = bank;
    }
    {   // smooth the bank once more so the gallery damping has no step
        std::vector<float> b(static_cast<size_t>(N));
        for (int i = 0; i < N; ++i) b[static_cast<size_t>(i)] = samples_[static_cast<size_t>(i)].bank;
        smoothLoop(b, 6, 1);
        for (int i = 0; i < N; ++i) samples_[static_cast<size_t>(i)].bank = b[static_cast<size_t>(i)];
    }
    for (int i = 0; i < N; ++i) {
        TrackSample& sm = samples_[static_cast<size_t>(i)];
        Vec3 r0 = normalize(cross(sm.tangent, Vec3{0, 1, 0}), {0, 0, 1});
        Vec3 u0 = cross(r0, sm.tangent);
        sm.right = normalize(r0 * std::cos(sm.bank) - u0 * std::sin(sm.bank));
        sm.up = normalize(cross(sm.right, sm.tangent));
        auto tk = [&](int j) { return std::tanh(wide[static_cast<size_t>(wrap(j))] * 60.0f); };
        float here = tk(i);
        float amp = sm.halfWidth - 1.9f;
        sm.lineOffset = amp * here - 0.55f * amp * (tk(i - 45) + tk(i + 45)) * 0.5f * (1.0f - std::fabs(here));
        bounds_.add(sm.pos + sm.right * sm.wallR);
        bounds_.add(sm.pos - sm.right * sm.wallL);
    }

}

float Track::deltaS(float a, float b) const {
    float d = std::fmod(a - b, length_);
    if (d > length_ * 0.5f) d -= length_;
    if (d <= -length_ * 0.5f) d += length_;
    return d;
}

bool Track::inGallery(float s) const {
    s = wrapS(s);
    return s >= galleryS0_ && s <= galleryS1_;
}

TrackSample Track::frameAt(float s) const {
    s = wrapS(s);
    float f = s / ds_;
    int i = static_cast<int>(f);
    float t = f - static_cast<float>(i);
    const TrackSample& a = sample(i);
    const TrackSample& b = sample(i + 1);
    TrackSample r = t < 0.5f ? a : b;
    r.s = s;
    r.pos = lerp(a.pos, b.pos, t);
    r.tangent = normalize(lerp(a.tangent, b.tangent, t));
    r.right = normalize(lerp(a.right, b.right, t));
    r.up = normalize(cross(r.right, r.tangent));
    r.halfWidth = lerpf(a.halfWidth, b.halfWidth, t);
    r.wallL = lerpf(a.wallL, b.wallL, t);
    r.wallR = lerpf(a.wallR, b.wallR, t);
    r.kerbL = lerpf(a.kerbL, b.kerbL, t);
    r.kerbR = lerpf(a.kerbR, b.kerbR, t);
    r.gravelL = lerpf(a.gravelL, b.gravelL, t);
    r.gravelR = lerpf(a.gravelR, b.gravelR, t);
    r.curvature = lerpf(a.curvature, b.curvature, t);
    r.bank = lerpf(a.bank, b.bank, t);
    r.lineOffset = lerpf(a.lineOffset, b.lineOffset, t);
    return r;
}

Vec3 Track::pointAt(float s, float d, float lift) const {
    TrackSample f = frameAt(s);
    return f.pos + f.right * d + f.up * (profileHeight(f, d) + lift);
}

int Track::nearestSample(Vec3 p, int hint, int window) const {
    int n = count(), best = 0;
    float bd = 1e30f;
    if (hint < 0) {
        for (int i = 0; i < n; ++i) {
            float d = lengthSq(samples_[static_cast<size_t>(i)].pos - p);
            if (d < bd) { bd = d; best = i; }
        }
        return best;
    }
    best = wrap(hint);
    for (int k = -window; k <= window; ++k) {
        int i = wrap(hint + k);
        float d = lengthSq(samples_[static_cast<size_t>(i)].pos - p);
        if (d < bd) { bd = d; best = i; }
    }
    return best;
}

void Track::locate(Vec3 p, int hint, float& sOut, float& dOut) const {
    int i = nearestSample(p, hint);
    const TrackSample& sm = sample(i);
    Vec3 rel = p - sm.pos;
    sOut = wrapS(sm.s + dot(rel, sm.tangent));
    dOut = dot(rel, sm.right);
}

// ------------------------------------------------------------------------------------------
// Cross-section. Stations (left to right): wall, gravel edge, kerb edge, 9 asphalt stations,
// kerb edge, gravel edge, wall. Heights are relative to the banked road plane.
namespace {
struct Section {
    float d[kStations];
    float h[kStations];
};
Section makeSection(const TrackSample& sm) {
    Section sc;
    const bool gallery = (sm.flags & kFlagGallery) != 0;
    const float hw = sm.halfWidth;
    const float kerbH = 0.05f, vergeH = -0.03f, walkH = 0.12f;
    float kl = sm.kerbL, kr = sm.kerbR;
    float gl = std::min(hw + kl + sm.gravelL, sm.wallL - 0.02f);
    float gr = std::min(hw + kr + sm.gravelR, sm.wallR - 0.02f);
    sc.d[0] = -sm.wallL;  sc.d[1] = -gl;  sc.d[2] = -(hw + kl);
    for (int j = 0; j < kInnerStations; ++j)
        sc.d[3 + j] = -hw + 2.0f * hw * static_cast<float>(j) / static_cast<float>(kInnerStations - 1);
    sc.d[kStations - 3] = hw + kr;  sc.d[kStations - 2] = gr;  sc.d[kStations - 1] = sm.wallR;
    for (int j = 0; j < kInnerStations; ++j) sc.h[3 + j] = 0.0f;
    if (gallery) {
        sc.h[0] = sc.h[1] = sc.h[2] = walkH;
        sc.h[kStations - 1] = sc.h[kStations - 2] = sc.h[kStations - 3] = walkH;
    } else {
        sc.h[2] = kl > 0.0f ? kerbH * std::min(1.0f, kl / 0.6f) : 0.0f;
        sc.h[kStations - 3] = kr > 0.0f ? kerbH * std::min(1.0f, kr / 0.6f) : 0.0f;
        sc.h[1] = sc.h[0] = vergeH;
        sc.h[kStations - 2] = sc.h[kStations - 1] = vergeH;
    }
    return sc;
}
Surface stripType(const TrackSample& sm, int strip) {
    const bool gallery = (sm.flags & kFlagGallery) != 0;
    if (strip >= 3 && strip <= kStations - 5) return Surface::Asphalt;
    if (gallery) return Surface::Concrete;
    if (strip == 2) return sm.kerbL > 0.0f ? Surface::Kerb : Surface::Gravel;
    if (strip == kStations - 4) return sm.kerbR > 0.0f ? Surface::Kerb : Surface::Gravel;
    if (strip == 1 || strip == kStations - 3) return Surface::Gravel;
    return Surface::Grass;
}
}  // namespace

float Track::profileHeight(const TrackSample& sm, float d) {
    Section sc = makeSection(sm);
    if (d <= sc.d[0]) return sc.h[0];
    for (int j = 0; j + 1 < kStations; ++j) {
        if (d <= sc.d[j + 1]) {
            float w = sc.d[j + 1] - sc.d[j];
            if (w < 1e-4f) return sc.h[j + 1];
            return lerpf(sc.h[j], sc.h[j + 1], (d - sc.d[j]) / w);
        }
    }
    return sc.h[kStations - 1];
}

void Track::buildSurface() {
    const int N = count();
    surfVerts_.assign(static_cast<size_t>(N * kStations), SurfVertex{});
    for (int i = 0; i < N; ++i) {
        const TrackSample& sm = samples_[static_cast<size_t>(i)];
        Section sc = makeSection(sm);
        for (int j = 0; j < kStations; ++j) {
            SurfVertex& v = surfVerts_[static_cast<size_t>(i * kStations + j)];
            v.pos = sm.pos + sm.right * sc.d[j] + sm.up * sc.h[j];
            v.s = sm.s;
            v.d = sc.d[j];
            v.normal = {};
        }
    }
    surfTris_.clear();
    surfTris_.reserve(static_cast<size_t>(N * (kStations - 1) * 2));
    for (int i = 0; i < N; ++i) {
        int i1 = (i + 1) % N;
        const TrackSample& sm = samples_[static_cast<size_t>(i)];
        for (int k = 0; k + 1 < kStations; ++k) {
            uint32_t a = static_cast<uint32_t>(i * kStations + k), b = a + 1;
            uint32_t c = static_cast<uint32_t>(i1 * kStations + k), d = c + 1;
            Surface type = stripType(sm, k);
            surfTris_.push_back({a, b, c, type});
            surfTris_.push_back({b, d, c, type});
        }
    }
    for (const SurfTri& t : surfTris_) {
        Vec3 n = cross(surfVerts_[t.b].pos - surfVerts_[t.a].pos, surfVerts_[t.c].pos - surfVerts_[t.a].pos);
        // vertical (zero-width) faces must not tilt the shading/contact normals of the road
        if (std::fabs(n.y) < 0.2f * length(n)) continue;
        surfVerts_[t.a].normal += n;
        surfVerts_[t.b].normal += n;
        surfVerts_[t.c].normal += n;
    }
    for (SurfVertex& v : surfVerts_) v.normal = normalize(v.normal, {0, 1, 0});
}

void Track::buildGrid() {
    gridX0_ = bounds_.lo.x - 2.0f;
    gridZ0_ = bounds_.lo.z - 2.0f;
    gridW_ = static_cast<int>((bounds_.hi.x - bounds_.lo.x + 4.0f) / cell_) + 1;
    gridH_ = static_cast<int>((bounds_.hi.z - bounds_.lo.z + 4.0f) / cell_) + 1;
    std::vector<uint32_t> counts(static_cast<size_t>(gridW_ * gridH_ + 1), 0);
    auto cellRange = [&](const SurfTri& t, int& x0, int& x1, int& z0, int& z1) {
        const Vec3 &a = surfVerts_[t.a].pos, &b = surfVerts_[t.b].pos, &c = surfVerts_[t.c].pos;
        float area = std::fabs((b.x - a.x) * (c.z - a.z) - (b.z - a.z) * (c.x - a.x));
        if (area < 1e-4f) return false;   // degenerate in plan (zero-width strip / vertical face)
        x0 = static_cast<int>((std::min({a.x, b.x, c.x}) - gridX0_) / cell_);
        x1 = static_cast<int>((std::max({a.x, b.x, c.x}) - gridX0_) / cell_);
        z0 = static_cast<int>((std::min({a.z, b.z, c.z}) - gridZ0_) / cell_);
        z1 = static_cast<int>((std::max({a.z, b.z, c.z}) - gridZ0_) / cell_);
        x0 = std::clamp(x0, 0, gridW_ - 1); x1 = std::clamp(x1, 0, gridW_ - 1);
        z0 = std::clamp(z0, 0, gridH_ - 1); z1 = std::clamp(z1, 0, gridH_ - 1);
        return true;
    };
    for (int pass = 0; pass < 2; ++pass) {
        if (pass == 1) {
            uint32_t sum = 0;
            for (uint32_t& c : counts) { uint32_t n = c; c = sum; sum += n; }
            cellStart_ = counts;
            cellTris_.assign(sum, 0);
        }
        for (size_t ti = 0; ti < surfTris_.size(); ++ti) {
            int x0, x1, z0, z1;
            if (!cellRange(surfTris_[ti], x0, x1, z0, z1)) continue;
            for (int z = z0; z <= z1; ++z)
                for (int x = x0; x <= x1; ++x) {
                    size_t cidx = static_cast<size_t>(z * gridW_ + x);
                    if (pass == 0) counts[cidx]++;
                    else cellTris_[counts[cidx]++] = static_cast<uint32_t>(ti);
                }
        }
    }
}

bool Track::raycast(Vec3 origin, Vec3 dir, float maxT, SurfaceHit& hit) const {
    Vec3 end = origin + dir * maxT;
    int x0 = static_cast<int>((std::min(origin.x, end.x) - 0.05f - gridX0_) / cell_);
    int x1 = static_cast<int>((std::max(origin.x, end.x) + 0.05f - gridX0_) / cell_);
    int z0 = static_cast<int>((std::min(origin.z, end.z) - 0.05f - gridZ0_) / cell_);
    int z1 = static_cast<int>((std::max(origin.z, end.z) + 0.05f - gridZ0_) / cell_);
    if (x1 < 0 || z1 < 0 || x0 >= gridW_ || z0 >= gridH_) return false;
    x0 = std::max(x0, 0); z0 = std::max(z0, 0);
    x1 = std::min(x1, gridW_ - 1); z1 = std::min(z1, gridH_ - 1);
    float bestT = maxT;
    int bestTri = -1;
    float bu = 0, bv = 0;
    for (int z = z0; z <= z1; ++z)
        for (int x = x0; x <= x1; ++x) {
            size_t c = static_cast<size_t>(z * gridW_ + x);
            for (uint32_t k = cellStart_[c]; k < cellStart_[c + 1]; ++k) {
                const SurfTri& t = surfTris_[cellTris_[k]];
                float tt, u, v;
                if (rayTriUV(origin, dir, surfVerts_[t.a].pos, surfVerts_[t.b].pos, surfVerts_[t.c].pos, bestT, tt, u, v)) {
                    bestT = tt; bestTri = static_cast<int>(cellTris_[k]); bu = u; bv = v;
                }
            }
        }
    if (bestTri < 0) return false;
    const SurfTri& t = surfTris_[static_cast<size_t>(bestTri)];
    const SurfVertex &a = surfVerts_[t.a], &b = surfVerts_[t.b], &c = surfVerts_[t.c];
    float bw = 1.0f - bu - bv;
    hit.t = bestT;
    hit.pos = origin + dir * bestT;
    hit.normal = normalize(a.normal * bw + b.normal * bu + c.normal * bv);
    float sa = a.s, sb = b.s, sc = c.s;   // un-wrap across the start line
    float smax = std::max({sa, sb, sc});
    if (smax - sa > length_ * 0.5f) sa += length_;
    if (smax - sb > length_ * 0.5f) sb += length_;
    if (smax - sc > length_ * 0.5f) sc += length_;
    hit.s = wrapS(sa * bw + sb * bu + sc * bv);
    hit.d = a.d * bw + b.d * bu + c.d * bv;
    hit.surface = t.type;
    hit.wet = 0.0f;
    hit.waterMm = 0.0f;
    hit.bump = 0.0f;
    if (t.type == Surface::Asphalt) {
        water_.query(hit.s, hit.d, hit.waterMm, hit.wet);
        if (hit.waterMm > 0.2f || hit.wet > 0.55f) hit.surface = Surface::WetAsphalt;
    } else if (t.type == Surface::Kerb) {
        // rumble ribs: 0.5 m pitch saw profile, 12 mm high
        float ph = hit.s * 2.0f;
        ph -= std::floor(ph);
        hit.bump = 0.012f * (ph < 0.5f ? ph * 2.0f : 2.0f - ph * 2.0f);
    } else if (t.type == Surface::Gravel || t.type == Surface::Grass) {
        hit.bump = 0.016f * (valueNoise(hit.pos.x * 1.7f, hit.pos.z * 1.7f, 911u) - 0.5f);
    }
    return true;
}

// ------------------------------------------------------------------------------------------
Vec3 Track::wallPoint(int i, bool rightSide) const {
    const TrackSample& sm = sample(i);
    return rightSide ? sm.pos + sm.right * sm.wallR : sm.pos - sm.right * sm.wallL;
}

bool Track::collideWalls(Vec3 p, int hint, WallHit& out) const {
    bool found = false;
    out.depth = 0.0f;
    for (int side = 0; side < 2; ++side) {
        float bestDepth = -1.0f, bestCentre = 1e9f;
        Vec3 bestN{};
        WallType bestType = WallType::Guardrail;
        for (int k = -9; k <= 9; ++k) {
            int j = hint + k;
            Vec3 a = wallPoint(j, side == 1), b = wallPoint(j + 1, side == 1);
            Vec2 dir{b.x - a.x, b.z - a.z};
            float len2 = dot(dir, dir);
            if (len2 < 1e-8f) continue;
            Vec2 rel{p.x - a.x, p.z - a.z};
            float t = dot(rel, dir) / len2;
            if (t < -0.25f || t > 1.25f) continue;
            float len = std::sqrt(len2);
            // inward normal: to the right of travel for the left wall, to the left for the right wall
            Vec2 n = side == 0 ? Vec2{-dir.y / len, dir.x / len} : Vec2{dir.y / len, -dir.x / len};
            float d = dot(rel, n);
            if (d >= 0.0f || d < -4.0f) continue;
            float centre = std::fabs(t - 0.5f);
            if (centre < bestCentre) {
                bestCentre = centre; bestDepth = -d; bestN = {n.x, 0.0f, n.y};
                bestType = side == 0 ? sample(j).typeL : sample(j).typeR;
            }
        }
        if (bestDepth > out.depth) {
            out.depth = bestDepth; out.normal = bestN; out.type = bestType; found = true;
        }
    }
    return found;
}

bool Track::segmentHitsWall(Vec3 a, Vec3 b, int hint, float& tOut) const {
    bool found = false;
    float best = 1.0f;
    Vec2 p{a.x, a.z}, p2{b.x, b.z};
    for (int side = 0; side < 2; ++side)
        for (int k = -40; k <= 40; ++k) {
            Vec3 w0 = wallPoint(hint + k, side == 1), w1 = wallPoint(hint + k + 1, side == 1);
            float t, u;
            if (segSeg2D(p, p2, {w0.x, w0.z}, {w1.x, w1.z}, t, u) && t < best) { best = t; found = true; }
        }
    tOut = best;
    return found;
}

// ------------------------------------------------------------------------------------------
void Track::buildGates() {
    const int N = count();
    const int G = std::max(8, static_cast<int>(std::lround(length_ / 75.0f)));
    gates_.clear();
    for (int g = 0; g < G; ++g) {
        int i = static_cast<int>(std::lround(static_cast<double>(g) * N / G)) % N;
        const TrackSample& sm = samples_[static_cast<size_t>(i)];
        Gate gt;
        gt.center = sm.pos;
        gt.forward = sm.tangent;
        gt.right = sm.right;
        gt.up = sm.up;
        gt.halfWidth = std::max(sm.wallL, sm.wallR) + 1.5f;
        gt.s = sm.s;
        gt.sample = i;
        gates_.push_back(gt);
    }
}

int Track::crossGate(int g, Vec3 p0, Vec3 p1, float* frac) const {
    const Gate& gt = gates_[static_cast<size_t>(g)];
    float d0 = dot(p0 - gt.center, gt.forward), d1 = dot(p1 - gt.center, gt.forward);
    if ((d0 < 0.0f) == (d1 < 0.0f)) return 0;
    float t = d0 / (d0 - d1);
    Vec3 x = p0 + (p1 - p0) * t - gt.center;
    if (std::fabs(dot(x, gt.right)) > gt.halfWidth) return 0;
    if (std::fabs(dot(x, gt.up)) > 5.0f) return 0;
    if (frac) *frac = t;
    return d1 > d0 ? 1 : -1;
}

// ------------------------------------------------------------------------------------------
TrackReport Track::report() const {
    TrackReport r;
    const int N = count();
    r.length = length_;
    float minY = 1e9f, maxY = -1e9f, minW = 1e9f, maxW = 0.0f, maxK = 0.0f;
    r.minFrameDot = 1.0f;
    r.minInnerEdgeMargin = 1e9f;
    for (int i = 0; i < N; ++i) {
        const TrackSample& sm = samples_[static_cast<size_t>(i)];
        minY = std::min(minY, sm.pos.y); maxY = std::max(maxY, sm.pos.y);
        minW = std::min(minW, sm.halfWidth * 2.0f); maxW = std::max(maxW, sm.halfWidth * 2.0f);
        maxK = std::max(maxK, std::fabs(sm.curvature));
        float ty = sm.tangent.y;
        r.maxGrade = std::max(r.maxGrade, std::fabs(ty) / std::sqrt(std::max(1e-6f, 1.0f - ty * ty)));
        r.maxBankDeg = std::max(r.maxBankDeg, std::fabs(sm.bank) * kRad2Deg);
        r.minFrameDot = std::min(r.minFrameDot, dot(sm.up, sample(i + 1).up));
        if (std::fabs(sm.curvature) > 1e-4f) {
            float radius = 1.0f / std::fabs(sm.curvature);
            float inner = sm.curvature > 0.0f ? sm.wallR : sm.wallL;
            r.minInnerEdgeMargin = std::min(r.minInnerEdgeMargin, radius - inner);
        }
        if (sm.flags & kFlagGallery) r.galleryLength += ds_;
    }
    r.minWidth = minW; r.maxWidth = maxW;
    r.elevationRange = maxY - minY;
    r.minRadius = maxK > 0.0f ? 1.0f / maxK : 1e9f;
    {   // longest straight (loop aware)
        int run = 0, best = 0;
        for (int i = 0; i < 2 * N; ++i) {
            if (std::fabs(sample(i).curvature) < 0.0008f) { run++; best = std::max(best, run); }
            else run = 0;
        }
        r.longestStraight = static_cast<float>(std::min(best, N)) * ds_;
    }
    const TrackSample &a = samples_[static_cast<size_t>(N - 1)], &b = samples_[0];
    r.seamPosGap = length(b.pos - a.pos);
    r.seamSpacingError = std::fabs(r.seamPosGap - length(samples_[1].pos - samples_[0].pos));
    r.seamTangentDot = dot(a.tangent, b.tangent);
    r.seamCurvatureJump = std::fabs(a.curvature - b.curvature);
    r.minLegSeparation = 1e9f;
    for (int i = 0; i < N; i += 2)
        for (int j = i + 2; j < N; j += 2) {
            int gap = std::min(j - i, N - (j - i));
            if (gap < 70) continue;
            Vec3 d = samples_[static_cast<size_t>(i)].pos - samples_[static_cast<size_t>(j)].pos;
            r.minLegSeparation = std::min(r.minLegSeparation, std::sqrt(d.x * d.x + d.z * d.z));
        }
    for (int i = 0; i < N; i += 4)
        for (int j = i + 8; j < N; j += 4) {
            if (N - (j - i) < 8) continue;
            const Vec3 &p0 = sample(i).pos, &p1 = sample(i + 4).pos, &q0 = sample(j).pos, &q1 = sample(j + 4).pos;
            float t, u;
            if (segSeg2D({p0.x, p0.z}, {p1.x, p1.z}, {q0.x, q0.z}, {q1.x, q1.z}, t, u)) r.selfIntersections++;
        }
    return r;
}

}  // namespace hr
