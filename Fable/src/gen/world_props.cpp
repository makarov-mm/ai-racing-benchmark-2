// Vegetation meshes, track furniture and buildings. All shapes are built from code.
#include <algorithm>
#include <cmath>
#include <vector>

#include "world_gen.h"

namespace hr {
namespace {

constexpr int kSecCount = 48;

Mat4 frame(Vec3 pos, Vec3 x, Vec3 y) {   // right-handed basis from two axes
    Vec3 z = cross(x, y);
    Mat4 m;
    m.setCol(0, Vec4{x, 0});
    m.setCol(1, Vec4{y, 0});
    m.setCol(2, Vec4{z, 0});
    m.setCol(3, Vec4{pos, 1});
    return m;
}

// ------------------------------------------------------------------------------------------
// Vegetation
// ------------------------------------------------------------------------------------------
const Mat kLeaf{kModeFoliage, 0, 200, 0};
const Mat kBark{kModeBark, 0, 220, 0};

// Noise-displaced ellipsoid ("puff" of foliage) with baked shading towards its underside.
// Normals are taken from the displaced surface, so the lumps catch the light.
void addBlob(MeshData& m, Vec3 c, Vec3 r, int rings, int segs, Rgba col, uint32_t seed, float rough = 0.28f) {
    uint32_t base = static_cast<uint32_t>(m.v.size());
    const int W = segs + 1;
    std::vector<Vec3> pos(static_cast<size_t>((rings + 1) * W)), dir(pos.size());
    for (int i = 0; i <= rings; ++i) {
        float th = kPi * static_cast<float>(i) / static_cast<float>(rings);
        for (int s = 0; s <= segs; ++s) {
            float ph = kTwoPi * static_cast<float>(s % segs) / static_cast<float>(segs);
            Vec3 d{std::sin(th) * std::cos(ph), std::cos(th), std::sin(th) * std::sin(ph)};
            float n = 0.62f * valueNoise(d.x * 2.3f + c.x, d.y * 2.3f + d.z * 2.1f + c.y, seed) +
                      0.38f * valueNoise(d.x * 5.7f + d.y * 1.3f + c.z, d.z * 5.7f - d.y * 2.9f, seed + 11u);
            float k = 1.0f + (n - 0.5f) * 2.0f * rough;
            pos[static_cast<size_t>(i * W + s)] = c + Vec3{d.x * r.x, d.y * r.y, d.z * r.z} * k;
            dir[static_cast<size_t>(i * W + s)] = d;
        }
    }
    auto P = [&](int i, int s) { return pos[static_cast<size_t>(std::clamp(i, 0, rings) * W + ((s % segs) + segs) % segs)]; };
    for (int i = 0; i <= rings; ++i)
        for (int s = 0; s <= segs; ++s) {
            Vec3 d = dir[static_cast<size_t>(i * W + s)];
            Vec3 smooth = normalize(Vec3{d.x / r.x, d.y / r.y + 0.25f / r.y, d.z / r.z});
            Vec3 nn = smooth;
            if (i > 0 && i < rings) {
                Vec3 g = cross(P(i, s + 1) - P(i, s - 1), P(i + 1, s) - P(i - 1, s));
                if (dot(g, smooth) < 0.0f) g = g * -1.0f;
                nn = normalize(normalize(g, smooth) * 0.7f + smooth * 0.3f);
            }
            float tone = 0.82f + 0.36f * valueNoise(d.x * 5.0f + 7.0f, d.z * 5.0f + d.y * 3.0f, seed + 3u);
            float ao = lerpf(0.38f, 1.0f, saturate(0.55f + 0.6f * d.y));
            float th = kPi * static_cast<float>(i) / static_cast<float>(rings), ph = kTwoPi * static_cast<float>(s) / static_cast<float>(segs);
            m.add(pos[static_cast<size_t>(i * W + s)], nn, {ph, th}, withAlpha(scaleRgb(col, tone), ao), kLeaf);
        }
    uint32_t w = static_cast<uint32_t>(W);
    for (uint32_t i = 0; i < static_cast<uint32_t>(rings); ++i)
        for (uint32_t s = 0; s < static_cast<uint32_t>(segs); ++s) {
            uint32_t a = base + i * w + s, b = a + 1, cc = a + w, d = cc + 1;
            m.quad(a, b, d, cc);
        }
}

void trunk(MeshData& m, Vec3 a, Vec3 b, float ra, float rb, int seg) {
    addCylinder(m, a, b, ra, rb, seg, rgba(0.36f, 0.27f, 0.20f), kBark, false, false, 0.6f);
}

// Umbrella (stone) pine: bare leaning trunk, a wide flat crown made of several puffs.
void stonePine(MeshData& m, int lod, uint32_t seed) {
    const Rgba g = rgba(0.20f, 0.34f, 0.15f);
    if (lod == 0) {
        trunk(m, {0, 0, 0}, {0.25f, 3.2f, 0.1f}, 0.30f, 0.24f, 8);
        trunk(m, {0.25f, 3.2f, 0.1f}, {0.1f, 6.4f, -0.1f}, 0.24f, 0.17f, 8);
        trunk(m, {0.2f, 4.6f, 0.0f}, {1.7f, 6.6f, 0.9f}, 0.11f, 0.06f, 5);
        trunk(m, {0.15f, 5.0f, 0.0f}, {-1.5f, 6.7f, -0.8f}, 0.10f, 0.06f, 5);
        trunk(m, {0.15f, 5.3f, 0.0f}, {-0.5f, 6.6f, 1.7f}, 0.09f, 0.05f, 5);
        addBlob(m, {0.1f, 7.65f, -0.1f}, {3.2f, 1.30f, 3.1f}, 8, 14, g, seed, 0.30f);
        addBlob(m, {2.1f, 7.15f, 1.1f}, {2.0f, 1.00f, 1.9f}, 6, 11, scaleRgb(g, 0.92f), seed + 1, 0.32f);
        addBlob(m, {-1.9f, 7.25f, -1.0f}, {2.1f, 1.05f, 2.0f}, 6, 11, scaleRgb(g, 1.06f), seed + 2, 0.32f);
        addBlob(m, {-0.6f, 7.05f, 2.0f}, {1.8f, 0.92f, 1.7f}, 6, 10, scaleRgb(g, 0.98f), seed + 3, 0.32f);
        addBlob(m, {1.0f, 7.2f, -2.1f}, {1.7f, 0.88f, 1.6f}, 6, 10, scaleRgb(g, 1.02f), seed + 4, 0.32f);
    } else {
        trunk(m, {0, 0, 0}, {0.15f, 6.4f, 0.0f}, 0.30f, 0.17f, 4);
        addBlob(m, {0.1f, 7.4f, 0.0f}, {3.7f, 1.45f, 3.6f}, 4, 7, g, seed, 0.22f);
    }
}

// Aleppo pine: slender trunk with irregular clumps of needles, wider low down, open at the top.
void aleppoPine(MeshData& m, int lod, uint32_t seed) {
    const Rgba g = rgba(0.24f, 0.38f, 0.18f);
    Rng rng(seed * 2654435761u + 17u);
    if (lod == 0) {
        trunk(m, {0, 0, 0}, {0.18f, 4.6f, 0.06f}, 0.25f, 0.17f, 7);
        trunk(m, {0.18f, 4.6f, 0.06f}, {0.05f, 9.6f, -0.05f}, 0.17f, 0.05f, 6);
        const int clumps = 10;
        for (int k = 0; k < clumps; ++k) {
            float f = static_cast<float>(k) / static_cast<float>(clumps - 1);     // 0 = lowest
            float y = lerpf(3.0f, 10.1f, f);
            float spread = lerpf(1.9f, 0.25f, f * f);
            float ang = static_cast<float>(k) * 2.4f + rng.range(-0.4f, 0.4f);
            Vec3 c{std::cos(ang) * spread * rng.range(0.55f, 1.0f), y + rng.range(-0.25f, 0.25f), std::sin(ang) * spread * rng.range(0.55f, 1.0f)};
            float rad = lerpf(1.55f, 0.75f, f) * rng.range(0.85f, 1.15f);
            if (k < clumps - 1) trunk(m, {0.1f, y - 0.5f, 0.0f}, c - Vec3{0, rad * 0.25f, 0}, 0.06f, 0.03f, 4);
            addBlob(m, c, {rad, rad * rng.range(0.62f, 0.80f), rad * rng.range(0.9f, 1.1f)}, 6, 10, scaleRgb(g, rng.range(0.88f, 1.12f)), seed + 20u + static_cast<uint32_t>(k), 0.34f);
        }
        addBlob(m, {0.05f, 10.6f, -0.05f}, {0.7f, 0.95f, 0.7f}, 5, 8, scaleRgb(g, 1.1f), seed + 40u, 0.3f);
    } else {
        trunk(m, {0, 0, 0}, {0.1f, 8.6f, 0.0f}, 0.24f, 0.08f, 4);
        addBlob(m, {0.1f, 4.6f, 0.0f}, {2.3f, 1.9f, 2.2f}, 4, 6, g, seed, 0.3f);
        addBlob(m, {0.0f, 7.4f, 0.1f}, {1.7f, 1.8f, 1.6f}, 4, 6, scaleRgb(g, 1.05f), seed + 1, 0.3f);
        addBlob(m, {0.05f, 9.9f, 0.0f}, {0.9f, 1.3f, 0.9f}, 3, 5, scaleRgb(g, 1.1f), seed + 2, 0.25f);
    }
}

// Cypress: a tall, narrow flame of dense foliage.
void cypress(MeshData& m, int lod, uint32_t seed) {
    const Rgba g = rgba(0.13f, 0.24f, 0.13f);
    trunk(m, {0, 0, 0}, {0, 1.4f, 0}, 0.16f, 0.14f, 5);
    const float prof[][2] = {{0.25f, 0.85f}, {0.62f, 1.5f}, {0.86f, 2.6f}, {0.98f, 3.9f}, {1.0f, 5.2f}, {0.94f, 6.5f}, {0.82f, 7.7f}, {0.64f, 8.8f},
                             {0.45f, 9.8f}, {0.26f, 10.6f}, {0.12f, 11.2f}, {0.02f, 11.6f}};
    const int n = static_cast<int>(sizeof(prof) / sizeof(prof[0]));
    const int rows = lod == 0 ? n : 6, seg = lod == 0 ? 12 : 6;
    uint32_t base = static_cast<uint32_t>(m.v.size());
    std::vector<Vec3> pos(static_cast<size_t>(rows * (seg + 1)));
    auto rowProfile = [&](int i, float& r, float& y) {
        float t = static_cast<float>(i) / static_cast<float>(rows - 1) * static_cast<float>(n - 1);
        int k = std::min(static_cast<int>(t), n - 2);
        float u = t - static_cast<float>(k);
        r = lerpf(prof[k][0], prof[k + 1][0], u);
        y = lerpf(prof[k][1], prof[k + 1][1], u);
    };
    for (int i = 0; i < rows; ++i)
        for (int s2 = 0; s2 <= seg; ++s2) {
            float ph = kTwoPi * static_cast<float>(s2 % seg) / static_cast<float>(seg);
            float r, y;
            rowProfile(i, r, y);
            float ns = 0.6f * valueNoise(std::cos(ph) * 1.7f + static_cast<float>(i) * 0.9f, std::sin(ph) * 1.7f, seed) +
                       0.4f * valueNoise(std::cos(ph) * 4.3f + y * 1.1f, std::sin(ph) * 4.3f - y * 0.7f, seed + 5u);
            r *= 0.80f + 0.42f * ns;
            pos[static_cast<size_t>(i * (seg + 1) + s2)] = Vec3{std::cos(ph) * r, y + (ns - 0.5f) * 0.25f, std::sin(ph) * r};
        }
    auto P = [&](int i, int s2) { return pos[static_cast<size_t>(std::clamp(i, 0, rows - 1) * (seg + 1) + ((s2 % seg) + seg) % seg)]; };
    for (int i = 0; i < rows; ++i)
        for (int s2 = 0; s2 <= seg; ++s2) {
            float ph = kTwoPi * static_cast<float>(s2 % seg) / static_cast<float>(seg);
            Vec3 smooth = normalize(Vec3{std::cos(ph), 0.22f, std::sin(ph)});
            Vec3 gr = cross(P(i, s2 + 1) - P(i, s2 - 1), P(i + 1, s2) - P(i - 1, s2));
            if (dot(gr, smooth) < 0.0f) gr = gr * -1.0f;
            Vec3 nn = normalize(normalize(gr, smooth) * 0.65f + smooth * 0.35f);
            Vec3 p = pos[static_cast<size_t>(i * (seg + 1) + s2)];
            float tone = 0.85f + 0.3f * valueNoise(p.x * 3.0f + p.y, p.z * 3.0f - p.y, seed + 9u);
            m.add(p, nn, {ph, p.y}, withAlpha(scaleRgb(g, tone), lerpf(0.5f, 1.0f, static_cast<float>(i) / static_cast<float>(rows - 1))), kLeaf);
        }
    uint32_t w = static_cast<uint32_t>(seg + 1);
    for (uint32_t i = 0; i + 1 < static_cast<uint32_t>(rows); ++i)
        for (uint32_t s2 = 0; s2 < static_cast<uint32_t>(seg); ++s2) {
            uint32_t a = base + i * w + s2, b = a + 1, c = a + w, d = c + 1;
            m.quad(a, c, d, b);
        }
}

void shrub(MeshData& m, int lod, uint32_t seed) {
    const Rgba g = rgba(0.33f, 0.39f, 0.20f);
    if (lod == 0) {
        addBlob(m, {0.0f, 0.55f, 0.0f}, {0.95f, 0.70f, 0.90f}, 6, 9, g, seed, 0.34f);
        addBlob(m, {0.75f, 0.42f, 0.35f}, {0.65f, 0.50f, 0.62f}, 5, 8, scaleRgb(g, 0.9f), seed + 1, 0.34f);
        addBlob(m, {-0.55f, 0.40f, -0.5f}, {0.60f, 0.48f, 0.62f}, 5, 8, scaleRgb(g, 1.1f), seed + 2, 0.34f);
    } else {
        addBlob(m, {0.05f, 0.5f, 0.0f}, {1.25f, 0.72f, 1.15f}, 3, 5, g, seed, 0.25f);
    }
}

// ------------------------------------------------------------------------------------------
// Furniture helpers
// ------------------------------------------------------------------------------------------
struct RoadFrame {
    Vec3 pos, right, fwd, up{0, 1, 0};
    TrackSample sm;
};
RoadFrame roadFrame(const Track& t, float s, float d) {
    RoadFrame f;
    f.sm = t.frameAt(s);
    f.pos = f.sm.pos + f.sm.right * d + f.sm.up * Track::profileHeight(f.sm, d);
    f.right = normalize(Vec3{f.sm.right.x, 0, f.sm.right.z});
    f.fwd = normalize(Vec3{f.sm.tangent.x, 0, f.sm.tangent.z});
    return f;
}

// A flat sign panel centred at c, facing 'normal', with stroke text on it.
void signPanel(MeshData& m, Vec3 c, Vec3 normal, float w, float h, Rgba back, const char* text, float cap, Rgba ink, Rgba border, float weight = 0.16f) {
    Vec3 up{0, 1, 0};
    Vec3 ax = normalize(cross(up, normal));   // text runs left -> right for a viewer in front of the panel
    Vec3 a = c - ax * (w * 0.5f) - up * (h * 0.5f);
    addBox(m, frame(c - normal * 0.02f, ax, up), {w * 0.5f, h * 0.5f, 0.02f}, back, matFlat(0.55f));
    Vec3 o = c + normal * 0.006f;
    const float bw = 0.045f;
    std::vector<Vec2> rect = {{-w * 0.5f + bw, -h * 0.5f + bw}, {w * 0.5f - bw, -h * 0.5f + bw}, {w * 0.5f - bw, h * 0.5f - bw}, {-w * 0.5f + bw, h * 0.5f - bw}, {-w * 0.5f + bw, -h * 0.5f + bw}};
    addPolyline2D(m, rect, bw * 0.5f, o, ax, up, border, matFlat(0.5f));
    if (text && *text) addStrokeText(m, text, o + normal * 0.002f, ax, up, cap, weight, ink, matFlat(0.5f));
    (void)a;
}

void post(MeshData& m, Vec3 base, float h, float r, Rgba col) {
    addCylinder(m, base - Vec3{0, 0.4f, 0}, base + Vec3{0, h, 0}, r, r, 6, col, matFlat(0.5f, 0.7f), false, true, 0.6f);
}

void house(MeshData& m, Vec3 base, float yaw, float w, float d, float h, uint32_t seed) {
    Vec3 ax{std::cos(yaw), 0, std::sin(yaw)}, up{0, 1, 0};
    Mat4 xf = frame(base, ax, up);
    Vec3 az = cross(ax, up);
    Rng rng(seed);
    float tone = rng.range(0.86f, 1.0f);
    Rgba wall = rgba(0.95f * tone, 0.92f * tone, 0.84f * tone);
    if (rng.uniform() < 0.3f) wall = rgba(0.93f, 0.80f, 0.62f);
    // walls (with a deep foundation so the house also sits on a slope)
    addBox(m, xf * translation({0, h * 0.5f - 1.5f, 0}), {w * 0.5f, h * 0.5f + 1.5f, d * 0.5f}, wall, matTex(kTexPlaster), 63 & ~4u, 1.0f / 3.0f, 0.8f);
    // gable roof along the local x axis
    float rh = d * 0.32f, ov = 0.35f;
    Vec3 e0 = base + up * h, ridge0 = e0 + up * rh;
    Vec3 A = e0 - ax * (w * 0.5f + ov) - az * (d * 0.5f + ov), B = e0 + ax * (w * 0.5f + ov) - az * (d * 0.5f + ov);
    Vec3 C = e0 + ax * (w * 0.5f + ov) + az * (d * 0.5f + ov), D = e0 - ax * (w * 0.5f + ov) + az * (d * 0.5f + ov);
    Vec3 R0 = ridge0 - ax * (w * 0.5f + ov), R1 = ridge0 + ax * (w * 0.5f + ov);
    Mat roof = matTex(kTexRoof);
    float ru = (w + 2 * ov) / 2.0f, rv = std::sqrt(rh * rh + sqr(d * 0.5f + ov)) / 2.0f;
    addQuad(m, B, A, R0, R1, rgba(1, 1, 1), roof, ru, rv);   // -z slope
    addQuad(m, D, C, R1, R0, rgba(1, 1, 1), roof, ru, rv);   // +z slope
    addTriFlat(m, A, D, R0, wall, matTex(kTexPlaster));
    addTriFlat(m, C, B, R1, wall, matTex(kTexPlaster));
    // windows and a door (dark, slightly glossy)
    Rgba glass = rgba(0.05f, 0.07f, 0.09f);
    int nwin = std::max(2, static_cast<int>(w / 2.6f));
    for (int side = -1; side <= 1; side += 2)
        for (int k = 0; k < nwin; ++k) {
            float x = -w * 0.5f + w * (static_cast<float>(k) + 0.5f) / static_cast<float>(nwin);
            Vec3 c = base + ax * x + az * (static_cast<float>(side) * (d * 0.5f + 0.01f)) + up * (h * 0.62f);
            Vec3 n = az * static_cast<float>(side);
            Vec3 wx = cross(up, n);
            bool door = side == 1 && k == nwin / 2;
            float hw = door ? 0.5f : 0.45f, hh = door ? 1.05f : 0.6f;
            if (door) c.y = base.y + 1.05f;
            addQuad(m, c - wx * hw - up * hh, c + wx * hw - up * hh, c + wx * hw + up * hh, c - wx * hw + up * hh, door ? rgba(0.20f, 0.12f, 0.08f) : glass, matFlat(door ? 0.6f : 0.12f));
            if (!door) {   // shutters
                Rgba sh = rgba(0.16f, 0.30f, 0.34f);
                addQuad(m, c - wx * (hw + 0.36f) - up * hh, c - wx * (hw + 0.02f) - up * hh, c - wx * (hw + 0.02f) + up * hh, c - wx * (hw + 0.36f) + up * hh, sh, matFlat(0.6f));
                addQuad(m, c + wx * (hw + 0.02f) - up * hh, c + wx * (hw + 0.36f) - up * hh, c + wx * (hw + 0.36f) + up * hh, c + wx * (hw + 0.02f) + up * hh, sh, matFlat(0.6f));
            }
        }
    addBox(m, xf * translation({w * 0.28f, h + rh * 0.75f, d * 0.12f}), {0.28f, 0.6f, 0.28f}, scaleRgb(wall, 0.9f), matTex(kTexPlaster), 63, 1.0f / 3.0f);
}

}  // namespace

// ------------------------------------------------------------------------------------------
void buildTreeTypes(World& w, uint32_t seed) {
    using Fn = void (*)(MeshData&, int, uint32_t);
    const Fn fns[4] = {stonePine, aleppoPine, cypress, shrub};
    const float radius[4] = {4.2f, 3.2f, 1.2f, 1.5f}, height[4] = {9.2f, 10.6f, 11.5f, 1.4f};
    w.treeTypes.assign(4, TreeType{});
    for (int ty = 0; ty < 4; ++ty)
        for (int lod = 0; lod < 2; ++lod) {
            MeshData m;
            fns[ty](m, lod, seed + 700u + static_cast<uint32_t>(ty) * 13u);
            w.treeTypes[static_cast<size_t>(ty)].firstIndex[lod] = static_cast<uint32_t>(w.treeMesh.i.size());
            w.treeTypes[static_cast<size_t>(ty)].indexCount[lod] = static_cast<uint32_t>(m.i.size());
            w.treeTypes[static_cast<size_t>(ty)].radius = radius[ty];
            w.treeTypes[static_cast<size_t>(ty)].height = height[ty];
            w.treeMesh.append(m);
        }
}

void buildProps(World& w, const Track& t, std::vector<MeshData>& sec, MeshData& global, uint32_t seed) {
    const float L = t.totalLength();
    auto S = [&](float s) -> MeshData& { return sec[static_cast<size_t>(sectionOf(t, s, kSecCount))]; };
    const Vec3 up{0, 1, 0};
    const Rgba graphite = rgba(0.10f, 0.105f, 0.115f), white = rgba(0.93f, 0.93f, 0.91f), accent = rgba(0.90f, 0.33f, 0.08f);
    const Mat paintM = matFlat(0.45f, 0.0f), metalM = matFlat(0.4f, 0.8f);

    // ---------------------------------------------------------------- start arch (7 m before the line)
    {
        float sa = L - 7.0f;
        RoadFrame f = roadFrame(t, sa, 0.0f);
        MeshData& m = S(sa);
        float dl = -(f.sm.wallL + 1.5f), dr = f.sm.wallR + 1.5f;
        Vec3 pl = f.pos + f.right * dl, pr = f.pos + f.right * dr;
        pl.y = pr.y = f.pos.y - 0.2f;
        const float towerH = 7.9f, beamY = 6.25f, beamH = 1.35f, beamD = 0.7f;
        for (int k = 0; k < 2; ++k) {
            Vec3 p = k == 0 ? pl : pr;
            float in = k == 0 ? 1.0f : -1.0f;
            addBox(m, frame(p + up * (towerH * 0.5f), f.right, up), {0.5f, towerH * 0.5f, 0.6f}, graphite, paintM, 63, 1.0f, 0.5f);
            addBox(m, frame(p + up * 0.25f, f.right, up), {0.8f, 0.25f, 0.9f}, rgba(0.55f, 0.55f, 0.55f), matTex(kTexConcrete), 63, 0.33f);
            addBox(m, frame(p + up * 4.2f, f.right, up), {0.52f, 0.5f, 0.62f}, accent, paintM);
            // vertical light strips on the inner faces
            addBox(m, frame(p + f.right * (in * 0.51f) + up * 3.3f, f.right, up), {0.015f, 2.4f, 0.07f}, rgba(0.85f, 0.93f, 1.0f), matEmissive(10.0f));
            addBox(m, frame(p + f.right * (in * 0.51f) + up * 3.3f + f.fwd * 0.3f, f.right, up), {0.015f, 2.4f, 0.04f}, rgba(1.0f, 0.55f, 0.2f), matEmissive(8.0f));
        }
        Vec3 mid = (pl + pr) * 0.5f + up * (beamY + beamH * 0.5f);
        float halfSpan = (dr - dl) * 0.5f + 0.5f;
        addBox(m, frame(mid, f.right, up), {halfSpan, beamH * 0.5f, beamD}, graphite, paintM);
        // banner on both faces
        for (int face = 0; face < 2; ++face) {
            Vec3 n = face == 0 ? -f.fwd : f.fwd;
            Vec3 ax = normalize(cross(up, n));
            Vec3 o = mid + n * (beamD + 0.012f);
            addQuad(m, o - ax * (halfSpan - 0.4f) - up * 0.50f, o + ax * (halfSpan - 0.4f) - up * 0.50f, o + ax * (halfSpan - 0.4f) + up * 0.50f,
                    o - ax * (halfSpan - 0.4f) + up * 0.50f, rgba(0.035f, 0.07f, 0.13f), paintM);
            addStrokeText(m, "HALCYON RIDGE", o + n * 0.01f + up * 0.06f, ax, up, 0.56f, 0.17f, white, paintM);
            addStrokeText(m, "START / FINISH", o + n * 0.01f - up * 0.35f - ax * 0.0f, ax, up, 0.13f, 0.16f, accent, paintM);
            addQuad(m, o + n * 0.004f - ax * (halfSpan - 0.4f) - up * 0.50f, o + n * 0.004f - ax * (halfSpan - 1.6f) - up * 0.50f, o + n * 0.004f - ax * (halfSpan - 1.6f) + up * 0.50f,
                    o + n * 0.004f - ax * (halfSpan - 0.4f) + up * 0.50f, accent, paintM);
            addQuad(m, o + n * 0.004f + ax * (halfSpan - 1.6f) - up * 0.50f, o + n * 0.004f + ax * (halfSpan - 0.4f) - up * 0.50f, o + n * 0.004f + ax * (halfSpan - 0.4f) + up * 0.50f,
                    o + n * 0.004f + ax * (halfSpan - 1.6f) + up * 0.50f, accent, paintM);
        }
        // light bars under the beam: these are what streaks across the paint when the car passes below
        for (int k = 0; k < 3; ++k) {
            float z = -0.42f + 0.42f * static_cast<float>(k);
            addBox(m, frame(mid - up * (beamH * 0.5f + 0.03f) + f.fwd * z, f.right, up), {halfSpan - 1.4f, 0.03f, 0.07f},
                   k == 1 ? rgba(1.0f, 0.62f, 0.25f) : rgba(0.9f, 0.96f, 1.0f), matEmissive(k == 1 ? 9.0f : 13.0f));
        }
        // start lights gantry facing the grid
        for (int k = 0; k < 5; ++k) {
            Vec3 c = mid - up * (beamH * 0.5f + 0.42f) + f.right * ((static_cast<float>(k) - 2.0f) * 0.62f) - f.fwd * (beamD + 0.05f);
            addBox(m, frame(c, f.right, up), {0.24f, 0.30f, 0.08f}, rgba(0.03f, 0.03f, 0.03f), paintM);
            Mat lampM = matEmissive(7.0f);
            lampM.m3 = static_cast<uint8_t>(k + 1);   // start-light index: lit by the countdown (see world.frag)
            addCylinder(m, c - f.fwd * 0.081f, c - f.fwd * 0.09f, 0.15f, 0.15f, 12, rgba(0.9f, 0.06f, 0.03f), lampM, false, false);
            addCylinder(m, c - f.fwd * 0.09f, c - f.fwd * 0.0905f, 0.15f, 0.0f, 12, rgba(0.9f, 0.06f, 0.03f), lampM, false, false);
        }
        w.glows.push_back({mid - up * (beamH * 0.5f + 0.1f), Vec3{0.9f, 0.95f, 1.0f} * 1.2f, 1.6f});
    }

    // ---------------------------------------------------------------- pit building, grandstand, banners
    {
        float sb = L - 46.0f;
        RoadFrame f = roadFrame(t, sb, 0.0f);
        MeshData& m = S(sb);
        Vec3 c = f.pos - f.right * (f.sm.wallL + 9.5f);
        c.y = w.heightAt(c.x, c.z) - 0.3f;
        float yTop = std::max(c.y, f.pos.y + 0.5f);
        addBox(m, frame(Vec3{c.x, (yTop + 6.6f + c.y - 3.0f) * 0.5f, c.z}, f.fwd, up), {15.0f, (yTop + 6.6f - c.y + 3.0f) * 0.5f, 4.2f}, white, matTex(kTexPlaster), 63, 0.33f, 0.85f);
        Vec3 face = Vec3{c.x, yTop, c.z} + f.right * 4.22f;
        for (int fl = 0; fl < 2; ++fl) {   // window bands towards the track
            Vec3 o = face + up * (1.9f + 3.2f * static_cast<float>(fl));
            addQuad(m, o - f.fwd * 14.0f - up * 0.75f, o + f.fwd * 14.0f - up * 0.75f, o + f.fwd * 14.0f + up * 0.75f, o - f.fwd * 14.0f + up * 0.75f, rgba(0.04f, 0.06f, 0.08f), matFlat(0.08f, 0.0f));
        }
        addBox(m, frame(Vec3{c.x, yTop + 6.85f, c.z} + f.right * 0.6f, f.fwd, up), {15.6f, 0.14f, 5.2f}, graphite, paintM);
        addBox(m, frame(Vec3{c.x, yTop + 8.4f, c.z} + f.fwd * 9.0f, f.fwd, up), {3.0f, 1.45f, 2.6f}, white, matTex(kTexPlaster), 63, 0.33f);
        addQuad(m, Vec3{c.x, yTop + 8.5f, c.z} + f.fwd * 6.4f + f.right * 2.62f - up * 0.7f, Vec3{c.x, yTop + 8.5f, c.z} + f.fwd * 11.6f + f.right * 2.62f - up * 0.7f,
                Vec3{c.x, yTop + 8.5f, c.z} + f.fwd * 11.6f + f.right * 2.62f + up * 0.7f, Vec3{c.x, yTop + 8.5f, c.z} + f.fwd * 6.4f + f.right * 2.62f + up * 0.7f, rgba(0.04f, 0.06f, 0.08f), matFlat(0.08f));
        post(m, Vec3{c.x, yTop + 9.85f, c.z} + f.fwd * 9.0f, 4.5f, 0.05f, rgba(0.7f, 0.7f, 0.72f));
        addStrokeText(m, "HALCYON RIDGE", face + up * 5.75f + f.right * 0.02f, f.fwd, up, 0.55f, 0.16f, graphite, paintM);
    }
    {   // grandstand after the line
        float s0 = 22.0f, len = 46.0f;
        RoadFrame f = roadFrame(t, s0 + len * 0.5f, 0.0f);
        MeshData& m = S(s0 + len * 0.5f);
        Vec3 base = f.pos - f.right * (f.sm.wallL + 4.0f);
        float ground = w.heightAt(base.x, base.z);
        base.y = std::max(ground, f.pos.y) + 0.2f;
        for (int k = 0; k < 7; ++k) {
            Vec3 c = base - f.right * (0.5f + 0.95f * static_cast<float>(k)) + up * (0.25f + 0.5f * static_cast<float>(k));
            addBox(m, frame(c - up * 1.5f, f.fwd, up), {len * 0.5f, 1.75f, 0.475f}, rgba(0.62f, 0.62f, 0.62f), matTex(kTexConcrete), 63, 0.33f);
            Rgba seat = (k & 1) ? rgba(0.10f, 0.22f, 0.42f) : accent;
            addBox(m, frame(c + up * 0.33f - f.right * 0.1f, f.fwd, up), {len * 0.5f - 0.3f, 0.08f, 0.22f}, seat, paintM);
        }
        Vec3 back = base - f.right * 7.4f;
        for (int k = 0; k < 6; ++k) {
            Vec3 p = back + f.fwd * (-len * 0.5f + len * static_cast<float>(k) / 5.0f) + up * 3.5f;
            post(m, p - up * 3.7f, 8.4f, 0.09f, rgba(0.75f, 0.75f, 0.77f));
        }
        addBox(m, frame(base - f.right * 3.6f + up * 8.3f, f.fwd, normalize(up + f.right * 0.12f)), {len * 0.5f + 0.8f, 0.08f, 4.6f}, white, paintM);
    }
    {   // advertising boards on the fence along the start straight (invented names)
        const char* names[] = {"AVOCET", "PINEA", "SOLMAR", "KORA OIL", "VENTO", "MARE 26"};
        const Rgba cols[] = {rgba(0.86f, 0.30f, 0.07f), rgba(0.08f, 0.33f, 0.25f), rgba(0.07f, 0.20f, 0.45f), rgba(0.85f, 0.70f, 0.08f), rgba(0.75f, 0.75f, 0.78f), rgba(0.55f, 0.07f, 0.10f)};
        int k = 0;
        for (float s = 96.0f; s < 290.0f; s += 31.0f, ++k) {
            RoadFrame f = roadFrame(t, s, 0.0f);
            MeshData& m = S(s);
            Vec3 c = f.pos - f.right * (f.sm.wallL + 0.24f) + up * 1.72f;
            Vec3 n = f.right;   // faces the track
            Vec3 ax = normalize(cross(up, n));
            addQuad(m, c - ax * 4.6f - up * 0.52f, c + ax * 4.6f - up * 0.52f, c + ax * 4.6f + up * 0.52f, c - ax * 4.6f + up * 0.52f, cols[k % 6], paintM);
            addStrokeText(m, names[k % 6], c + n * 0.012f, ax, up, 0.52f, 0.17f, (k % 6) == 3 || (k % 6) == 4 ? graphite : white, paintM);
        }
    }

    // ---------------------------------------------------------------- braking boards 150 / 100 / 50
    {
        const char* label[] = {"150", "100", "50"};
        for (int k = 0; k < 3; ++k) {
            float s = t.hairpinS() - (150.0f - 50.0f * static_cast<float>(k));
            for (int side = 0; side < 2; ++side) {
                RoadFrame f = roadFrame(t, s, 0.0f);
                MeshData& m = S(s);
                float d = side == 0 ? -(f.sm.wallL + 0.9f) : f.sm.wallR + 1.0f;
                Vec3 p = f.pos + f.right * d;
                p.y = std::max(w.heightAt(p.x, p.z), f.pos.y - 0.6f);
                float base = f.pos.y + (side == 1 ? 1.75f : 1.0f);
                post(m, p - f.right * 0.5f, base - p.y + 1.1f, 0.035f, rgba(0.7f, 0.7f, 0.72f));
                post(m, p + f.right * 0.5f, base - p.y + 1.1f, 0.035f, rgba(0.7f, 0.7f, 0.72f));
                signPanel(m, Vec3{p.x, base + 0.55f, p.z} - f.fwd * 0.05f, -f.fwd, 1.5f, 0.95f, white, label[k], 0.56f, graphite, graphite, 0.2f);
            }
        }
    }

    // ---------------------------------------------------------------- chevron boards on the outside of the corners
    {
        struct Run { float s0, s1, step; int side; bool arrowsRight; };
        const Run runs[] = {
            {t.hairpinS() + 6.0f, t.hairpinS() + 62.0f, 9.0f, 0, true},
            {t.hairpin2S() + 6.0f, t.hairpin2S() + 70.0f, 9.5f, 1, false},
            {t.segmentStart(1) + 30.0f, t.segmentStart(1) + 190.0f, 40.0f, 0, true},
            {t.segmentStart(13) + 10.0f, t.segmentStart(13) + 80.0f, 17.0f, 0, true},
            {t.segmentStart(15) + 10.0f, t.segmentStart(15) + 76.0f, 16.0f, 0, true},
            {t.segmentStart(6) + 8.0f, t.segmentStart(6) + 60.0f, 17.0f, 1, false},
        };
        for (const Run& r : runs)
            for (float s = r.s0; s < r.s1; s += r.step) {
                RoadFrame f = roadFrame(t, s, 0.0f);
                MeshData& m = S(s);
                float sign = r.side == 0 ? -1.0f : 1.0f;
                float wall = r.side == 0 ? f.sm.wallL : f.sm.wallR;
                bool tyres = (r.side == 0 ? f.sm.typeL : f.sm.typeR) == WallType::TyreWall;
                Vec3 p = f.pos + f.right * (sign * (wall + (tyres ? 1.5f : 0.75f)));
                float ground = std::max(w.heightAt(p.x, p.z), f.pos.y - 0.8f);
                float y = f.pos.y + (tyres ? 1.35f : 1.55f);
                Vec3 n = normalize(f.right * (-sign) * 0.85f - f.fwd * 0.5f);   // towards the approaching driver
                Vec3 ax = normalize(cross(up, n));
                Vec3 c{p.x, y, p.z};
                post(m, Vec3{p.x, ground, p.z} - ax * 0.7f, y - ground + 0.3f, 0.03f, rgba(0.7f, 0.7f, 0.72f));
                post(m, Vec3{p.x, ground, p.z} + ax * 0.7f, y - ground + 0.3f, 0.03f, rgba(0.7f, 0.7f, 0.72f));
                addBox(m, frame(c - n * 0.02f, ax, up), {0.95f, 0.34f, 0.02f}, rgba(0.85f, 0.08f, 0.05f), matFlat(0.5f));
                for (int k = 0; k < 3; ++k) {
                    float x = (static_cast<float>(k) - 1.0f) * 0.58f;
                    float dir = r.arrowsRight ? 1.0f : -1.0f;
                    // +ax is the viewer's right when standing in front of the panel
                    std::vector<Vec2> ch = {{x - 0.14f * dir, 0.25f}, {x + 0.14f * dir, 0.0f}, {x - 0.14f * dir, -0.25f}};
                    addPolyline2D(m, ch, 0.075f, c + n * 0.004f, ax, up, white, matFlat(0.5f));
                }
            }
    }

    // ---------------------------------------------------------------- street lamps along the start straight
    for (float s = -110.0f; s < 300.0f; s += 46.0f) {
        RoadFrame f = roadFrame(t, s, 0.0f);
        MeshData& m = S(t.wrapS(s));
        Vec3 p = f.pos - f.right * (f.sm.wallL + 1.15f);
        p.y = f.pos.y - 0.3f;
        addCylinder(m, p, p + up * 8.6f, 0.10f, 0.06f, 7, rgba(0.30f, 0.32f, 0.34f), metalM, false, false, 0.6f);
        addCylinder(m, p + up * 8.55f, p + up * 8.85f + f.right * 2.1f, 0.05f, 0.04f, 6, rgba(0.30f, 0.32f, 0.34f), metalM, false, true);
        Vec3 head = p + up * 8.82f + f.right * 2.35f;
        addBox(m, frame(head, f.right, up), {0.38f, 0.06f, 0.14f}, rgba(0.25f, 0.26f, 0.28f), metalM);
        addBox(m, frame(head - up * 0.065f, f.right, up), {0.30f, 0.008f, 0.10f}, rgba(1.0f, 0.93f, 0.8f), matEmissive(3.0f));
    }

    // ---------------------------------------------------------------- road signs
    {
        struct Sign { float s; int side; int kind; const char* text; };
        const Sign signs[] = {
            {t.galleryS0() - 62.0f, 1, 0, "80"}, {t.hairpinS() - 205.0f, 1, 1, ">"}, {t.segmentStart(1) - 70.0f, 1, 1, ">"},
            {t.hairpin2S() - 60.0f, 0, 1, "<"}, {t.segmentStart(5) - 22.0f, 1, 0, "60"}, {t.galleryS0() - 28.0f, 1, 2, ""},
        };
        for (const Sign& sg : signs) {
            RoadFrame f = roadFrame(t, sg.s, 0.0f);
            MeshData& m = S(sg.s);
            float sign = sg.side == 0 ? -1.0f : 1.0f;
            float wall = sg.side == 0 ? f.sm.wallL : f.sm.wallR;
            Vec3 p = f.pos + f.right * (sign * (wall + 0.85f));
            float ground = std::max(w.heightAt(p.x, p.z), f.pos.y - 0.6f);
            float y = f.pos.y + 2.25f;
            Vec3 n = -f.fwd;
            Vec3 ax = normalize(cross(up, n));
            Vec3 c{p.x, y, p.z};
            post(m, Vec3{p.x, ground, p.z}, y - ground + 0.2f, 0.035f, rgba(0.7f, 0.7f, 0.72f));
            Vec3 o = c + n * 0.05f;
            if (sg.kind == 0) {   // round limit sign
                addCylinder(m, o - n * 0.02f, o, 0.42f, 0.42f, 24, rgba(0.82f, 0.07f, 0.05f), matFlat(0.5f), true, true);
                addCylinder(m, o, o + n * 0.004f, 0.32f, 0.32f, 24, white, matFlat(0.5f), false, true);
                addStrokeText(m, sg.text, o + n * 0.008f, ax, up, 0.30f, 0.2f, graphite, matFlat(0.5f));
            } else if (sg.kind == 1) {   // warning triangle with a bend arrow
                std::vector<Vec2> tri = {{-0.48f, -0.30f}, {0.48f, -0.30f}, {0.0f, 0.52f}, {-0.48f, -0.30f}};
                Vec3 A = o + ax * -0.48f + up * -0.30f, B = o + ax * 0.48f + up * -0.30f, C = o + up * 0.52f;
                addTriFlat(m, A, B, C, white, matFlat(0.5f));
                addTriFlat(m, B, A, C, rgba(0.6f, 0.6f, 0.6f), matFlat(0.5f));
                addPolyline2D(m, tri, 0.045f, o + n * 0.004f, ax, up, rgba(0.82f, 0.07f, 0.05f), matFlat(0.5f));
                float dir = sg.text[0] == '>' ? 1.0f : -1.0f;
                std::vector<Vec2> bend = {{0.0f, -0.20f}, {0.0f, 0.0f}, {0.13f * dir, 0.16f}};
                addPolyline2D(m, bend, 0.04f, o + n * 0.006f, ax, up, graphite, matFlat(0.5f));
            } else {   // "lights on" square before the gallery
                addBox(m, frame(o - n * 0.02f, ax, up), {0.36f, 0.36f, 0.02f}, rgba(0.07f, 0.22f, 0.55f), matFlat(0.5f));
                addCylinder(m, o, o + n * 0.004f, 0.14f, 0.14f, 16, white, matFlat(0.5f), false, true);
                for (int k = 0; k < 5; ++k) {
                    float a = (static_cast<float>(k) - 2.0f) * 0.42f;
                    std::vector<Vec2> ray = {{std::sin(a) * 0.18f, std::cos(a) * 0.18f}, {std::sin(a) * 0.28f, std::cos(a) * 0.28f}};
                    addPolyline2D(m, ray, 0.018f, o + n * 0.006f, ax, up, white, matFlat(0.5f));
                }
            }
        }
    }

    // ---------------------------------------------------------------- marker posts along the guard rails
    for (float s = 12.0f; s < L; s += 50.0f)
        for (int side = 0; side < 2; ++side) {
            RoadFrame f = roadFrame(t, s, 0.0f);
            if ((side == 0 ? f.sm.typeL : f.sm.typeR) != WallType::Guardrail) continue;
            float sign = side == 0 ? -1.0f : 1.0f;
            float wall = side == 0 ? f.sm.wallL : f.sm.wallR;
            Vec3 p = f.pos + f.right * (sign * (wall - 0.35f));
            p.y = f.pos.y - 0.05f;
            MeshData& m = S(s);
            addBox(m, frame(p + up * 0.5f, f.right, up), {0.05f, 0.5f, 0.035f}, white, matFlat(0.5f), 63, 1.0f, 0.6f);
            addBox(m, frame(p + up * 0.86f, f.right, up), {0.052f, 0.07f, 0.037f}, graphite, matFlat(0.5f));
            addBox(m, frame(p + up * 0.86f - f.fwd * 0.038f, f.right, up), {0.03f, 0.05f, 0.003f}, side == 1 ? rgba(1.0f, 0.3f, 0.1f) : rgba(1, 1, 0.9f), Mat{kModeReflector, 0, 128, 0});
        }

    // ---------------------------------------------------------------- poles and cables along the last climb
    {
        float s0 = t.segmentStart(14) + 12.0f, s1 = t.segmentStart(15) - 6.0f;
        std::vector<Vec3> tops;
        std::vector<Vec3> arms;
        for (float s = s0; s < s1; s += 38.0f) {
            RoadFrame f = roadFrame(t, s, 0.0f);
            MeshData& m = S(s);
            Vec3 p = f.pos + f.right * (f.sm.wallR + 4.0f);
            p.y = w.heightAt(p.x, p.z) - 0.3f;
            float h = std::max(9.0f, f.pos.y + 8.0f - p.y);
            addCylinder(m, p, p + up * h, 0.14f, 0.10f, 7, rgba(0.30f, 0.23f, 0.17f), kBark, false, true, 0.6f);
            addBox(m, frame(p + up * (h - 0.5f), f.right, up), {0.9f, 0.05f, 0.05f}, rgba(0.30f, 0.23f, 0.17f), kBark);
            for (int k = -1; k <= 1; ++k) addCylinder(m, p + up * (h - 0.45f) + f.right * (0.75f * static_cast<float>(k)), p + up * (h - 0.33f) + f.right * (0.75f * static_cast<float>(k)), 0.03f, 0.03f, 5,
                                                      rgba(0.8f, 0.82f, 0.85f), matFlat(0.3f), false, true);
            tops.push_back(p + up * (h - 0.33f));
            arms.push_back(f.right);
        }
        for (size_t k = 0; k + 1 < tops.size(); ++k)
            for (int c = -1; c <= 1; ++c) {
                Vec3 a = tops[k] + arms[k] * (0.75f * static_cast<float>(c)), b = tops[k + 1] + arms[k + 1] * (0.75f * static_cast<float>(c));
                const int segs = 9;
                Vec3 prev = a;
                for (int i = 1; i <= segs; ++i) {
                    float u = static_cast<float>(i) / static_cast<float>(segs);
                    Vec3 q = lerp(a, b, u) - up * (1.1f * 4.0f * u * (1.0f - u));
                    addCylinder(global, prev, q, 0.012f, 0.012f, 4, rgba(0.05f, 0.05f, 0.05f), matFlat(0.6f), false, false);
                    prev = q;
                }
            }
    }

    // ---------------------------------------------------------------- lighthouse on the headland
    {
        Vec3 b{420.0f, 0.0f, 290.0f};
        b.y = w.heightAt(b.x, b.z) - 0.5f;
        Mat4 xf = translation(b);
        std::vector<Vec2> prof = {{3.3f, -2.0f}, {3.3f, 0.6f}, {3.0f, 0.6f}, {2.75f, 6.0f}, {2.6f, 9.0f}, {2.25f, 16.0f}, {3.0f, 16.0f}, {3.0f, 16.35f}, {1.5f, 16.35f},
                                  {1.5f, 16.9f}, {1.45f, 19.0f}, {1.9f, 19.0f}, {1.0f, 20.3f}, {0.12f, 20.9f}, {0.1f, 22.2f}};
        std::vector<uint8_t> sharp(prof.size(), 1);
        sharp[3] = sharp[4] = 0;
        std::vector<Rgba> cols(prof.size(), white);
        cols[3] = cols[4] = rgba(0.80f, 0.12f, 0.08f);
        cols[9] = rgba(1.0f, 0.9f, 0.6f);
        cols[10] = rgba(1.0f, 0.9f, 0.6f);
        cols[11] = cols[12] = cols[13] = cols[14] = rgba(0.75f, 0.12f, 0.08f);
        std::vector<Mat> mats(prof.size(), matFlat(0.7f));
        mats[9] = mats[10] = matEmissive(2.2f);
        addLathe(global, xf, prof, 20, white, matFlat(0.7f), &sharp, false, &cols, &mats);
        addBox(global, translation(b + Vec3{4.6f, 1.0f, 1.0f}), {2.6f, 3.0f, 2.2f}, white, matTex(kTexPlaster), 63, 0.33f);
        addQuad(global, b + Vec3{2.0f, 4.0f, -1.2f}, b + Vec3{7.2f, 4.0f, -1.2f}, b + Vec3{7.2f, 5.1f, 1.0f}, b + Vec3{2.0f, 5.1f, 1.0f}, rgba(1, 1, 1), matTex(kTexRoof), 2.6f, 1.2f);
        addQuad(global, b + Vec3{7.2f, 4.0f, 3.2f}, b + Vec3{2.0f, 4.0f, 3.2f}, b + Vec3{2.0f, 5.1f, 1.0f}, b + Vec3{7.2f, 5.1f, 1.0f}, rgba(1, 1, 1), matTex(kTexRoof), 2.6f, 1.2f);
        w.glows.push_back({b + Vec3{0, 17.7f, 0}, Vec3{1.0f, 0.9f, 0.6f} * 2.0f, 2.2f});
    }

    // ---------------------------------------------------------------- hillside houses
    {
        Rng rng(seed + 333u);
        const float spots[][2] = {{95, 215}, {150, 240}, {60, 270}, {-150, 175}, {-190, 215}, {-110, 230}, {-20, 120}, {40, 60},
                                  {-240, -175}, {-290, -120}, {120, -190}, {210, -160}, {330, -70}, {-420, 60}, {-460, 240}, {-400, 330},
                                  {180, 330}, {-60, 300}};
        int placed = 0;
        for (const auto& sp : spots) {
            for (int tries = 0; tries < 6; ++tries) {
                float x = sp[0] + rng.range(-22.0f, 22.0f), z = sp[1] + rng.range(-22.0f, 22.0f);
                int ns = t.nearestSample({x, 0, z}, -1);
                const TrackSample& sm = t.sample(ns);
                float dist = std::sqrt(sqr(x - sm.pos.x) + sqr(z - sm.pos.z));
                if (dist < 34.0f) continue;
                float h0 = w.heightAt(x, z);
                if (h0 < 4.0f) continue;
                float slope = std::max(std::fabs(w.heightAt(x + 4, z) - w.heightAt(x - 4, z)), std::fabs(w.heightAt(x, z + 4) - w.heightAt(x, z - 4))) / 8.0f;
                if (slope > 0.45f) continue;
                float hw = rng.range(7.0f, 11.0f), hd = rng.range(5.5f, 7.5f), hh = rng.uniform() < 0.4f ? 5.6f : 3.2f;
                float lowest = std::min(std::min(w.heightAt(x + 4, z + 3), w.heightAt(x - 4, z + 3)), std::min(w.heightAt(x + 4, z - 3), w.heightAt(x - 4, z - 3)));
                house(global, {x, std::max(h0, lowest + 0.6f), z}, rng.range(0.0f, kTwoPi), hw, hd, hh, seed + 50u + static_cast<uint32_t>(placed));
                ++placed;
                break;
            }
        }
    }
}

}  // namespace hr
