// Shared vertex format and small procedural-mesh toolkit (boxes, cylinders, lathes, sweeps, text).
#pragma once
#include <cstdint>
#include <vector>

#include "../core/font.h"
#include "../core/math.h"

namespace hr {

// 32 bytes; one layout for the world, the road, the terrain, vegetation and the car.
struct Vertex {
    float px, py, pz;
    int8_t nx, ny, nz, nw;      // SNORM8 normal
    float u, v;
    uint8_t r, g, b, a;         // sRGB tint, a = ambient occlusion / sky visibility
    uint8_t m0, m1, m2, m3;     // material parameters, meaning depends on the shader (see shaders/common.glsl)
};
static_assert(sizeof(Vertex) == 32, "Vertex must stay 32 bytes");

struct Rgba {
    uint8_t r = 255, g = 255, b = 255, a = 255;
};
inline Rgba rgba(float r, float g, float b, float a = 1.0f) {
    auto q = [](float v) { return static_cast<uint8_t>(clampf(v, 0.0f, 1.0f) * 255.0f + 0.5f); };
    return {q(r), q(g), q(b), q(a)};
}
inline Rgba withAlpha(Rgba c, float a) { c.a = static_cast<uint8_t>(clampf(a, 0.0f, 1.0f) * 255.0f + 0.5f); return c; }
inline Rgba scaleRgb(Rgba c, float s) {
    auto q = [s](uint8_t v) { return static_cast<uint8_t>(clampf(static_cast<float>(v) * s, 0.0f, 255.0f)); };
    return {q(c.r), q(c.g), q(c.b), c.a};
}

struct Mat {
    uint8_t m0 = 0, m1 = 0, m2 = 128, m3 = 0;
};
inline uint8_t u8(float v) { return static_cast<uint8_t>(clampf(v, 0.0f, 1.0f) * 255.0f + 0.5f); }

// ---- world shader modes (Vertex::m0), kept in sync with shaders/world.frag
enum WorldMode : uint8_t {
    kModeTextured = 0,   // m1 = texture layer, m2 = roughness scale, m3 = metallic
    kModeTriplanar = 1,  // m1 = texture layer, world-space projection
    kModeFlat = 2,       // untextured: tint is the albedo, m2 = roughness, m3 = metallic
    kModeEmissive = 3,   // m2 = strength
    kModeFence = 4,      // wire mesh, alpha tested pattern
    kModeReflector = 5,  // retro-reflector
    kModeFoliage = 6,    // leaves / needles
    kModeBark = 7,
};
// texture array layers
enum TexLayer : uint8_t { kTexAsphalt = 0, kTexConcrete, kTexRock, kTexGrass, kTexGravel, kTexSand, kTexPlaster, kTexRoof, kTexCount };

inline Mat matTex(TexLayer layer, float rough = 1.0f, float metal = 0.0f) { return {kModeTextured, static_cast<uint8_t>(layer), u8(rough * 0.5f), u8(metal)}; }
inline Mat matTri(TexLayer layer, float rough = 1.0f) { return {kModeTriplanar, static_cast<uint8_t>(layer), u8(rough * 0.5f), 0}; }
inline Mat matFlat(float rough, float metal = 0.0f) { return {kModeFlat, 0, u8(rough), u8(metal)}; }
inline Mat matEmissive(float strength) { return {kModeEmissive, 0, u8(strength / 16.0f), 0}; }

struct MeshData {
    std::vector<Vertex> v;
    std::vector<uint32_t> i;

    uint32_t add(Vec3 p, Vec3 n, Vec2 uv, Rgba c, Mat m) {
        Vertex x;
        x.px = p.x; x.py = p.y; x.pz = p.z;
        x.nx = static_cast<int8_t>(clampf(n.x, -1.0f, 1.0f) * 127.0f);
        x.ny = static_cast<int8_t>(clampf(n.y, -1.0f, 1.0f) * 127.0f);
        x.nz = static_cast<int8_t>(clampf(n.z, -1.0f, 1.0f) * 127.0f);
        x.nw = 0;
        x.u = uv.x; x.v = uv.y;
        x.r = c.r; x.g = c.g; x.b = c.b; x.a = c.a;
        x.m0 = m.m0; x.m1 = m.m1; x.m2 = m.m2; x.m3 = m.m3;
        v.push_back(x);
        return static_cast<uint32_t>(v.size() - 1);
    }
    void tri(uint32_t a, uint32_t b, uint32_t c) { i.push_back(a); i.push_back(b); i.push_back(c); }
    void quad(uint32_t a, uint32_t b, uint32_t c, uint32_t d) { tri(a, b, c); tri(a, c, d); }   // a,b,c,d counter-clockwise
    Vec3 pos(uint32_t k) const { return {v[k].px, v[k].py, v[k].pz}; }
    void append(const MeshData& o, const Mat4* xf = nullptr) {
        uint32_t base = static_cast<uint32_t>(v.size());
        for (Vertex x : o.v) {
            if (xf) {
                Vec3 p = transformPoint(*xf, {x.px, x.py, x.pz});
                Vec3 n = normalize(transformDir(*xf, {static_cast<float>(x.nx), static_cast<float>(x.ny), static_cast<float>(x.nz)}));
                x.px = p.x; x.py = p.y; x.pz = p.z;
                x.nx = static_cast<int8_t>(n.x * 127.0f); x.ny = static_cast<int8_t>(n.y * 127.0f); x.nz = static_cast<int8_t>(n.z * 127.0f);
            }
            v.push_back(x);
        }
        for (uint32_t k : o.i) i.push_back(base + k);
    }
    Aabb bounds(size_t firstIndex, size_t count) const {
        Aabb b;
        for (size_t k = firstIndex; k < firstIndex + count; ++k) b.add(pos(i[k]));
        return b;
    }
    void clear() { v.clear(); i.clear(); }
};

// A flat quad a,b,c,d (counter-clockwise seen from the front), uv spans [0,uvs] x [0,uvt].
inline void addQuad(MeshData& m, Vec3 a, Vec3 b, Vec3 c, Vec3 d, Rgba col, Mat mat, float uvs = 1.0f, float uvt = 1.0f) {
    Vec3 n = normalize(cross(b - a, d - a));
    uint32_t i0 = m.add(a, n, {0, 0}, col, mat), i1 = m.add(b, n, {uvs, 0}, col, mat);
    uint32_t i2 = m.add(c, n, {uvs, uvt}, col, mat), i3 = m.add(d, n, {0, uvt}, col, mat);
    m.quad(i0, i1, i2, i3);
}
inline void addTriFlat(MeshData& m, Vec3 a, Vec3 b, Vec3 c, Rgba col, Mat mat) {
    Vec3 n = normalize(cross(b - a, c - a));
    uint32_t i0 = m.add(a, n, {0, 0}, col, mat), i1 = m.add(b, n, {1, 0}, col, mat), i2 = m.add(c, n, {0, 1}, col, mat);
    m.tri(i0, i1, i2);
}

// Oriented box. 'faces' bit mask: 1 +X, 2 -X, 4 +Y, 8 -Y, 16 +Z, 32 -Z. uvScale = texture repeats per metre.
inline void addBox(MeshData& m, const Mat4& xf, Vec3 h, Rgba col, Mat mat, uint32_t faces = 63, float uvScale = 1.0f, float aoBottom = 1.0f) {
    const Vec3 ax[3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    for (int f = 0; f < 6; ++f) {
        if (!(faces & (1u << f))) continue;
        int a = f / 2;
        float sgn = (f & 1) ? -1.0f : 1.0f;
        int b = (a + 1) % 3, c = (a + 2) % 3;
        Vec3 n = ax[a] * sgn, ub = ax[b], uc = ax[c] * sgn;   // n = ub x uc
        float hb = h[b], hc = h[c];
        Vec3 ctr = n * h[a];
        Vec3 p[4] = {ctr - ub * hb - uc * hc, ctr + ub * hb - uc * hc, ctr + ub * hb + uc * hc, ctr - ub * hb + uc * hc};
        Vec3 wn = normalize(transformDir(xf, n));
        uint32_t idx[4];
        const Vec2 uv[4] = {{0, 0}, {2 * hb * uvScale, 0}, {2 * hb * uvScale, 2 * hc * uvScale}, {0, 2 * hc * uvScale}};
        for (int k = 0; k < 4; ++k) {
            Rgba cc = col;
            if (aoBottom < 1.0f) {   // darken towards the base (contact shading baked into vertices)
                float t = (p[k].y + h.y) / std::max(2.0f * h.y, 1e-4f);
                cc.a = static_cast<uint8_t>(static_cast<float>(col.a) * lerpf(aoBottom, 1.0f, saturate(t * 2.5f)));
            }
            idx[k] = m.add(transformPoint(xf, p[k]), wn, uv[k], cc, mat);
        }
        m.quad(idx[0], idx[1], idx[2], idx[3]);
    }
}
inline void addBoxAt(MeshData& m, Vec3 center, Vec3 half, Rgba col, Mat mat, uint32_t faces = 63, float uvScale = 1.0f, float aoBottom = 1.0f) {
    addBox(m, translation(center), half, col, mat, faces, uvScale, aoBottom);
}

// Cylinder / cone between two points, smooth side normals.
inline void addCylinder(MeshData& m, Vec3 a, Vec3 b, float ra, float rb, int seg, Rgba col, Mat mat, bool capA = false, bool capB = true,
                        float aoA = 1.0f) {
    Vec3 axis = normalize(b - a);
    Vec3 u = anyPerp(axis), w = cross(axis, u);
    float len = length(b - a);
    float slope = (ra - rb) / std::max(len, 1e-5f);
    uint32_t base = static_cast<uint32_t>(m.v.size());
    for (int k = 0; k <= seg; ++k) {
        float ang = kTwoPi * static_cast<float>(k) / static_cast<float>(seg);
        Vec3 dir = u * std::cos(ang) + w * std::sin(ang);
        Vec3 n = normalize(dir + axis * slope);
        float uu = static_cast<float>(k) / static_cast<float>(seg) * kTwoPi * std::max(ra, rb);
        Rgba ca = col;
        ca.a = static_cast<uint8_t>(static_cast<float>(col.a) * aoA);
        m.add(a + dir * ra, n, {uu, 0}, ca, mat);
        m.add(b + dir * rb, n, {uu, len}, col, mat);
    }
    for (int k = 0; k < seg; ++k) {
        uint32_t i0 = base + static_cast<uint32_t>(k) * 2;
        m.quad(i0, i0 + 2, i0 + 3, i0 + 1);
    }
    for (int cap = 0; cap < 2; ++cap) {
        if (!(cap == 0 ? capA : capB)) continue;
        Vec3 c = cap == 0 ? a : b;
        float r = cap == 0 ? ra : rb;
        Vec3 n = cap == 0 ? -axis : axis;
        uint32_t ci = m.add(c, n, {0.5f, 0.5f}, col, mat);
        uint32_t first = static_cast<uint32_t>(m.v.size());
        for (int k = 0; k <= seg; ++k) {
            float ang = kTwoPi * static_cast<float>(k) / static_cast<float>(seg);
            Vec3 dir = u * std::cos(ang) + w * std::sin(ang);
            m.add(c + dir * r, n, {0.5f + 0.5f * std::cos(ang), 0.5f + 0.5f * std::sin(ang)}, col, mat);
        }
        for (int k = 0; k < seg; ++k) {
            if (cap == 0) m.tri(ci, first + static_cast<uint32_t>(k) + 1, first + static_cast<uint32_t>(k));
            else m.tri(ci, first + static_cast<uint32_t>(k), first + static_cast<uint32_t>(k) + 1);
        }
    }
}

// Surface of revolution around the local +Y axis. profile = (radius, height) from bottom to top,
// outward side on the left of the walking direction is kept by 'flip' if needed.
// sharp[k] != 0 duplicates the ring k to create a hard edge.
inline void addLathe(MeshData& m, const Mat4& xf, const std::vector<Vec2>& prof, int seg, Rgba col, Mat mat, const std::vector<uint8_t>* sharp = nullptr,
                     bool flip = false, const std::vector<Rgba>* ringColors = nullptr, const std::vector<Mat>* ringMats = nullptr) {
    size_t n = prof.size();
    auto segNormal = [&](size_t k) {   // 2D normal of profile segment k -> k+1, pointing outward
        Vec2 d = prof[k + 1] - prof[k];
        Vec2 nn = normalize(Vec2{d.y, -d.x});
        return flip ? -nn : nn;
    };
    struct Ring { Vec2 p; Vec2 nrm; Rgba c; Mat mt; };
    std::vector<Ring> rings;
    std::vector<uint8_t> breakAfter;   // ring index i does not connect to i+1
    for (size_t k = 0; k < n; ++k) {
        bool hard = sharp && k < sharp->size() && (*sharp)[k];
        Rgba c = ringColors ? (*ringColors)[k] : col;
        Mat mt = ringMats ? (*ringMats)[k] : mat;
        if (k == 0) { rings.push_back({prof[k], segNormal(0), c, mt}); breakAfter.push_back(0); }
        else if (k == n - 1) { rings.push_back({prof[k], segNormal(n - 2), c, mt}); breakAfter.push_back(1); }
        else if (hard) {
            rings.push_back({prof[k], segNormal(k - 1), c, mt}); breakAfter.push_back(1);
            rings.push_back({prof[k], segNormal(k), c, mt}); breakAfter.push_back(0);
        } else {
            Vec2 a = segNormal(k - 1), b = segNormal(k);
            rings.push_back({prof[k], normalize(a + b), c, mt}); breakAfter.push_back(0);
        }
    }
    uint32_t base = static_cast<uint32_t>(m.v.size());
    for (size_t r = 0; r < rings.size(); ++r)
        for (int s = 0; s <= seg; ++s) {
            float ang = kTwoPi * static_cast<float>(s) / static_cast<float>(seg);
            float cs = std::cos(ang), sn = std::sin(ang);
            Vec3 p{rings[r].p.x * cs, rings[r].p.y, rings[r].p.x * sn};
            Vec3 nn{rings[r].nrm.x * cs, rings[r].nrm.y, rings[r].nrm.x * sn};
            m.add(transformPoint(xf, p), normalize(transformDir(xf, nn)), {ang, rings[r].p.y}, rings[r].c, rings[r].mt);
        }
    uint32_t w = static_cast<uint32_t>(seg + 1);
    for (size_t r = 0; r + 1 < rings.size(); ++r) {
        if (breakAfter[r]) continue;
        for (uint32_t s = 0; s < static_cast<uint32_t>(seg); ++s) {
            uint32_t a = base + static_cast<uint32_t>(r) * w + s, b = a + 1, c = a + w, d = c + 1;
            if (flip) m.quad(a, b, d, c); else m.quad(a, c, d, b);
        }
    }
}

// Sweep of a 2D profile (x = right, y = up, seen looking ALONG the path) through the given frames.
// The path direction is frame.up x frame.right. Profiles are listed counter-clockwise in that view,
// which makes their outward side the lit / front side. uv: u = distance along the profile, v = frame.v.
struct SweepFrame {
    Vec3 pos, right, up;
    float v = 0.0f;       // texture coordinate along the path
    float ao = 1.0f;      // multiplies vertex alpha
};
inline void addSweep(MeshData& m, const std::vector<SweepFrame>& path, const std::vector<Vec2>& prof, bool closedProfile, Rgba col, Mat mat,
                     bool hardEdges = true, bool capEnds = false) {
    size_t np = prof.size();
    size_t segs = closedProfile ? np : np - 1;
    for (size_t s = 0; s < segs; ++s) {
        Vec2 a = prof[s], b = prof[(s + 1) % np];
        Vec2 d = b - a;
        Vec2 n2 = normalize(Vec2{d.y, -d.x});   // outward for a clockwise (in x-right,y-up) profile
        float ua = 0.0f;
        (void)hardEdges;
        uint32_t base = static_cast<uint32_t>(m.v.size());
        for (const SweepFrame& f : path) {
            Vec3 nn = normalize(f.right * n2.x + f.up * n2.y);
            Rgba c = col;
            c.a = static_cast<uint8_t>(static_cast<float>(col.a) * f.ao);
            m.add(f.pos + f.right * a.x + f.up * a.y, nn, {ua, f.v}, c, mat);
            m.add(f.pos + f.right * b.x + f.up * b.y, nn, {ua + length(d), f.v}, c, mat);
        }
        for (size_t k = 0; k + 1 < path.size(); ++k) {
            uint32_t i0 = base + static_cast<uint32_t>(k) * 2;
            m.quad(i0, i0 + 2, i0 + 3, i0 + 1);
        }
    }
    if (capEnds && closedProfile && np >= 3) {
        for (int e = 0; e < 2; ++e) {
            const SweepFrame& f = e == 0 ? path.front() : path.back();
            Vec3 fwd = normalize(cross(f.up, f.right));   // direction of travel
            Vec3 n = e == 0 ? -fwd : fwd;
            uint32_t base = static_cast<uint32_t>(m.v.size());
            for (size_t k = 0; k < np; ++k) m.add(f.pos + f.right * prof[k].x + f.up * prof[k].y, n, prof[k], col, mat);
            for (size_t k = 1; k + 1 < np; ++k) {
                if (e == 0) m.tri(base, base + static_cast<uint32_t>(k), base + static_cast<uint32_t>(k) + 1);
                else m.tri(base, base + static_cast<uint32_t>(k) + 1, base + static_cast<uint32_t>(k));
            }
        }
    }
}

// UV sphere / ellipsoid.
inline void addEllipsoid(MeshData& m, const Mat4& xf, Vec3 radii, int rings, int segs, Rgba col, Mat mat) {
    uint32_t base = static_cast<uint32_t>(m.v.size());
    for (int r = 0; r <= rings; ++r) {
        float th = kPi * static_cast<float>(r) / static_cast<float>(rings);
        for (int s = 0; s <= segs; ++s) {
            float ph = kTwoPi * static_cast<float>(s) / static_cast<float>(segs);
            Vec3 d{std::sin(th) * std::cos(ph), std::cos(th), std::sin(th) * std::sin(ph)};
            Vec3 n = normalize(Vec3{d.x / radii.x, d.y / radii.y, d.z / radii.z});
            m.add(transformPoint(xf, d * radii), normalize(transformDir(xf, n)), {ph, th}, col, mat);
        }
    }
    uint32_t w = static_cast<uint32_t>(segs + 1);
    for (uint32_t r = 0; r < static_cast<uint32_t>(rings); ++r)
        for (uint32_t s = 0; s < static_cast<uint32_t>(segs); ++s) {
            uint32_t a = base + r * w + s, b = a + 1, c = a + w, d = c + 1;
            m.quad(a, b, d, c);
        }
}

// Thick poly-line in the plane spanned by (ax, ay) with normal n = ax x ay (flat ribbon, mitred joints).
inline void addPolyline2D(MeshData& m, const std::vector<Vec2>& pts, float halfWidth, Vec3 origin, Vec3 ax, Vec3 ay, Rgba col, Mat mat) {
    if (pts.empty()) return;
    Vec3 n = normalize(cross(ax, ay));
    auto P = [&](Vec2 p) { return origin + ax * p.x + ay * p.y; };
    if (pts.size() == 1) {
        Vec2 c = pts[0];
        float h = halfWidth;
        addQuad(m, P({c.x - h, c.y - h}), P({c.x + h, c.y - h}), P({c.x + h, c.y + h}), P({c.x - h, c.y + h}), col, mat);
        return;
    }
    bool closed = pts.size() > 2 && length(pts.front() - pts.back()) < 1e-5f;
    size_t np = closed ? pts.size() - 1 : pts.size();
    std::vector<Vec2> left(np), right(np);
    for (size_t k = 0; k < np; ++k) {
        Vec2 d0, d1;
        bool hasPrev = closed || k > 0, hasNext = closed || k + 1 < np;
        Vec2 prev = pts[(k + np - 1) % np], next = pts[(k + 1) % np];
        if (hasPrev) d0 = normalize(pts[k] - prev);
        if (hasNext) d1 = normalize(next - pts[k]);
        if (!hasPrev) d0 = d1;
        if (!hasNext) d1 = d0;
        Vec2 n0{-d0.y, d0.x}, n1{-d1.y, d1.x};
        Vec2 mit = normalize(n0 + n1);
        float scale = 1.0f / std::max(dot(mit, n0), 0.35f);
        Vec2 ext = hasPrev && hasNext ? Vec2{0, 0} : (hasPrev ? d0 : d1 * -1.0f) * halfWidth;   // square caps
        left[k] = pts[k] + mit * (halfWidth * scale) + ext;
        right[k] = pts[k] - mit * (halfWidth * scale) + ext;
    }
    size_t segs = closed ? np : np - 1;
    for (size_t k = 0; k < segs; ++k) {
        size_t k1 = (k + 1) % np;
        uint32_t a = m.add(P(right[k]), n, {0, 0}, col, mat), b = m.add(P(right[k1]), n, {1, 0}, col, mat);
        uint32_t c = m.add(P(left[k1]), n, {1, 1}, col, mat), d = m.add(P(left[k]), n, {0, 1}, col, mat);
        m.quad(a, b, c, d);
    }
}

// Stroke-font text as geometry. Text is centred on 'origin', runs along ax, cap height along ay.
inline float addStrokeText(MeshData& m, const char* utf8, Vec3 origin, Vec3 ax, Vec3 ay, float capHeight, float weight, Rgba col, Mat mat,
                           bool centerX = true) {
    font::TextStrokes t = font::layoutStrokes(utf8);
    Vec3 o = origin - ay * (capHeight * 0.5f);
    if (centerX) o = o - ax * (t.width * capHeight * 0.5f);
    for (const auto& line : t.lines) {
        std::vector<Vec2> pts;
        for (Vec2 p : line) pts.push_back({p.x * capHeight, p.y * capHeight});
        addPolyline2D(m, pts, capHeight * weight * 0.5f, o, ax, ay, col, mat);
    }
    return t.width * capHeight;
}

}  // namespace hr
