// Wheels: profiled tyre with tread blocks, rim, split spokes, hub, disc and a fixed caliper.
// The wheel axis is X, the outer side is +X, the origin is the hub centre.
#include "world/car_parts.hpp"

namespace kromka {
namespace {

constexpr std::array<float, 2> kCaliperAngle{0.55f, 2.50f};  // front and rear, from the top

// Segment counts fall for wheels that are only seen from afar.
struct Fineness {
    bool fine{true};
    int around(int count) const { return fine ? count : std::max(count / 3, 6); }
};

// The lathe builder revolves around Y: turn its axis to X.
const Mat4 kAxisToX{{{Vec4{0, -1, 0, 0}, Vec4{1, 0, 0, 0}, Vec4{0, 0, 1, 0}, Vec4{0, 0, 0, 1}}}};

Vec3 polar(float x, float radius, float angle) { return {x, radius * std::cos(angle), -radius * std::sin(angle)}; }

void buildTyre(MeshBuilder& b, const WheelDesign& d, float width, Fineness detail) {
    const float h = width / 2, bead = h - 0.020f, kRadius = d.radius, kRim = d.rim, grow = d.radius - 0.340f;
    b.transform = kAxisToX;
    b.color = carColor(CarMaterial::Rubber);
    // Sidewall: bead, rim protector, bulge and shoulder; two raised rings catch the light.
    const auto sidewall = [&](float s) {
        std::vector<Vec2> p{{kRim - 0.004f, bead - 0.006f}, {kRim + 0.004f, bead + 0.004f}, {kRim + 0.012f, bead + 0.0085f}, {kRim + 0.016f, bead + 0.0060f}, {0.272f + grow, h - 0.0052f}, {0.2735f + grow, h - 0.0034f},
                            {0.2775f + grow, h - 0.0030f}, {0.279f + grow, h - 0.0026f}, {0.291f + grow, h}, {0.303f + grow, h - 0.0012f}, {0.3045f + grow, h + 0.0004f}, {0.3075f + grow, h}, {0.309f + grow, h - 0.0024f},
                            {0.319f + grow, h - 0.0078f}, {0.328f + grow, h - 0.0160f}, {0.3335f + grow, h - 0.0250f}};
        if (!detail.fine) p = {p[0], p[3], p[8], p[13], p[15]};
        for (Vec2& q : p) q.y *= s;
        if (s < 0) return p;
        std::ranges::reverse(p);
        return p;
    };
    b.lathe(sidewall(-1), detail.around(72), 0.8f);
    b.lathe(sidewall(1), detail.around(72), 0.8f);
    // Groove floor under the blocks.
    b.color = carColor(CarMaterial::Tread, {0.35f, 0.35f, 0.35f});
    b.ao = 0.35f;
    const float edge = h - 0.0235f;
    if (!detail.fine) {
        b.ao = 0.9f;
        b.lathe(std::array{Vec2{kRadius - 0.0065f, -edge}, Vec2{kRadius, 0.0f}, Vec2{kRadius - 0.0065f, edge}}, detail.around(72), 1.0f);
        b.ao = 1;
        b.transform = {};
        return;
    }
    const std::array floor{Vec2{0.3325f + grow, -edge}, Vec2{0.3332f + grow, 0.0f}, Vec2{0.3325f + grow, edge}};
    b.lathe(floor, 72, 1.0f);
    b.ao = 1;
    b.transform = {};

    // Five tread ribs of separate blocks; the middle ones are cut at an angle, the shoulder ones straight.
    b.color = carColor(CarMaterial::Tread);
    struct Rib {
        float from, to, slant, gap;
    };
    const float w = edge;
    const std::array<Rib, 5> ribs{{{-w, -w * 0.62f, 0.10f, 0.13f}, {-w * 0.55f, -w * 0.20f, 0.42f, 0.07f}, {-w * 0.13f, w * 0.13f, 0.0f, 0.0f}, {w * 0.20f, w * 0.55f, 0.42f, 0.07f}, {w * 0.62f, w, 0.10f, 0.13f}}};
    constexpr int blocks = 58;
    const float pitch = 2 * kPi<float> / float(blocks);
    // Smooth rounding of the tread towards the shoulders.
    const auto crown = [&](float x) { return kRadius - 0.0062f * std::pow(std::abs(x) / w, 3.0f); };
    for (std::size_t r = 0; r < ribs.size(); ++r) {
        const Rib& rib = ribs[r];
        for (int k = 0; k < blocks; ++k) {
            const float start = pitch * (float(k) + 0.37f * float(r % 3));
            const auto corner = [&](float u, float v, float drop) {
                const float x = lerp(rib.from, rib.to, u);
                const float a = start + pitch * (v * (1 - rib.gap) + rib.slant * (u - 0.5f));
                return polar(x, crown(x) - drop, a);
            };
            const auto normalAt = [&](float u, float v) {
                const float a = start + pitch * (v * (1 - rib.gap) + rib.slant * (u - 0.5f));
                const float x = lerp(rib.from, rib.to, u);
                return normalize(Vec3{std::copysign(0.10f * sq(x / w), x), std::cos(a), -std::sin(a)});
            };
            const std::uint32_t i = b.vertex(corner(0, 0, 0), normalAt(0, 0), {});
            b.vertex(corner(1, 0, 0), normalAt(1, 0), {});
            b.vertex(corner(1, 0.5f, 0), normalAt(1, 0.5f), {});
            b.vertex(corner(0, 0.5f, 0), normalAt(0, 0.5f), {});
            b.vertex(corner(1, 1, 0), normalAt(1, 1), {});
            b.vertex(corner(0, 1, 0), normalAt(0, 1), {});
            for (const auto& [p, q, s] : {std::tuple{0u, 1u, 2u}, std::tuple{0u, 2u, 3u}, std::tuple{3u, 2u, 4u}, std::tuple{3u, 4u, 5u}}) b.triangle(i + p, i + s, i + q);
            b.ao = 0.55f;
            constexpr float drop = 0.0074f;
            b.quad(corner(0, 1, 0), corner(0, 1, drop), corner(0, 0, drop), corner(0, 0, 0));
            b.quad(corner(1, 0, 0), corner(1, 0, drop), corner(1, 1, drop), corner(1, 1, 0));
            if (rib.gap > 0) {
                b.quad(corner(0, 0, 0), corner(0, 0, drop), corner(1, 0, drop), corner(1, 0, 0));
                b.quad(corner(1, 1, 0), corner(1, 1, drop), corner(0, 1, drop), corner(0, 1, 0));
            }
            b.ao = 1;
        }
    }
}

void buildRim(MeshBuilder& b, const WheelDesign& d, float width, Fineness detail) {
    const float h = width / 2, lip = h - 0.013f, kRim = d.rim, grow = d.rim - 0.2440f;
    const Color bright = carColor(CarMaterial::Alloy, d.face), dark = carColor(CarMaterial::Alloy, d.barrel);
    const int around = detail.around(72);
    b.transform = kAxisToX;
    // Rim shelf: polished lip outside, dark barrel inside.
    b.color = bright;
    const std::array outer{Vec2{kRim + 0.0075f, lip - 0.008f}, Vec2{kRim + 0.0085f, lip - 0.002f}, Vec2{kRim + 0.0070f, lip + 0.0015f}, Vec2{kRim + 0.0035f, lip + 0.0020f}, Vec2{kRim - 0.0015f, lip - 0.0010f},
                           Vec2{kRim - 0.0050f, lip - 0.0080f}};
    b.lathe(outer, around, 0.9f);
    b.color = dark;
    b.ao = 0.55f;
    const std::array barrel{Vec2{kRim - 0.0050f, lip - 0.0080f}, Vec2{kRim - 0.0100f, lip - 0.022f}, Vec2{0.2190f + grow, lip - 0.050f}, Vec2{0.2160f + grow, 0.0f}, Vec2{0.2240f + grow, -h * 0.55f}, Vec2{kRim - 0.004f, -h + 0.022f}};
    b.lathe(barrel, around, 0.5f);
    const std::array back{Vec2{kRim - 0.0035f, -h + 0.024f}, Vec2{0.2275f + grow, -h * 0.55f}, Vec2{0.2200f + grow, 0.0f}, Vec2{0.2260f + grow, lip - 0.050f}};
    b.lathe(std::array{back[3], back[2], back[1], back[0]}, around, 0.5f);
    b.ao = 1;
    b.transform = {};

    // Dish of the wheel: depth of the hub behind the rim and the shape of the curve between them.
    struct Dish {
        float depth, power;
    };
    const Dish dish = d.style == SpokeStyle::SplitFive ? Dish{0.034f, 1.7f} : d.style == SpokeStyle::Blades ? Dish{0.052f, 1.5f} : d.style == SpokeStyle::Mesh ? Dish{0.024f, 2.2f} : Dish{0.010f, 1.0f};
    const float reach = d.rim - 0.006f;
    const float face = lip - 0.012f, hubFace = face - dish.depth;
    const auto depthAt = [&](float r) { return lerp(hubFace, face, std::pow(saturate((r - 0.055f) / (0.235f + grow - 0.055f)), dish.power)); };
    const auto spoke = [&](float r0, float r1, float a0, float a1, float w0, float w1, float thickness) {
        std::vector<std::vector<Vec3>> rings;
        const int rows = detail.fine ? 10 : 4;
        for (int i = 0; i <= rows; ++i) {
            const float t = float(i) / float(rows), r = lerp(r0, r1, t), a = lerp(a0, a1, smoothstep(0.0f, 1.0f, t)), half = lerp(w0, w1, t) * (1 - 0.16f * std::sin(t * kPi<float>)), x = depthAt(r);
            const Vec3 radial = polar(0, 1, a), across = polar(0, 1, a + kPi<float> / 2);
            const Vec3 center = radial * r + Vec3{x, 0, 0};
            const float bevel = half * 0.42f;
            // Section: a chamfered face, tapered sides, a narrow back.
            rings.push_back({center + across * (half - bevel), center + across * half + Vec3{-0.0055f, 0, 0}, center + across * (half * 0.86f) + Vec3{-thickness, 0, 0}, center - across * (half * 0.86f) + Vec3{-thickness, 0, 0},
                             center - across * half + Vec3{-0.0055f, 0, 0}, center - across * (half - bevel)});
        }
        // Face 5 (front) and chamfers 0 and 4 are bright, the rest is dark.
        for (std::size_t e = 0; e < 6; ++e) {
            std::vector<std::vector<Vec3>> strip;
            for (const auto& ring : rings) strip.push_back({ring[e], ring[(e + 1) % 6]});
            b.color = e == 5 || e == 0 || e == 4 ? bright : dark;
            b.ao = e == 2 ? 0.3f : e == 1 || e == 3 ? 0.6f : 1.0f;
            b.loft(strip, false, false);
        }
        b.ao = 1;
    };
    const int count = spokeCount(d.style);
    for (int k = 0; k < count; ++k) {
        const float a = 2 * kPi<float> * float(k) / float(count);
        switch (d.style) {
            case SpokeStyle::SplitFive:
                spoke(0.050f, 0.128f, a, a, 0.0290f, 0.0225f, 0.036f);
                spoke(0.118f, 0.2380f, a - 0.055f, a - 0.245f, 0.0130f, 0.0150f, 0.028f);
                spoke(0.118f, 0.2380f, a + 0.055f, a + 0.245f, 0.0130f, 0.0150f, 0.028f);
                break;
            case SpokeStyle::Blades: spoke(0.046f, reach, a, a + 0.16f, 0.0165f, 0.0088f, 0.040f); break;
            case SpokeStyle::Mesh: spoke(0.052f, reach, a, a, 0.0100f, 0.0066f, 0.024f); break;
            case SpokeStyle::Rally: spoke(0.048f, reach, a, a, 0.0185f, 0.0310f, 0.022f); break;
        }
    }

    b.transform = kAxisToX;
    b.color = d.style == SpokeStyle::SplitFive ? dark : bright;
    const std::array hub{Vec2{0.066f, hubFace - 0.045f}, Vec2{0.070f, hubFace - 0.012f}, Vec2{0.066f, hubFace - 0.002f}, Vec2{0.058f, hubFace + 0.001f}, Vec2{0.031f, hubFace + 0.001f}};
    b.lathe(hub, detail.around(40), 0.5f);
    b.color = carColor(CarMaterial::GlossBlack);
    const std::array cap{Vec2{0.031f, hubFace - 0.004f}, Vec2{0.030f, hubFace + 0.006f}, Vec2{0.026f, hubFace + 0.0095f}, Vec2{0.012f, hubFace + 0.0110f}, Vec2{0.0f, hubFace + 0.0112f}};
    b.lathe(cap, detail.around(32), 0.9f);
    if (!detail.fine) {
        b.transform = {};
        return;
    }
    b.color = carColor(CarMaterial::Metal, {0.9f, 0.9f, 0.92f});
    if (d.style == SpokeStyle::Blades) {
        // Central lock: one large nut with a safety ring instead of five bolts.
        b.transform = {};
        b.color = carColor(CarMaterial::Metal, {0.80f, 0.16f, 0.05f});
        b.cylinder({hubFace - 0.002f, 0, 0}, {hubFace + 0.024f, 0, 0}, 0.036f, 0.033f, 6);
        b.color = carColor(CarMaterial::GlossBlack);
        b.cylinder({hubFace + 0.024f, 0, 0}, {hubFace + 0.0255f, 0, 0}, 0.021f, 0.020f, 24);
        b.transform = kAxisToX;
    } else {
        const std::array ring{Vec2{0.0215f, hubFace + 0.0095f}, Vec2{0.0205f, hubFace + 0.0118f}, Vec2{0.0180f, hubFace + 0.0118f}, Vec2{0.0170f, hubFace + 0.0100f}};
        b.lathe(ring, 32, 0.5f);
        b.transform = {};
        for (int k = 0; k < 5; ++k) {
            const float a = 2 * kPi<float> * (float(k) + 0.5f) / 5;
            const Vec3 c = polar(hubFace + 0.001f, 0.0470f, a);
            b.color = carColor(CarMaterial::Metal, {0.55f, 0.55f, 0.58f});
            b.cylinder(c - Vec3{0.010f, 0, 0}, c + Vec3{0.008f, 0, 0}, 0.0088f, 0.0080f, 6);
            b.color = carColor(CarMaterial::Cabin, {0.3f, 0.3f, 0.3f});
            b.cylinder(c + Vec3{0.008f, 0, 0}, c + Vec3{0.0082f, 0, 0}, 0.0045f, 0.0045f, 6);
        }
    }
    b.transform = {};
    // Valve.
    b.color = carColor(CarMaterial::Rubber);
    const Vec3 valve = polar(lip - 0.020f, d.rim - 0.012f, 0.32f);
    b.cylinder(valve, valve + Vec3{0.026f, -0.006f, 0}, 0.0042f, 0.0032f, 8);
}

void buildDisc(MeshBuilder& b, float radius, Fineness detail) {
    b.transform = kAxisToX;
    constexpr float center = -0.012f, half = 0.0145f, slit = 0.0045f;
    // Two friction faces with a ventilation gap.
    b.color = carColor(CarMaterial::Disc);
    const std::array outerFace{Vec2{radius, center + slit}, Vec2{radius, center + half - 0.001f}, Vec2{radius - 0.001f, center + half}, Vec2{0.106f, center + half}};
    b.lathe(outerFace, detail.around(64), 0.4f);
    const std::array innerFace{Vec2{0.106f, center - half}, Vec2{radius - 0.001f, center - half}, Vec2{radius, center - half + 0.001f}, Vec2{radius, center - slit}};
    b.lathe(innerFace, detail.around(64), 0.4f);
    if (!detail.fine) {
        b.transform = {};
        return;
    }
    b.color = carColor(CarMaterial::Cabin, {0.4f, 0.38f, 0.36f});
    b.ao = 0.3f;
    const std::array gap{Vec2{radius - 0.010f, center - slit}, Vec2{radius - 0.010f, center + slit}};
    b.lathe(gap, 64);
    b.ao = 1;
    // Hub bell.
    b.color = carColor(CarMaterial::Alloy, {0.22f, 0.22f, 0.23f});
    const std::array bell{Vec2{0.106f, center + half}, Vec2{0.100f, center + half + 0.002f}, Vec2{0.088f, center + half + 0.004f}, Vec2{0.083f, center + half + 0.026f}, Vec2{0.076f, center + half + 0.030f}, Vec2{0.030f, center + half + 0.030f}};
    b.lathe(bell, 48, 0.5f);
    b.transform = {};
    // Perforation in arcs on both sides.
    b.color = carColor(CarMaterial::Cabin, {0.15f, 0.15f, 0.15f});
    b.ao = 0.2f;
    for (int k = 0; k < 14; ++k)
        for (int i = 0; i < 4; ++i) {
            const float a = 2 * kPi<float> * float(k) / 14 + 0.085f * float(i), r = lerp(0.119f, radius - 0.012f, float(i) / 3);
            const Vec3 c = polar(center + half, r, a);
            b.cylinder(c - Vec3{0.001f, 0, 0}, c + Vec3{0.0003f, 0, 0}, 0.0036f, 0.0036f, 8);
        }
    b.ao = 1;
}

void buildCaliper(MeshBuilder& b, const Vec3& color, float discRadius, float caliperAngle) {
    // A monobloc caliper wraps the disc in an arc; its body is a set of sections along the arc.
    constexpr float center = -0.012f;
    const float inner = discRadius - 0.072f, outer = discRadius + 0.016f, span = 0.44f;
    b.color = carColor(CarMaterial::Caliper, color);
    for (const float side : {-1.0f, 1.0f}) {
        std::vector<std::vector<Vec3>> rings;
        for (int i = 0; i <= 14; ++i) {
            const float t = float(i) / 14, a = caliperAngle + span * (2 * t - 1);
            const float k = std::pow(std::sin((0.05f + 0.90f * t) * kPi<float>), 0.30f);
            const float x0 = center + side * 0.0185f, x1 = center + side * (0.0185f + 0.0290f * k), lo = lerp(inner + 0.022f, inner, k), hi = lerp(outer - 0.012f, outer, k);
            std::vector<Vec3> r{polar(x0, lo, a), polar(x1 - side * 0.007f, lo, a), polar(x1, lo + 0.010f, a), polar(x1, hi - 0.014f, a), polar(x1 - side * 0.010f, hi, a), polar(x0, hi, a)};
            if (side > 0) std::ranges::reverse(r);
            rings.push_back(std::move(r));
        }
        b.loft(rings, true, true, 0.75f);
    }
    // Bridges over the disc and the pads.
    for (const float t : {-0.80f, -0.27f, 0.27f, 0.80f}) {
        const float a = caliperAngle + span * t;
        std::vector<std::vector<Vec3>> rings;
        for (const float x : {-0.036f, 0.036f}) {
            std::vector<Vec3> r;
            for (const Vec2 p : {Vec2{-0.045f, 0.004f}, Vec2{0.045f, 0.004f}, Vec2{0.045f, 0.014f}, Vec2{-0.045f, 0.014f}}) r.push_back(polar(center + x, discRadius + p.y, a + p.x));
            std::ranges::reverse(r);
            rings.push_back(std::move(r));
        }
        b.loft(rings, true, true);
    }
    b.color = carColor(CarMaterial::Metal, {0.45f, 0.42f, 0.38f});
    for (const float side : {-1.0f, 1.0f}) {
        std::vector<std::vector<Vec3>> rings;
        for (int i = 0; i <= 6; ++i) {
            const float a = caliperAngle + 0.30f * (float(i) / 3 - 1), x0 = center + side * 0.0148f, x1 = center + side * 0.0190f;
            std::vector<Vec3> r{polar(x0, inner + 0.008f, a), polar(x1, inner + 0.008f, a), polar(x1, discRadius - 0.004f, a), polar(x0, discRadius - 0.004f, a)};
            if (side > 0) std::ranges::reverse(r);
            rings.push_back(std::move(r));
        }
        b.loft(rings, true, true);
    }
    // Body bolts on the outer side.
    for (const float t : {-0.55f, 0.55f}) {
        const Vec3 c = polar(center + 0.046f, (inner + outer) / 2, caliperAngle + span * t);
        b.cylinder(c, c + Vec3{0.004f, 0, 0}, 0.0055f, 0.0050f, 6);
    }
    // Suspension upright, boot and arms behind the disc.
    b.color = carColor(CarMaterial::Alloy, {0.20f, 0.20f, 0.21f});
    b.ao = 0.4f;
    b.cylinder({-0.150f, 0, 0}, {-0.030f, 0, 0}, 0.034f, 0.062f, 20);
    b.cylinder({-0.100f, -0.150f, 0.010f}, {-0.075f, 0.170f, -0.010f}, 0.016f, 0.020f, 10);
    b.beveledBox({-0.180f, -0.135f, 0.0f}, {0.110f, 0.011f, 0.036f}, 0.006f);
    b.color = carColor(CarMaterial::Cabin, {0.6f, 0.6f, 0.6f});
    b.transform = kAxisToX;
    const std::array shield{Vec2{0.060f, -0.050f}, Vec2{0.150f, -0.046f}, Vec2{discRadius - 0.010f, -0.038f}};
    b.lathe(shield, 40);
    b.transform = {};
    b.ao = 1;
}

}  // namespace

void buildCarWheels(const WheelDesign& design, CarMeshes& out, MeshDetail level) {
    const Fineness detail{level == MeshDetail::Fine};
    for (std::size_t axle = 0; axle < 2; ++axle) {
        MeshBuilder wheel;
        buildTyre(wheel, design, design.width[axle], detail);
        buildRim(wheel, design, design.width[axle], detail);
        buildDisc(wheel, design.discRadius[axle], detail);
        out.wheel[axle] = std::move(wheel.mesh);
        for (std::size_t side = 0; side < 2 && detail.fine; ++side) {
            // Left-hand assemblies are turned by half a revolution in the scene, so the caliper angle is mirrored in advance.
            MeshBuilder hub;
            buildCaliper(hub, design.caliper, design.discRadius[axle], side == 0 ? -kCaliperAngle[axle] : kCaliperAngle[axle]);
            out.hub[axle * 2 + side] = std::move(hub.mesh);
        }
    }
}

}  // namespace kromka
