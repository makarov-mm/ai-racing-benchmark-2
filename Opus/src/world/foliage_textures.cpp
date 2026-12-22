// Foliage atlas: every layer is drawn with strokes - needles, leaves, stems.
// Colour and normal data (deflection, translucency, shading) are written together.
#include "core/parallel.hpp"
#include "core/random.hpp"
#include "world/builders.hpp"
#include "world/canvas.hpp"
#include "world/foliage.hpp"

namespace kromka {
namespace {

constexpr int kSize = 512;

class LeafPainter {
public:
    explicit LeafPainter(std::uint32_t seed) : color(kSize, kSize, {0, 0, 0, 0}), data(kSize, kSize, {0.5f, 0.5f, 0.5f, 1}), rng(seed) {}

    void stroke(Vec2 a, Vec2 b, float wa, float wb, Vec3 tint, float transmission, float shade) {
        const Vec2 d = normalize(b - a);
        color.line(a, b, wa, wb, {tint.x, tint.y, tint.z, 1});
        data.line(a, b, wa + 0.6f, wb + 0.6f, {0.5f + 0.42f * d.y + rng.range(-0.08f, 0.08f), 0.5f - 0.3f * d.y, transmission, shade});
    }
    // Leaf: a pointed ellipse with a vein.
    void leaf(Vec2 base, Vec2 direction, float length, float width, Vec3 tint, float shade) {
        const Vec2 side{-direction.y, direction.x};
        std::vector<Vec2> outline;
        for (int i = 0; i <= 8; ++i) {
            const float t = float(i) / 8;
            outline.push_back(base + direction * (length * t) + side * (width * 0.5f * std::sin(std::pow(t, 0.8f) * kPi<float>)));
        }
        for (int i = 7; i > 0; --i) {
            const float t = float(i) / 8;
            outline.push_back(base + direction * (length * t) - side * (width * 0.5f * std::sin(std::pow(t, 0.8f) * kPi<float>)));
        }
        color.polygon(outline, {tint.x, tint.y, tint.z, 1});
        data.polygon(outline, {0.5f + 0.3f * direction.x + rng.range(-0.18f, 0.18f), 0.5f + rng.range(-0.2f, 0.2f), 0.75f, shade});
        color.line(base, base + direction * (length * 0.9f), 1.6f, 0.8f, {tint.x * 1.25f, tint.y * 1.2f, tint.z * 1.1f, 0.7f});
    }

    Canvas color, data;
    Rng rng;
};

Vec2 polar(float angle, float r) { return {std::cos(angle) * r, std::sin(angle) * r}; }

// Pine twig: clusters of long needles at the shoot tips.
void drawPine(LeafPainter& p) {
    const Vec2 root{256, 506};
    struct Tuft {
        Vec2 center;
        float angle, size, shade;
    };
    std::vector<Tuft> tufts;
    for (int i = 0; i < 15; ++i) {
        const float t = (float(i) + 0.5f) / 15, side = i % 2 == 0 ? 1.0f : -1.0f;
        const Vec2 stem{256 + 14 * std::sin(t * 5.0f), lerp(470.0f, 96.0f, t)};
        const float spread = lerp(175.0f, 40.0f, t) * p.rng.range(0.75f, 1.05f), rise = p.rng.range(20.0f, 64.0f);
        const Vec2 tip = stem + Vec2{side * spread, -rise};
        p.stroke(stem, tip, 6.0f, 3.0f, {0.27f, 0.20f, 0.14f}, 0, 0.6f);
        tufts.push_back({tip, std::atan2(-rise, side * spread), p.rng.range(62, 86), 0.95f});
        tufts.push_back({lerp(stem, tip, 0.52f), std::atan2(-rise * 1.4f, side * spread), p.rng.range(52, 70), 0.70f});
    }
    tufts.push_back({{262, 84}, -kPi<float> / 2, 80, 1.0f});
    p.stroke(root, {258, 88}, 9, 4, {0.27f, 0.20f, 0.14f}, 0, 0.6f);
    std::ranges::sort(tufts, {}, &Tuft::shade);
    for (const Tuft& t : tufts) {
        const float tone = p.rng.range(0.85f, 1.12f);
        for (int k = 0; k < 74; ++k) {
            const float a = t.angle + p.rng.range(-1.65f, 1.65f), l = t.size * p.rng.range(0.70f, 1.05f) * (1 - 0.18f * std::abs(a - t.angle));
            const Vec2 start = t.center + polar(p.rng.range(0, 6.28f), p.rng.range(0, 9));
            const Vec2 bend = polar(a + 0.12f, l);
            const float light = p.rng.range(0.55f, 1.0f) * tone * t.shade;
            const Vec3 tint = lerp(Vec3{0.17f, 0.27f, 0.12f}, Vec3{0.46f, 0.55f, 0.24f}, light * light);
            p.stroke(start, start + bend * 0.55f, 2.7f, 2.3f, tint * 0.92f, 0.55f, 0.55f + 0.45f * t.shade);
            p.stroke(start + bend * 0.55f, start + bend + Vec2{0, l * 0.05f}, 2.3f, 1.1f, tint, 0.75f, 0.70f + 0.30f * t.shade);
        }
    }
}

// Bark: vertical plates with reddish gaps, seamless on both axes.
void drawBark(LeafPainter& p) {
    for (int y = 0; y < kSize; ++y)
        for (int x = 0; x < kSize; ++x) {
            const float u = float(x) / kSize, v = float(y) / kSize;
            // A point on a torus: the pattern repeats without a seam.
            const float a = u * 2 * kPi<float>, b = v * 2 * kPi<float>;
            const Vec2 q{std::cos(a) * 2.6f + std::cos(b) * 0.9f, std::sin(a) * 2.6f + std::sin(b) * 0.9f};
            const float warp = fbm(q.x * 1.1f, q.y * 1.1f, 4, 701);
            const float plates = std::abs(std::sin(a * 5 + warp * 5.0f + 0.9f * std::sin(b * 2 + warp * 3)));
            const float cross = std::abs(std::sin(b * 7 + warp * 6.0f + 2.2f * std::floor(u * 10)));
            const float ridge = smoothstep(0.10f, 0.42f, plates) * smoothstep(0.02f, 0.16f, cross);
            const float fine = 0.5f + 0.5f * fbm(q.x * 9, q.y * 9, 4, 702);
            const Vec3 tint = lerp(Vec3{0.24f, 0.15f, 0.10f}, lerp(Vec3{0.52f, 0.36f, 0.26f}, Vec3{0.62f, 0.52f, 0.44f}, fine), ridge);
            p.color.at(x, y) = {tint.x, tint.y, tint.z, 1};
            p.data.at(x, y) = {0.5f + 0.30f * (ridge - 0.5f) * std::cos(a * 10), 0.5f, 0, lerp(0.45f, 1.0f, ridge)};
        }
}

// Cypress: dense scaly shoots that reach upwards.
void drawCypress(LeafPainter& p) {
    for (int k = 0; k < 420; ++k) {
        const float t = p.rng.unit(), y = lerp(500.0f, 70.0f, t), half = 170 * std::pow(std::sin((0.10f + 0.88f * (1 - t)) * kPi<float> / 2 + 0.05f), 0.8f) * (t > 0.85f ? (1 - t) / 0.15f : 1.0f);
        Vec2 at{256 + p.rng.range(-half, half), y};
        float a = -kPi<float> / 2 + (at.x - 256) / 260 + p.rng.range(-0.35f, 0.35f);
        const float depth = p.rng.range(0.45f, 1.0f);
        for (int i = 0; i < 6; ++i) {
            const Vec2 next = at + polar(a, 12);
            const float light = depth * lerp(0.6f, 1.0f, float(i) / 5) * p.rng.range(0.85f, 1.1f);
            const Vec3 tint = lerp(Vec3{0.10f, 0.17f, 0.10f}, Vec3{0.31f, 0.40f, 0.19f}, light);
            p.stroke(at, next, 8.5f - float(i) * 0.8f, 7.5f - float(i) * 0.9f, tint, 0.35f, 0.45f + 0.55f * light);
            for (const float side : {-1.0f, 1.0f}) p.stroke(next, next + polar(a + side * 0.75f, p.rng.range(9, 15)), 5.0f, 2.2f, tint * 1.08f, 0.40f, 0.5f + 0.5f * light);
            at = next;
            a += p.rng.range(-0.16f, 0.16f);
        }
    }
}

// Maquis shrub: small leathery leaves on branching shoots.
void drawShrub(LeafPainter& p, bool flowering) {
    struct Twig {
        Vec2 at;
        float angle, length;
        int depth;
    };
    std::vector<Twig> stack{{{256, 508}, -kPi<float> / 2, 120, 0}, {{256, 508}, -kPi<float> / 2 - 0.55f, 130, 0}, {{256, 508}, -kPi<float> / 2 + 0.55f, 130, 0}};
    std::vector<std::pair<Vec2, float>> spots;
    while (!stack.empty()) {
        const Twig t = stack.back();
        stack.pop_back();
        const Vec2 end = t.at + polar(t.angle, t.length);
        p.stroke(t.at, end, 6.0f - float(t.depth) * 1.6f, 4.5f - float(t.depth) * 1.3f, {0.26f, 0.21f, 0.16f}, 0, 0.6f);
        for (int i = 1; i <= 5; ++i) spots.emplace_back(lerp(t.at, end, float(i) / 5), t.angle);
        if (t.depth >= 3) continue;
        for (int i = 0; i < 3; ++i) stack.push_back({lerp(t.at, end, p.rng.range(0.55f, 1.0f)), t.angle + p.rng.range(-0.85f, 0.85f), t.length * p.rng.range(0.55f, 0.80f), t.depth + 1});
    }
    std::vector<int> order(spots.size() * 3);
    for (std::size_t i = 0; i < order.size(); ++i) order[i] = int(i);
    for (std::size_t i = order.size(); i > 1; --i) std::swap(order[i - 1], order[std::size_t(p.rng.index(int(i)))]);
    for (std::size_t n = 0; n < order.size(); ++n) {
        const auto& [at, angle] = spots[std::size_t(order[n]) % spots.size()];
        const float front = float(n) / float(order.size()), light = lerp(0.45f, 1.0f, front) * p.rng.range(0.8f, 1.1f), a = angle + p.rng.range(-1.5f, 1.5f);
        const Vec2 from = at + polar(p.rng.range(0, 6.28f), p.rng.range(0, 14));
        if (from.x < 24 || from.x > 488 || from.y < 26) continue;
        const Vec3 tint = flowering ? lerp(Vec3{0.18f, 0.26f, 0.13f}, Vec3{0.45f, 0.52f, 0.25f}, light) : lerp(Vec3{0.14f, 0.22f, 0.11f}, Vec3{0.42f, 0.50f, 0.27f}, light);
        p.leaf(from, polar(a, 1), p.rng.range(20, 32), p.rng.range(9, 14), tint, 0.5f + 0.5f * light);
        if (flowering && front > 0.55f && p.rng.chance(0.30f)) {
            const Vec3 petal = lerp(Vec3{0.93f, 0.66f, 0.06f}, Vec3{1.0f, 0.86f, 0.24f}, p.rng.unit());
            for (int k = 0; k < 4; ++k) p.leaf(from + polar(p.rng.range(0, 6.28f), 8), polar(p.rng.range(0, 6.28f), 1), 13, 9, petal, 1);
        }
    }
}

// Grass tuft: stems spread from the root; the dry variant carries seed heads.
void drawGrass(LeafPainter& p, bool dry) {
    for (int k = 0; k < (dry ? 120 : 190); ++k) {
        // Fan: the roots are gathered, outer stems are shorter and bend more, so from afar the tuft does not look like a rectangle.
        const float front = float(k) / (dry ? 120.0f : 190.0f), lean = p.rng.range(-1.0f, 1.0f), height = p.rng.range(dry ? 0.50f : 0.35f, 0.98f) * 480 * (1 - 0.52f * lean * lean);
        Vec2 at{256 + lean * 74 + p.rng.range(-34, 34), 511};
        const float light = lerp(0.5f, 1.0f, front) * p.rng.range(0.8f, 1.1f);
        const Vec3 low = dry ? Vec3{0.36f, 0.33f, 0.19f} : Vec3{0.20f, 0.26f, 0.11f}, high = dry ? Vec3{0.46f, 0.39f, 0.22f} : Vec3{0.44f, 0.50f, 0.24f};
        const float curve = lean * p.rng.range(0.35f, 1.0f);
        constexpr int parts = 8;
        for (int i = 0; i < parts; ++i) {
            const float t = float(i + 1) / parts;
            const Vec2 next = at + Vec2{curve * t * 46, -height / parts * (1 - 0.25f * std::abs(curve) * t)};
            const float width = lerp(dry ? 3.6f : 6.4f, dry ? 1.6f : 1.2f, t);
            p.stroke(at, next, width + 0.5f, width, lerp(low, high, t * light), dry ? 0.12f : 0.40f, lerp(0.40f, 1.0f, t));
            at = next;
        }
        if (dry && k % 3 != 0)
            for (int i = 0; i < 13; ++i) {
                const Vec2 q = at + Vec2{curve * float(i) * -1.5f, float(i) * 5.0f};
                p.stroke(q, q + polar(-kPi<float> / 2 + (i % 2 ? 0.55f : -0.55f), 13), 4.2f, 1.6f, high * p.rng.range(0.80f, 1.05f), 0.20f, 1);
            }
    }
}

}  // namespace

void buildFoliageTextures(WorldData& out) {
    constexpr auto layers = std::uint32_t(FoliageLayer::Count);
    constexpr std::uint32_t mips = 8;
    out.foliageColor = {kSize, kSize, layers, mips, {}};
    out.foliageNormal = {kSize, kSize, layers, mips, {}};
    out.foliageColor.levels.resize(std::size_t(mips) * layers);
    out.foliageNormal.levels.resize(std::size_t(mips) * layers);
    parallelFor(layers, [&](std::size_t i) {
        LeafPainter p(900 + std::uint32_t(i) * 13);
        switch (FoliageLayer(i)) {
            case FoliageLayer::Pine: drawPine(p); break;
            case FoliageLayer::Bark: drawBark(p); break;
            case FoliageLayer::Cypress: drawCypress(p); break;
            case FoliageLayer::Shrub: drawShrub(p, false); break;
            case FoliageLayer::Broom: drawShrub(p, true); break;
            case FoliageLayer::Grass: drawGrass(p, false); break;
            case FoliageLayer::DryGrass: drawGrass(p, true); break;
            case FoliageLayer::Count: break;
        }
        // Transparent texels hold the average leaf colour: the edge does not darken when filtered.
        Vec4 mean;
        float weight = 0;
        for (int y = 0; y < kSize; ++y)
            for (int x = 0; x < kSize; ++x) {
                const Vec4& c = p.color.at(x, y);
                mean = mean + Vec4{c.x, c.y, c.z, 0} * c.w;
                weight += c.w;
            }
        mean = mean * (1 / std::max(weight, 1.0f));
        for (int y = 0; y < kSize; ++y)
            for (int x = 0; x < kSize; ++x) {
                Vec4& c = p.color.at(x, y);
                c = {lerp(mean.x, c.x, c.w), lerp(mean.y, c.y, c.w), lerp(mean.z, c.z, c.w), c.w};
            }
        appendLayer(out.foliageColor, std::uint32_t(i), p.color, FoliageLayer(i) != FoliageLayer::Bark, false);
        appendLayer(out.foliageNormal, std::uint32_t(i), p.data, false, true);
    });
}

}  // namespace kromka
