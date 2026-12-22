// Vegetation: species models and placement on the terrain. Distant instances use pre-rendered views.
#include <map>

#include "core/parallel.hpp"
#include "core/random.hpp"
#include "world/builders.hpp"
#include "world/foliage.hpp"

namespace kromka {
namespace {

Color shade(float ao, float flex, float flutter, FoliageLayer layer) { return Color::rgb(ao, flex, flutter).withAlpha(std::uint8_t(layer)); }

// Crown builder: foliage cards and trunks in one mesh.
class PlantBuilder {
public:
    explicit PlantBuilder(std::uint32_t seed) : rng(seed) {}

    // A trunk or branch tapers along a polyline; the bark repeats along its height.
    void limb(std::span<const Vec3> path, float r0, float r1, int segments, float flex0, float flex1) {
        const auto base = std::uint32_t(mesh.vertices.size());
        float along = 0;
        for (std::size_t k = 0; k < path.size(); ++k) {
            const float t = float(k) / float(path.size() - 1);
            const Vec3 axis = normalize(path[std::min(k + 1, path.size() - 1)] - path[k > 0 ? k - 1 : 0]);
            const Vec3 u = normalize(cross(std::abs(axis.y) < 0.9f ? Vec3{0, 1, 0} : Vec3{1, 0, 0}, axis)), v = cross(axis, u);
            if (k > 0) along += distance(path[k], path[k - 1]);
            const float r = lerp(r0, r1, t);
            for (int i = 0; i <= segments; ++i) {
                const float a = 2 * kPi<float> * float(i) / float(segments);
                const Vec3 n = u * std::cos(a) + v * std::sin(a);
                mesh.vertices.push_back({path[k] + n * r, packNormal(n, 1), {float(i) / float(segments), along / 1.8f}, shade(lerp(0.75f, 0.55f, t), lerp(flex0, flex1, t), 0, FoliageLayer::Bark)});
            }
        }
        const auto stride = std::uint32_t(segments + 1);
        for (std::uint32_t k = 0; k + 1 < path.size(); ++k)
            for (std::uint32_t i = 0; i < std::uint32_t(segments); ++i) {
                const std::uint32_t a = base + k * stride + i;
                mesh.indices.insert(mesh.indices.end(), {a, a + 1, a + stride + 1, a, a + stride + 1, a + stride});
            }
    }

    // Card: base, growth direction, width; the normal comes from the crown centre so the volume reads softly.
    void card(const Vec3& base, const Vec3& along, const Vec3& across, const Vec3& crown, float ao, float flex, FoliageLayer layer) {
        const auto first = std::uint32_t(mesh.vertices.size());
        const auto add = [&](const Vec3& p, Vec2 uv, float bend) {
            const Vec3 n = normalize(p - crown, {0, 1, 0});
            mesh.vertices.push_back({p, packNormal(n, 1), uv, shade(ao, flex * bend, bend, layer)});
        };
        add(base - across, {0, 1}, 0.4f);
        add(base + across, {1, 1}, 0.4f);
        add(base + along + across, {1, 0}, 1);
        add(base + along - across, {0, 0}, 1);
        mesh.indices.insert(mesh.indices.end(), {first, first + 1, first + 2, first, first + 2, first + 3});
    }

    Vec3 direction() {
        const float y = rng.range(-1, 1), a = rng.range(0, 6.2832f), r = std::sqrt(1 - y * y);
        return {r * std::cos(a), y, r * std::sin(a)};
    }

    MeshData mesh;
    Rng rng;
};

Vec3 anyPerpendicular(const Vec3& d, float angle) {
    const Vec3 u = normalize(cross(std::abs(d.y) < 0.95f ? Vec3{0, 1, 0} : Vec3{1, 0, 0}, d)), v = cross(d, u);
    return u * std::cos(angle) + v * std::sin(angle);
}

// Stone pine: a bare bent trunk and a flat umbrella.
MeshData umbrellaPine(std::uint32_t seed, float height, float radius, int branches, int cards) {
    PlantBuilder b(seed);
    std::vector<Vec3> trunk;
    const float lean = b.rng.range(0.5f, 1.3f), turn = b.rng.range(0, 6.28f);
    for (int i = 0; i <= 7; ++i) {
        const float t = float(i) / 7;
        trunk.push_back({std::cos(turn) * lean * t * t + 0.18f * std::sin(t * 5), height * 0.80f * t, std::sin(turn) * lean * t * t});
    }
    trunk.front().y = -0.5f;
    b.limb(trunk, 0.27f, 0.13f, 8, 0, 0.25f);
    const Vec3 top = trunk.back(), crown = top + Vec3{0, -height * 0.05f, 0};
    std::vector<Vec3> tips;
    for (int k = 0; k < branches; ++k) {
        const float a = 6.2832f * (float(k) + b.rng.range(-0.3f, 0.3f)) / float(branches), reach = radius * b.rng.range(0.55f, 0.95f), start = b.rng.range(0.74f, 1.0f);
        const Vec3 from = lerp(trunk[5], top, (start - 0.74f) / 0.26f);
        const Vec3 to = top + Vec3{std::cos(a) * reach, height * (0.045f + 0.075f * (1 - sq(reach / radius))) + b.rng.range(-0.25f, 0.35f), std::sin(a) * reach};
        const std::array path{from, lerp(from, to, 0.45f) + Vec3{0, -0.30f, 0}, to};
        b.limb(path, 0.085f, 0.030f, 4, 0.2f, 0.45f);
        tips.push_back(to);
        tips.push_back(lerp(path[1], to, 0.5f));
    }
    for (int k = 0; k < cards; ++k) {
        const float a = b.rng.range(0, 6.2832f), r = radius * std::sqrt(b.rng.unit()), rim = r / radius;
        // The top is a shallow dome, the underside of the crown is flat.
        const float roof = height * 0.175f * std::sqrt(std::max(1 - rim * rim, 0.0f)) + 0.2f, layer = std::pow(b.rng.unit(), 0.55f);
        Vec3 p = top + Vec3{std::cos(a) * r, lerp(-0.25f, roof, layer), std::sin(a) * r};
        p += Vec3{gradientNoise(p.x * 0.8f, p.z * 0.8f, seed), 0.5f * gradientNoise(p.x * 0.6f, p.z * 0.6f, seed + 1), 0} * 0.55f;
        const Vec3 outward = normalize(Vec3{std::cos(a) * (0.35f + rim), 0.55f + 0.5f * layer - 0.5f * rim, std::sin(a) * (0.35f + rim)} + b.direction() * 0.45f);
        const float size = b.rng.range(1.05f, 1.55f);
        const float ao = lerp(0.42f, 1.0f, saturate(layer * 0.8f + 0.25f * rim));
        b.card(p - outward * (size * 0.45f), outward * size, anyPerpendicular(outward, b.rng.range(0, 6.28f)) * (size * 0.52f), crown - Vec3{0, height * 0.12f, 0}, ao, 0.45f, FoliageLayer::Pine);
    }
    return std::move(b.mesh);
}

// Black pine: tiers of branches, a cone with an uneven silhouette.
MeshData conePine(std::uint32_t seed, float height, float radius, int whorls, int perWhorl, int cardsPerBranch) {
    PlantBuilder b(seed);
    std::vector<Vec3> trunk;
    for (int i = 0; i <= 6; ++i) {
        const float t = float(i) / 6;
        trunk.push_back({0.16f * std::sin(t * 4), height * 0.97f * t, 0.12f * std::cos(t * 3)});
    }
    trunk.front().y = -0.5f;
    b.limb(trunk, 0.24f, 0.035f, 7, 0, 0.35f);
    for (int w = 0; w < whorls; ++w) {
        const float t = lerp(0.20f, 0.985f, std::pow((float(w) + 0.5f) / float(whorls), 0.92f)), y = height * 0.97f * t;
        const float reach = radius * std::pow(1 - t, 0.72f) * b.rng.range(0.78f, 1.12f) + 0.25f, phase = b.rng.range(0, 6.28f);
        for (int k = 0; k < perWhorl; ++k) {
            const float a = phase + 6.2832f * (float(k) + b.rng.range(-0.25f, 0.25f)) / float(perWhorl), l = reach * b.rng.range(0.72f, 1.08f);
            const Vec3 from{0.14f * std::sin(t * 4), y, 0.1f}, dir{std::cos(a), lerp(-0.16f, 0.42f, t), std::sin(a)};
            const Vec3 to = from + dir * l + Vec3{0, 0.10f * l, 0};
            if (l > 0.9f && cardsPerBranch > 2) {
                const std::array path{from, lerp(from, to, 0.5f) + Vec3{0, -0.05f * l, 0}, to};
                b.limb(path, 0.05f, 0.016f, 3, 0.2f, 0.45f);
            }
            for (int c = 0; c < cardsPerBranch; ++c) {
                const float u = (float(c) + 0.8f) / float(cardsPerBranch), size = lerp(1.35f, 0.85f, t) * b.rng.range(0.85f, 1.15f);
                const Vec3 p = lerp(from, to, lerp(0.30f, 1.0f, u));
                const Vec3 outward = normalize(dir + Vec3{0, 0.22f, 0} + b.direction() * 0.38f);
                const Vec3 flat = normalize(cross(outward, Vec3{0, 1, 0}) + Vec3{0, b.rng.range(-0.5f, 0.5f), 0});
                b.card(p - outward * (size * 0.40f), outward * size, flat * (size * 0.52f), {0, y - 0.9f, 0}, lerp(0.40f, 1.0f, u) * lerp(0.75f, 1.0f, t), 0.5f, FoliageLayer::Pine);
            }
        }
    }
    b.card({0, height * 0.90f, 0}, {0, height * 0.12f, 0}, {0.45f, 0, 0}, {0, height * 0.7f, 0}, 1, 0.5f, FoliageLayer::Pine);
    b.card({0, height * 0.90f, 0}, {0, height * 0.12f, 0}, {0, 0, 0.45f}, {0, height * 0.7f, 0}, 1, 0.5f, FoliageLayer::Pine);
    return std::move(b.mesh);
}

MeshData cypress(std::uint32_t seed, float height, float radius, int cards) {
    PlantBuilder b(seed);
    const std::array trunk{Vec3{0, -0.5f, 0}, Vec3{0, height * 0.3f, 0}, Vec3{0, height * 0.8f, 0}};
    b.limb(trunk, 0.15f, 0.05f, 6, 0, 0.2f);
    for (int k = 0; k < cards; ++k) {
        const float t = (float(k) + b.rng.unit()) / float(cards), y = height * lerp(0.03f, 0.93f, t);
        const float r = radius * std::pow(std::sin((0.10f + 0.90f * (1 - t)) * kPi<float> * 0.62f), 0.85f) * (t > 0.8f ? lerp(1.0f, 0.35f, (t - 0.8f) / 0.2f) : 1.0f);
        const float a = float(k) * 2.39996f, size = lerp(1.7f, 1.05f, t);
        const Vec3 out{std::cos(a), 0, std::sin(a)};
        const Vec3 p = out * (r * b.rng.range(0.35f, 0.80f)) + Vec3{0, y - size * 0.35f, 0};
        const Vec3 up = normalize(Vec3{0, 1, 0} + out * b.rng.range(-0.02f, 0.16f)), across = normalize(cross(up, out) + out * b.rng.range(-0.5f, 0.5f));
        b.card(p, up * size, across * (size * 0.36f), {0, y - 0.2f, 0}, b.rng.range(0.70f, 1.0f), 0.30f * t + 0.05f, FoliageLayer::Cypress);
    }
    return std::move(b.mesh);
}

MeshData shrub(std::uint32_t seed, float height, float radius, int cards, FoliageLayer layer) {
    PlantBuilder b(seed);
    for (int k = 0; k < cards; ++k) {
        const float a = float(k) * 2.39996f + b.rng.range(-0.3f, 0.3f), t = std::sqrt((float(k) + 0.5f) / float(cards)), r = radius * t * 0.72f;
        const Vec3 out{std::cos(a), 0, std::sin(a)};
        const float size = height * b.rng.range(0.72f, 1.05f) * (1 - 0.35f * t * t);
        const Vec3 up = normalize(Vec3{0, 1, 0} + out * (0.15f + 0.75f * t) + b.direction() * 0.18f);
        b.card(out * r + Vec3{0, -0.06f, 0}, up * size, normalize(cross(up, out) + out * b.rng.range(-0.6f, 0.6f)) * (size * 0.55f), {0, -height * 0.15f, 0}, lerp(0.70f, 1.0f, b.rng.unit()), 0.35f, layer);
    }
    return std::move(b.mesh);
}

MeshData grassTuft(std::uint32_t seed, float height, float width, FoliageLayer layer) {
    PlantBuilder b(seed);
    for (int k = 0; k < 3; ++k) {
        const float a = kPi<float> * (float(k) + b.rng.range(-0.15f, 0.15f)) / 3;
        const Vec3 across{std::cos(a), 0, std::sin(a)}, tilt{b.rng.range(-0.16f, 0.16f), 1, b.rng.range(-0.16f, 0.16f)};
        const auto first = std::uint32_t(b.mesh.vertices.size());
        const auto add = [&](const Vec3& p, Vec2 uv, float t) { b.mesh.vertices.push_back({p, packNormal(normalize(Vec3{0, 1, 0} + p * 0.3f), 1), uv, shade(lerp(0.45f, 1.0f, t), 0.62f * t, 0.5f * t, layer)}); };
        add(across * -width + Vec3{0, -0.04f, 0}, {0, 1}, 0);
        add(across * width + Vec3{0, -0.04f, 0}, {1, 1}, 0);
        add(across * width + tilt * height, {1, 0}, 1);
        add(across * -width + tilt * height, {0, 0}, 1);
        b.mesh.indices.insert(b.mesh.indices.end(), {first, first + 1, first + 2, first, first + 2, first + 3});
    }
    return std::move(b.mesh);
}

class VegetationBuilder {
public:
    explicit VegetationBuilder(const WorldContext& context) : c_(context) {}

    void build() {
        defineSpecies();
        scatterTrees();
        scatterShrubs();
        scatterGrass();
        plantRows();
        flush();
    }

private:
    enum Kind : std::uint32_t { UmbrellaA, UmbrellaB, ConeA, ConeB, Cypress, ShrubA, ShrubB, Broom, GrassGreen, GrassDry };

    void add(const MeshData& near, const MeshData* middle, float radius, float height, float middleDistance, float impostorDistance, float maxDistance, bool grass, bool shadow) {
        PlantSpecies s;
        s.near = c_.add(near);
        if (middle) s.middle = c_.add(*middle);
        s.radius = radius;
        s.height = height;
        s.middleDistance = middleDistance;
        s.impostorDistance = impostorDistance;
        s.maxDistance = maxDistance;
        s.grass = grass;
        s.castsShadow = shadow;
        if (!grass) {
            s.impostorSlot = std::uint32_t(c_.out.species.size());
            MeshBuilder quad;
            quad.color = Color{255, 255, 255, std::uint8_t(s.impostorSlot)};
            quad.quad({-radius, 0, 0}, {radius, 0, 0}, {radius, height, 0}, {-radius, height, 0}, {0, 1}, {1, 0});
            s.impostor = c_.add(quad.mesh);
        }
        c_.out.species.push_back(s);
    }
    static Vec2 extent(const MeshData& mesh) {
        float r = 0, h = 0;
        for (const Vertex& v : mesh.vertices) {
            r = std::max(r, std::hypot(v.position.x, v.position.z));
            h = std::max(h, v.position.y);
        }
        return {r * 1.01f, h * 1.01f};
    }

    void defineSpecies() {
        const auto tree = [&](const MeshData& near, const MeshData& middle, float middleDistance, float impostorDistance) {
            const Vec2 e = extent(near);
            add(near, &middle, e.x, e.y, middleDistance, impostorDistance, 3200, false, true);
        };
        tree(umbrellaPine(11, 10.5f, 4.3f, 13, 250), umbrellaPine(11, 10.5f, 4.3f, 7, 105), 42, 120);
        tree(umbrellaPine(12, 8.4f, 3.5f, 11, 210), umbrellaPine(12, 8.4f, 3.5f, 6, 90), 42, 115);
        tree(conePine(21, 13.0f, 3.3f, 15, 6, 4), conePine(21, 13.0f, 3.3f, 11, 5, 2), 42, 120);
        tree(conePine(22, 9.0f, 2.7f, 12, 5, 4), conePine(22, 9.0f, 2.7f, 9, 5, 2), 40, 110);
        tree(cypress(31, 11.0f, 1.05f, 150), cypress(31, 11.0f, 1.05f, 70), 45, 125);
        tree(shrub(41, 1.5f, 1.35f, 34, FoliageLayer::Shrub), shrub(41, 1.5f, 1.35f, 15, FoliageLayer::Shrub), 28, 75);
        tree(shrub(42, 1.0f, 1.10f, 26, FoliageLayer::Shrub), shrub(42, 1.0f, 1.10f, 12, FoliageLayer::Shrub), 24, 65);
        tree(shrub(43, 1.35f, 1.15f, 30, FoliageLayer::Broom), shrub(43, 1.35f, 1.15f, 14, FoliageLayer::Broom), 28, 75);
        add(grassTuft(51, 0.44f, 0.36f, FoliageLayer::Grass), nullptr, 0.5f, 0.5f, 1e9f, 1e9f, 95, true, false);
        add(grassTuft(52, 0.62f, 0.34f, FoliageLayer::DryGrass), nullptr, 0.5f, 0.7f, 1e9f, 1e9f, 110, true, false);
    }

    struct Placed {
        std::uint32_t kind;
        Instance instance;
    };
    void put(std::vector<Placed>& out, std::uint32_t kind, float x, float z, float scale, float turn, float tint, float sink = 0) const {
        const Vec3 p{x, c_.terrain.height(x, z) - sink, z};
        out.push_back({kind, {{p, scale}, {std::cos(turn), std::sin(turn), tint, c_.terrain.skyVisibility(x, z)}}});
    }
    bool reserved(float x, float z, float margin) const {
        for (const Vec4& r : c_.reserved)
            if (sq(x - r.x) + sq(z - r.z) < sq(r.w + margin)) return true;
        return false;
    }

    // Jittered grid: rows run in parallel, the result order does not depend on threads.
    template <class Body>
    void jitter(Vec2 lo, Vec2 hi, float cell, std::uint32_t seed, Body&& body) {
        const int rows = int((hi.y - lo.y) / cell), columns = int((hi.x - lo.x) / cell);
        std::vector<std::vector<Placed>> parts(static_cast<std::size_t>(rows));
        parallelFor(std::size_t(rows), [&](std::size_t r) {
            for (int c = 0; c < columns; ++c) {
                const std::uint32_t h = hash32(c, int(r), seed);
                Rng rng(h);
                const float x = lo.x + (float(c) + rng.unit()) * cell, z = lo.y + (float(r) + rng.unit()) * cell;
                body(x, z, rng, parts[r]);
            }
        });
        for (auto& part : parts) placed_.insert(placed_.end(), part.begin(), part.end());
    }

    void scatterTrees() {
        const Terrain& t = c_.terrain;
        jitter({-1500, -1500}, {1500, 900}, 6.6f, 811, [&](float x, float z, Rng& rng, std::vector<Placed>& out) {
            const float density = t.forestDensity(x, z);
            if (rng.unit() > density * density * 1.15f) return;
            const RoadsideInfo road = t.roadside(x, z);
            const float cliff = road.distance < 40 ? Terrain::cliffHeight(c_.track, road.lateral < 0 ? Side::Left : Side::Right, road.s) : 0.0f;
            if (road.distance < (cliff > 0.5f ? 4.6f : 5.4f)) return;
            // Near the sea the road must open a view: the first metres of the slope stay free of trees.
            const float y = t.height(x, z);
            if (road.distance < 60 && t.shoreDistance(x, z) < 95 && rng.unit() < 0.80f) return;
            if (y < 3 || t.normal(x, z, 2.5f).y < 0.76f || reserved(x, z, 3.5f)) return;
            const float stand = 0.5f + 0.9f * gradientNoise(x / 85.0f, z / 85.0f, 812);  // alternation of species
            std::uint32_t kind = stand > 0.52f ? (rng.chance(0.6f) ? UmbrellaA : UmbrellaB) : (rng.chance(0.55f) ? ConeA : ConeB);
            if (rng.chance(0.16f)) kind = kind <= UmbrellaB ? ConeB : UmbrellaB;
            put(out, kind, x, z, rng.range(0.72f, 1.22f), rng.range(0, 6.2832f), rng.unit(), 0.12f);
        });
    }

    void scatterShrubs() {
        const Terrain& t = c_.terrain;
        jitter({-760, -480}, {470, 660}, 3.1f, 821, [&](float x, float z, Rng& rng, std::vector<Placed>& out) {
            const RoadsideInfo road = t.roadside(x, z);
            if (road.distance < 1.5f || road.distance > 150) return;
            const float patch = 0.5f + 1.2f * fbm(x / 26.0f, z / 26.0f, 3, 822);
            const float near = smoothstep(130.0f, 12.0f, road.distance);
            if (rng.unit() > saturate(patch) * lerp(0.10f, 0.34f, near)) return;
            const float cliff = Terrain::cliffHeight(c_.track, road.lateral < 0 ? Side::Left : Side::Right, road.s);
            if (cliff > 0.5f && road.distance < 3.4f) return;
            if (t.height(x, z) < 1.8f || t.normal(x, z).y < 0.62f || reserved(x, z, 1.0f)) return;
            const float bloom = gradientNoise(x / 40.0f, z / 40.0f, 823);
            const std::uint32_t kind = bloom > 0.34f && rng.chance(0.5f) ? Broom : rng.chance(0.5f) ? ShrubA : ShrubB;
            // Shrubs are lower next to the road: they do not hide the corner.
            const float scale = rng.range(0.55f, 1.25f) * lerp(0.62f, 1.0f, smoothstep(1.5f, 7.0f, road.distance));
            put(out, kind, x, z, scale, rng.range(0, 6.2832f), rng.unit(), 0.08f);
        });
    }

    void scatterGrass() {
        const Terrain& t = c_.terrain;
        jitter({-760, -480}, {470, 660}, 0.72f, 831, [&](float x, float z, Rng& rng, std::vector<Placed>& out) {
            const RoadsideInfo road = t.roadside(x, z);
            if (road.distance < 0.35f || road.distance > 56) return;
            const float keep = lerp(0.86f, 0.09f, smoothstep(3.0f, 46.0f, road.distance)) * saturate(0.34f + 2.1f * fbm(x / 8.0f, z / 8.0f, 3, 832)) * smoothstep(0.2f, 1.4f, road.distance);
            if (rng.unit() > keep) return;
            const float cliff = Terrain::cliffHeight(c_.track, road.lateral < 0 ? Side::Left : Side::Right, road.s);
            if (cliff > 0.5f && road.distance < 3.4f) return;
            if (t.height(x, z) < 1.5f || t.normal(x, z).y < 0.66f || reserved(x, z, 0)) return;
            const std::uint32_t kind = gradientNoise(x / 17.0f, z / 17.0f, 833) + rng.range(-0.35f, 0.35f) > 0.16f ? GrassDry : GrassGreen;
            put(out, kind, x, z, rng.range(0.65f, 1.30f), rng.range(0, 6.2832f), rng.unit(), 0.03f);
        });
    }

    void plantRows() {
        // Cypresses along the start straight and an alley at the viewpoint beat the rhythm of speed.
        const Track& track = c_.track;
        Rng rng(841);
        const auto row = [&](double from, double to, double step, Side side, double beyond) {
            for (double s = from; s < to; s += step) {
                const double q = wrap(s, track.length());
                const TrackFrame f = track.frame(q);
                const double lateral = sideSign(side) * (Terrain::outerEdge(track, side, q) + beyond + double(rng.range(-0.3f, 0.3f)));
                const DVec3 p = f.position + f.right * lateral;
                if (reserved(float(p.x), float(p.z), 1.5f)) continue;
                put(placed_, Cypress, float(p.x), float(p.z), rng.range(0.62f, 0.92f), rng.range(0, 6.28f), rng.range(0.1f, 0.6f), 0.1f);
            }
        };
        row(-240, -24, 11.0, Side::Right, 3.6);
        row(20, 330, 15.5, Side::Left, 5.2);
        row(1462, 1548, 9.0, Side::Right, 4.0);
        row(2340, 2590, 14.0, Side::Right, 3.0);
        row(2616, 2780, 10.5, Side::Left, 3.0);
    }

    void flush() {
        // Instances of one species in one cell are contiguous: the cell is the unit of culling and detail selection.
        std::map<std::tuple<std::uint32_t, int, int>, std::vector<const Instance*>> cells;
        for (const Placed& p : placed_) {
            const PlantSpecies& s = c_.out.species[p.kind];
            const float size = s.grass ? 20.0f : p.kind >= ShrubA ? 48.0f : 72.0f;
            cells[{p.kind, int(std::floor(p.instance.position.x / size)), int(std::floor(p.instance.position.z / size))}].push_back(&p.instance);
        }
        for (const auto& [key, list] : cells) {
            PlantCell cell;
            cell.species = std::get<0>(key);
            cell.firstInstance = std::uint32_t(c_.out.instances.size());
            cell.count = std::uint32_t(list.size());
            const PlantSpecies& s = c_.out.species[cell.species];
            for (const Instance* i : list) {
                const Vec3 p = i->position.xyz(), r{s.radius * i->position.w, 0, s.radius * i->position.w};
                cell.bounds.add(p - r - Vec3{0, 0.5f, 0});
                cell.bounds.add(p + r + Vec3{0, s.height * i->position.w, 0});
                c_.out.instances.push_back(*i);
            }
            c_.out.cells.push_back(cell);
        }
    }

    const WorldContext& c_;
    std::vector<Placed> placed_;
};

}  // namespace

void buildVegetation(const WorldContext& context) { VegetationBuilder(context).build(); }

}  // namespace kromka
