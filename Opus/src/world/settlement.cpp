// Salt Cove village: houses, lighthouse, cafe at the viewpoint, breakwaters, boats, boulders and the catch fence at the hairpin.
#include "core/parallel.hpp"
#include "core/random.hpp"
#include "world/builders.hpp"
#include "world/materials.hpp"
#include "world/sign_atlas.hpp"

namespace kromka {
namespace {

Color tinted(Material m, const Vec3& tint = {1, 1, 1}) { return Color::rgb(std::sqrt(tint.x), std::sqrt(tint.y), std::sqrt(tint.z)).withAlpha(std::uint8_t(m)); }

struct HousePlan {
    float width{9}, depth{7}, eaves{5.6f}, pitch{0.42f};
    int floors{2};
    Vec3 wall{1, 1, 1}, shutter{0.07f, 0.16f, 0.13f};
    bool warm{}, annex{}, balcony{};
    std::uint32_t seed{};
};

class SettlementBuilder {
public:
    explicit SettlementBuilder(const WorldContext& context) : c_(context), track_(context.track) {}

    void build() {
        lighthouse({426, 626});
        houses();
        cafe();
        breakwaters();
        boats();
        boulders();
        catchFence();
    }

private:
    Mat4 at(Vec2 p, float turn, float y) const { return toMat4(Quat::axisAngle({0, 1, 0}, turn), {p.x, y, p.y}); }
    float ground(Vec2 p) const { return c_.terrain.height(p.x, p.y); }

    // Window in the plane z = 0, facing +z.
    void window(MeshBuilder& b, Vec2 center, Vec2 half, const Vec3& shutter, bool open) const {
        b.color = tinted(Material::WindowGlass);
        b.quad({center.x - half.x, center.y - half.y, -0.10f}, {center.x + half.x, center.y - half.y, -0.10f}, {center.x + half.x, center.y + half.y, -0.10f}, {center.x - half.x, center.y + half.y, -0.10f});
        b.color = tinted(Material::Plastic, {0.86f, 0.85f, 0.80f});
        for (const float s : {-1.0f, 1.0f}) {
            b.box({center.x + s * half.x, center.y, -0.03f}, {0.045f, half.y + 0.045f, 0.05f});
            b.box({center.x, center.y + s * half.y, -0.03f}, {half.x + 0.045f, 0.045f, 0.05f});
        }
        b.box({center.x, center.y, -0.07f}, {0.022f, half.y, 0.02f});
        b.box({center.x, center.y + half.y * 0.25f, -0.07f}, {half.x, 0.018f, 0.02f});
        b.color = tinted(Material::Concrete, {1.05f, 1.0f, 0.92f});
        b.box({center.x, center.y - half.y - 0.09f, 0.05f}, {half.x + 0.14f, 0.04f, 0.10f});
        b.color = tinted(Material::Wood, shutter * 1.6f);
        for (const float s : {-1.0f, 1.0f}) {
            if (open) b.box({center.x + s * (half.x * 1.5f + 0.06f), center.y, 0.030f}, {half.x * 0.48f, half.y + 0.03f, 0.022f});
            else b.box({center.x + s * half.x * 0.5f, center.y, 0.030f}, {half.x * 0.49f, half.y + 0.03f, 0.022f});
        }
    }

    // House shell with a gable roof; the ridge axis is X.
    void body(MeshBuilder& b, const HousePlan& h, Vec3 center, float width, float depth, float eaves, bool detailed) const {
        const float w = width / 2, d = depth / 2, ridge = eaves + d * h.pitch, x = center.x, z = center.z;
        const auto p = [&](float px, float py, float pz) { return Vec3{x + px, py, z + pz}; };
        b.color = tinted(Material::Masonry, {0.90f, 0.86f, 0.80f});
        b.box(p(0, -1.55f, 0), {w + 0.10f, 1.95f, d + 0.10f});
        b.color = tinted(h.warm ? Material::PlasterWarm : Material::Plaster, h.wall);
        b.quad(p(-w, 0.4f, d), p(w, 0.4f, d), p(w, eaves, d), p(-w, eaves, d));
        b.quad(p(w, 0.4f, -d), p(-w, 0.4f, -d), p(-w, eaves, -d), p(w, eaves, -d));
        for (const float s : {-1.0f, 1.0f}) {
            // Gable end.
            const std::uint32_t i = b.vertex(p(s * w, 0.4f, s * d), {s, 0, 0}, {}), j = b.vertex(p(s * w, 0.4f, -s * d), {s, 0, 0}, {}), k = b.vertex(p(s * w, eaves, -s * d), {s, 0, 0}, {}),
                                l = b.vertex(p(s * w, ridge, 0), {s, 0, 0}, {}), m = b.vertex(p(s * w, eaves, s * d), {s, 0, 0}, {});
            b.triangle(i, j, k);
            b.triangle(i, k, m);
            b.triangle(m, k, l);
        }
        // Roof slopes with overhangs and a cornice.
        const float over = 0.42f, drop = over * h.pitch, thick = 0.13f, end = w + 0.30f;
        for (const float s : {-1.0f, 1.0f}) {
            b.color = tinted(Material::RoofTiles, {0.95f, 0.92f, 0.90f});
            const Vec3 e0 = p(-end * s, eaves - drop + thick, s * (d + over)), e1 = p(end * s, eaves - drop + thick, s * (d + over)), r1 = p(end * s, ridge + thick, 0), r0 = p(-end * s, ridge + thick, 0);
            b.quad(e0, e1, r1, r0);
            if (!detailed) continue;
            b.color = tinted(Material::Wood, {0.55f, 0.50f, 0.45f});
            b.quad(e1 - Vec3{0, thick, 0}, e0 - Vec3{0, thick, 0}, r0 - Vec3{0, thick, 0}, r1 - Vec3{0, thick, 0});
            b.color = tinted(Material::RoofTiles, {0.8f, 0.76f, 0.74f});
            b.quad(e0 - Vec3{0, thick, 0}, e1 - Vec3{0, thick, 0}, e1, e0);
            for (const float side : {-1.0f, 1.0f}) {
                const Vec3 a = p(side * end, eaves - drop, s * (d + over)), c = p(side * end, ridge, 0);
                if (side * s > 0) b.quad(a, c, c + Vec3{0, thick, 0}, a + Vec3{0, thick, 0});
                else b.quad(c, a, a + Vec3{0, thick, 0}, c + Vec3{0, thick, 0});
            }
            b.color = tinted(Material::GalvanizedSteel, {0.7f, 0.7f, 0.7f});
            b.cylinder(p(-end, eaves - drop - 0.02f, s * (d + over + 0.05f)), p(end, eaves - drop - 0.02f, s * (d + over + 0.05f)), 0.055f, 0.055f, 6);
        }
        if (detailed) {
            b.color = tinted(Material::RoofTiles, {0.85f, 0.8f, 0.78f});
            b.cylinder(p(-end, ridge + thick, 0), p(end, ridge + thick, 0), 0.10f, 0.10f, 8);
        }
    }

    MeshData house(const HousePlan& h, bool detailed) const {
        MeshBuilder b;
        Rng rng(h.seed);
        body(b, h, {0, 0, 0}, h.width, h.depth, h.eaves, detailed);
        if (h.annex) body(b, h, {h.width * 0.5f + 1.6f, 0, 0.8f}, 4.4f, h.depth * 0.72f, h.eaves - 2.5f, detailed);
        const float w = h.width / 2, d = h.depth / 2, storey = (h.eaves - 0.4f) / float(h.floors);
        // Facades: the front looks towards +z.
        const Mat4 sides[4]{{}, toMat4(Quat::axisAngle({0, 1, 0}, kPi<float>), {}), toMat4(Quat::axisAngle({0, 1, 0}, kPi<float> / 2), {}), toMat4(Quat::axisAngle({0, 1, 0}, -kPi<float> / 2), {})};
        for (int s = 0; s < 4; ++s) {
            const bool gable = s >= 2;
            if (gable && h.annex && s == 2) continue;
            const float half = gable ? d : w, face = gable ? w : d;
            const int count = std::max(1, int(half * 2 / (gable ? 3.4f : 2.6f)));
            b.transform = sides[s] * Mat4::translation({0, 0, face + 0.004f});
            for (int f = 0; f < h.floors; ++f)
                for (int i = 0; i < count; ++i) {
                    const float x = half * (2 * (float(i) + 0.5f) / float(count) - 1), y = 0.4f + storey * (float(f) + 0.54f);
                    if (s == 0 && f == 0 && i == count / 2) {
                        // Door with steps and a canopy.
                        b.color = tinted(Material::Wood, h.shutter * 1.4f);
                        b.box({x, 1.45f, -0.03f}, {0.50f, 1.05f, 0.05f});
                        if (!detailed) continue;
                        b.color = tinted(Material::Concrete, {1.05f, 1.0f, 0.92f});
                        for (int k = 0; k < 3; ++k) b.box({x, 0.30f - 0.19f * float(k), 0.35f + 0.28f * float(k)}, {0.95f, 0.10f + 0.4f, 0.28f});
                        b.box({x, 2.58f, 0.02f}, {0.66f, 0.07f, 0.06f});
                        b.color = tinted(Material::RoofTiles, {0.95f, 0.92f, 0.90f});
                        b.quad({x - 0.95f, 2.72f, 0.95f}, {x + 0.95f, 2.72f, 0.95f}, {x + 0.95f, 3.05f, 0.0f}, {x - 0.95f, 3.05f, 0.0f});
                        continue;
                    }
                    if (rng.chance(0.10f)) continue;
                    const Vec2 half2{0.46f, f == 0 && h.floors == 1 ? 0.62f : 0.66f};
                    if (detailed) window(b, {x, y}, half2, h.shutter, rng.chance(0.75f));
                    else {
                        b.color = tinted(Material::WindowGlass);
                        b.quad({x - half2.x, y - half2.y, 0.01f}, {x + half2.x, y - half2.y, 0.01f}, {x + half2.x, y + half2.y, 0.01f}, {x - half2.x, y + half2.y, 0.01f});
                    }
                }
            if (s == 0 && h.balcony && h.floors > 1 && detailed) {
                const float y = 0.4f + storey;
                b.color = tinted(Material::Concrete, {1.05f, 1.02f, 0.95f});
                b.box({0, y, 0.60f}, {half * 0.72f, 0.08f, 0.62f});
                b.color = tinted(Material::DarkMetal);
                for (int k = 0; k <= 16; ++k) b.box({half * 0.70f * (float(k) / 8 - 1), y + 0.52f, 1.18f}, {0.010f, 0.46f, 0.010f});
                b.box({0, y + 1.0f, 1.18f}, {half * 0.72f, 0.022f, 0.022f});
                for (const float e : {-1.0f, 1.0f}) b.box({e * half * 0.71f, y + 1.0f, 0.60f}, {0.02f, 0.02f, 0.58f});
            }
        }
        b.transform = {};
        // Chimney.
        const float cx = -w * 0.45f, top = h.eaves + d * h.pitch + 0.75f;
        b.color = tinted(h.warm ? Material::PlasterWarm : Material::Plaster, h.wall);
        b.box({cx, top - 0.7f, 0.6f}, {0.28f, 0.75f, 0.24f});
        b.color = tinted(Material::RoofTiles, {0.8f, 0.76f, 0.74f});
        b.box({cx, top + 0.07f, 0.6f}, {0.36f, 0.05f, 0.32f});
        return std::move(b.mesh);
    }

    void placeHouse(const HousePlan& plan, Vec2 p, float turn) const {
        MeshData near = house(plan, true), far = house(plan, false);
        // The floor sits at the highest point of the footprint, the plinth hides the slope.
        float floor = -1e9f;
        for (const Vec2 q : {Vec2{-1, -1}, Vec2{1, -1}, Vec2{1, 1}, Vec2{-1, 1}, Vec2{0, 0}}) {
            const Vec3 corner = transformPoint(at(p, turn, 0), {q.x * plan.width / 2, 0, q.y * plan.depth / 2});
            floor = std::max(floor, ground({corner.x, corner.z}));
        }
        const Mat4 m = at(p, turn, floor - 0.15f);
        for (MeshData* mesh : {&near, &far})
            for (Vertex& v : mesh->vertices) {
                const float ao = float(v.normal[3]) / 32767.0f;
                v.position = transformPoint(m, v.position);
                v.normal = packNormal(transformVector(m, unpackNormal(v)), ao);
            }
        c_.addChunk(near, ChunkKind::Prop, 130, &far);
        c_.reserved.push_back({p.x, 0, p.y, std::hypot(plan.width, plan.depth) * 0.5f + (plan.annex ? 3.5f : 1.0f)});
    }

    void houses() {
        constexpr std::array palette{Vec3{1.0f, 1.0f, 0.98f}, Vec3{1.0f, 0.95f, 0.84f}, Vec3{0.98f, 0.86f, 0.74f}, Vec3{0.92f, 0.95f, 0.98f}};
        constexpr std::array shutters{Vec3{0.05f, 0.17f, 0.24f}, Vec3{0.07f, 0.17f, 0.10f}, Vec3{0.22f, 0.10f, 0.05f}, Vec3{0.16f, 0.27f, 0.28f}};
        struct Zone {
            Vec2 lo, hi;
            int count;
            float facing;  // where the facade looks: angle around the vertical
        };
        // Terraces above the start straight, the lighthouse cape, a farmstead at the pass and cottages behind the loop.
        for (const Zone& zone : {Zone{{338, -170}, {440, 250}, 13, -kPi<float> / 2}, Zone{{330, 430}, {420, 590}, 6, 0.4f}, Zone{{40, -90}, {240, 60}, 7, 0.0f}, Zone{{-690, 150}, {-560, 330}, 5, -0.6f}, Zone{{-60, 520}, {330, 640}, 3, 0.0f}}) {
            Rng rng(std::uint64_t(std::abs(zone.lo.x) * 7 + std::abs(zone.lo.y)));
            int placed = 0;
            for (int attempt = 0; attempt < 900 && placed < zone.count; ++attempt) {
                const Vec2 p{rng.range(zone.lo.x, zone.hi.x), rng.range(zone.lo.y, zone.hi.y)};
                HousePlan plan;
                plan.seed = rng.next();
                plan.width = rng.range(8.0f, 12.0f);
                plan.depth = rng.range(6.2f, 7.8f);
                plan.floors = rng.chance(0.65f) ? 2 : 1;
                plan.eaves = 0.4f + 2.85f * float(plan.floors);
                plan.pitch = rng.range(0.36f, 0.50f);
                plan.wall = palette[std::size_t(rng.index(4))];
                plan.shutter = shutters[std::size_t(rng.index(4))];
                plan.warm = rng.chance(0.28f);
                plan.annex = rng.chance(0.45f);
                plan.balcony = rng.chance(0.5f);
                if (c_.terrain.normal(p.x, p.y, 5).y < 0.90f || ground(p) < 5 || c_.terrain.roadside(p.x, p.y).distance < 15) continue;
                bool free = true;
                for (const Vec4& r : c_.reserved) free &= sq(p.x - r.x) + sq(p.y - r.z) > sq(r.w + 9.5f);
                if (!free) continue;
                placeHouse(plan, p, zone.facing + rng.range(-0.35f, 0.35f));
                ++placed;
            }
        }
    }

    void lighthouse(Vec2 p) {
        MeshBuilder b;
        const float base = ground(p) - 0.4f;
        b.transform = Mat4::translation({p.x, base, p.y});
        b.color = tinted(Material::Masonry, {0.95f, 0.92f, 0.86f});
        constexpr std::array foot{Vec2{4.6f, -2.5f}, Vec2{4.4f, 1.4f}, Vec2{3.5f, 1.5f}};
        b.lathe(foot, 32);
        const auto radius = [](float y) { return lerp(3.0f, 1.75f, std::pow(y / 19.5f, 0.8f)); };
        // White tower with two red bands.
        for (const auto& [y0, y1, red] : {std::tuple{1.4f, 5.4f, false}, std::tuple{5.4f, 9.0f, true}, std::tuple{9.0f, 12.6f, false}, std::tuple{12.6f, 16.0f, true}, std::tuple{16.0f, 19.5f, false}}) {
            b.color = tinted(Material::Plaster, red ? Vec3{0.62f, 0.070f, 0.045f} : Vec3{1.02f, 1.02f, 1.0f});
            std::vector<Vec2> profile;
            for (int i = 0; i <= 5; ++i) {
                const float y = lerp(y0, y1, float(i) / 5);
                profile.push_back({radius(y), y});
            }
            b.lathe(profile, 36, 1.0f);
        }
        b.color = tinted(Material::Concrete, {1.05f, 1.03f, 0.98f});
        constexpr std::array gallery{Vec2{1.75f, 19.3f}, Vec2{2.65f, 20.0f}, Vec2{2.75f, 20.05f}, Vec2{2.75f, 20.28f}, Vec2{1.35f, 20.30f}};
        b.lathe(gallery, 32, 0.4f);
        b.color = tinted(Material::DarkMetal);
        for (int i = 0; i < 24; ++i) {
            const float a = 2 * kPi<float> * float(i) / 24, n = 2 * kPi<float> * float(i + 1) / 24;
            const Vec3 q{2.62f * std::cos(a), 20.28f, 2.62f * std::sin(a)}, r{2.62f * std::cos(n), 20.28f, 2.62f * std::sin(n)};
            b.cylinder(q, q + Vec3{0, 1.05f, 0}, 0.022f, 0.022f, 5);
            for (const float y : {0.55f, 1.05f}) b.cylinder(q + Vec3{0, y, 0}, r + Vec3{0, y, 0}, 0.018f, 0.018f, 5);
        }
        b.color = tinted(Material::WindowGlass);
        constexpr std::array lantern{Vec2{1.25f, 20.75f}, Vec2{1.25f, 22.55f}};
        b.lathe(lantern, 10, 0.1f);
        b.color = tinted(Material::LampWarm, {0.5f, 0.5f, 0.5f});
        constexpr std::array lamp{Vec2{0.0f, 21.0f}, Vec2{0.42f, 21.2f}, Vec2{0.48f, 21.65f}, Vec2{0.42f, 22.1f}, Vec2{0.0f, 22.3f}};
        b.lathe(lamp, 12, 1.2f);
        b.color = tinted(Material::PaintedMetal, {0.55f, 0.06f, 0.04f});
        constexpr std::array cap{Vec2{1.45f, 22.50f}, Vec2{1.48f, 22.62f}, Vec2{1.05f, 23.25f}, Vec2{0.40f, 23.75f}, Vec2{0.12f, 23.90f}, Vec2{0.06f, 25.1f}, Vec2{0.0f, 25.15f}};
        b.lathe(cap, 24, 0.8f);
        b.color = tinted(Material::DarkMetal);
        for (int i = 0; i < 10; ++i) {
            const float a = 2 * kPi<float> * float(i) / 10;
            b.cylinder({1.27f * std::cos(a), 20.3f, 1.27f * std::sin(a)}, {1.27f * std::cos(a), 22.6f, 1.27f * std::sin(a)}, 0.035f, 0.035f, 5);
        }
        // Spiral windows and the door.
        for (int i = 0; i < 6; ++i) {
            const float y = 3.4f + 2.7f * float(i), a = -1.9f + 0.9f * float(i);
            b.transform = Mat4::translation({p.x, base, p.y}) * toMat4(Quat::axisAngle({0, 1, 0}, a), {}) * Mat4::translation({0, 0, radius(y) - 0.02f});
            b.color = tinted(Material::WindowGlass);
            b.box({0, y, 0}, {0.28f, 0.45f, 0.05f});
            b.color = tinted(Material::Concrete);
            b.box({0, y - 0.52f, 0.05f}, {0.40f, 0.06f, 0.12f});
            b.box({0, y + 0.50f, 0.03f}, {0.38f, 0.05f, 0.08f});
        }
        b.transform = {};
        c_.addChunk(b.mesh, ChunkKind::Prop);
        c_.reserved.push_back({p.x, 0, p.y, 13});
        HousePlan keeper;
        keeper.width = 8.5f;
        keeper.depth = 6.2f;
        keeper.floors = 1;
        keeper.eaves = 3.3f;
        keeper.wall = {1.0f, 1.0f, 0.98f};
        keeper.shutter = {0.30f, 0.06f, 0.04f};
        keeper.seed = 5;
        placeHouse(keeper, p + Vec2{-14, -8}, 0.5f);
    }

    void cafe() {
        // Pavilion on the viewpoint next to the fast bend.
        const double s = 452;
        const RoadBasis road = roadBasis(track_, s, 0);
        const TrackFrame f = track_.frame(s);
        const DVec3 center = f.position - f.right * (f.halfWidth + track_.sideProfile(Side::Left, s).barrierOffset + 9.5);
        const Vec2 p{float(center.x), float(center.z)};
        const float floor = std::max(ground(p), ground(p + Vec2{road.forward.x, road.forward.z} * 6.0f)) + 0.15f;
        MeshBuilder b;
        // The facade looks at the road.
        b.transform = Mat4::fromBasis(road.forward, {0, 1, 0}, road.right, {p.x, floor, p.y});
        b.color = tinted(Material::Concrete, {0.98f, 0.95f, 0.88f});
        b.box({0, -1.1f, 1.2f}, {8.2f, 1.15f, 4.6f});
        b.color = tinted(Material::PlasterWarm, {1.0f, 0.93f, 0.85f});
        b.box({0, 1.55f, -0.9f}, {6.2f, 1.55f, 2.1f});
        b.color = tinted(Material::Wood, {0.75f, 0.62f, 0.50f});
        b.box({0, 3.16f, -0.2f}, {6.7f, 0.10f, 3.0f});
        b.color = tinted(Material::WindowGlass);
        b.box({-1.4f, 1.55f, 1.21f}, {3.9f, 1.05f, 0.02f});
        b.color = tinted(Material::DarkMetal);
        for (int i = 0; i <= 6; ++i) b.box({-5.3f + 1.3f * float(i), 1.55f, 1.23f}, {0.035f, 1.08f, 0.03f});
        for (const float y : {0.48f, 2.62f}) b.box({-1.4f, y, 1.23f}, {3.95f, 0.035f, 0.03f});
        b.color = tinted(Material::Wood, {0.10f, 0.22f, 0.25f});
        b.box({4.2f, 1.1f, 1.22f}, {0.52f, 1.08f, 0.04f});
        const AtlasRect r = signRect(SignId::Shop);
        b.color = tinted(Material::Atlas);
        b.quad({-3.0f, 3.32f, 2.83f}, {3.0f, 3.32f, 2.83f}, {3.0f, 4.42f, 2.83f}, {-3.0f, 4.42f, 2.83f}, {r.lo.x, r.hi.y}, {r.hi.x, r.lo.y});
        b.color = tinted(Material::DarkMetal);
        b.box({0, 3.87f, 2.79f}, {3.06f, 0.60f, 0.03f});
        for (int k = 0; k < 9; ++k) {
            // Striped awning.
            b.color = tinted(Material::Fabric, k % 2 == 0 ? Vec3{0.72f, 0.18f, 0.08f} : Vec3{0.93f, 0.90f, 0.82f});
            const float x0 = -5.4f + 1.2f * float(k), x1 = x0 + 1.2f;
            b.quad({x0, 2.42f, 4.6f}, {x1, 2.42f, 4.6f}, {x1, 3.02f, 2.8f}, {x0, 3.02f, 2.8f});
            b.quad({x0, 2.20f, 4.6f}, {x1, 2.20f, 4.6f}, {x1, 2.42f, 4.6f}, {x0, 2.42f, 4.6f});
        }
        for (const float x : {-5.3f, 0.0f, 5.3f}) {
            b.color = tinted(Material::DarkMetal);
            b.cylinder({x, 0, 4.5f}, {x, 2.42f, 4.5f}, 0.035f, 0.035f, 8);
        }
        for (const float x : {-6.6f, -3.6f, 2.8f, 6.4f}) {
            // Tables and parasols.
            const float z = x < 0 ? 4.9f : 5.2f;
            b.color = tinted(Material::Wood, {0.8f, 0.62f, 0.45f});
            b.cylinder({x, 0.72f, z}, {x, 0.76f, z}, 0.42f, 0.42f, 14);
            b.color = tinted(Material::DarkMetal);
            b.cylinder({x, 0, z}, {x, 2.35f, z}, 0.024f, 0.024f, 6);
            for (const float side : {-0.75f, 0.75f}) {
                b.color = tinted(Material::Wood, {0.8f, 0.62f, 0.45f});
                b.box({x + side, 0.45f, z}, {0.20f, 0.02f, 0.20f});
                b.box({x + side * 1.25f, 0.72f, z}, {0.02f, 0.24f, 0.20f});
                b.color = tinted(Material::DarkMetal);
                for (const float lx : {-0.17f, 0.17f})
                    for (const float lz : {-0.17f, 0.17f}) b.box({x + side + lx, 0.22f, z + lz}, {0.012f, 0.22f, 0.012f});
            }
            b.color = tinted(Material::Fabric, {0.93f, 0.90f, 0.82f});
            const Mat4 keep = b.transform;
            b.transform = b.transform * Mat4::translation({x, 0, z});
            constexpr std::array canopy{Vec2{1.45f, 2.02f}, Vec2{1.42f, 2.10f}, Vec2{0.75f, 2.36f}, Vec2{0.0f, 2.48f}};
            b.lathe(canopy, 8, 0.2f);
            b.transform = keep;
        }
        b.transform = {};
        c_.addChunk(b.mesh, ChunkKind::Prop);
        c_.reserved.push_back({p.x, 0, p.y, 11});
    }

    // Rough stone: a sphere dented by noise, in the terrain vertex format.
    void boulder(MeshData& mesh, const Vec3& center, const Vec3& radius, std::uint32_t seed, int rows) const {
        const int columns = rows * 2;
        const auto point = [&](int r, int c) {
            const float v = kPi<float> * float(r) / float(rows), u = 2 * kPi<float> * float(c % columns) / float(columns);
            const Vec3 d{std::sin(v) * std::cos(u), std::cos(v), std::sin(v) * std::sin(u)};
            const float n = 1 + 0.30f * gradientNoise(d.x * 1.7f + d.y, d.z * 1.7f + d.y * 0.7f, seed) + 0.14f * gradientNoise(d.x * 4 + d.y * 2, d.z * 4 - d.y * 3, seed + 1);
            // Flat chips: points beyond random planes are pressed onto them.
            Vec3 q = d * n;
            for (std::uint32_t k = 0; k < 4; ++k) {
                Rng rng(seed * 31 + k);
                const Vec3 cut = normalize(Vec3{rng.range(-1, 1), rng.range(-0.3f, 1), rng.range(-1, 1)});
                const float beyond = dot(q, cut) - rng.range(0.62f, 0.85f);
                if (beyond > 0) q -= cut * (beyond * 0.85f);
            }
            return center + q * radius;
        };
        const auto base = std::uint32_t(mesh.vertices.size());
        for (int r = 0; r <= rows; ++r)
            for (int c = 0; c <= columns; ++c) {
                const Vec3 p = point(r, c);
                const Vec3 n = normalize(cross(point(std::min(r + 1, rows), c) - point(std::max(r - 1, 0), c), point(std::clamp(r, 1, rows - 1), c + 1) - point(std::clamp(r, 1, rows - 1), c + columns - 1)), {0, 1, 0});
                const Vec3 outward = dot(n, p - center) < 0 ? -n : n;
                const float ao = lerp(0.45f, 1.0f, saturate((p.y - center.y) / radius.y * 0.5f + 0.6f));
                mesh.vertices.push_back({p, packNormal(outward, 1), {0, 0}, Color::rgb(ao, 1, 0.9f, 1)});
            }
        const auto w = std::uint32_t(columns + 1);
        for (std::uint32_t r = 0; r < std::uint32_t(rows); ++r)
            for (std::uint32_t c = 0; c < std::uint32_t(columns); ++c) {
                const std::uint32_t a = base + r * w + c, b = a + 1, d = a + w, e = d + 1;
                mesh.indices.insert(mesh.indices.end(), {a, b, e, a, e, d});
            }
    }

    void breakwaters() {
        // Stone moles that gave the corner sequence its name.
        struct Mole {
            Vec2 from, to;
        };
        int index = 0;
        for (const Mole& m : {Mole{{70, 500}, {112, 600}}, Mole{{-60, 446}, {-44, 556}}, Mole{{-186, 494}, {-196, 590}}, Mole{{-330, 440}, {-352, 540}}, Mole{{352, 632}, {318, 716}}}) {
            MeshData near, far;
            Rng rng(1200 + std::uint64_t(index++));
            const Vec2 along = normalize(m.to - m.from), side{-along.y, along.x};
            const float len = length(m.to - m.from);
            for (float t = 0; t < len; t += 1.25f)
                for (int k = -1; k <= 1; ++k) {
                    const float r = rng.range(1.0f, 1.9f);
                    const Vec2 p = m.from + along * (t + rng.range(-0.6f, 0.6f)) + side * (float(k) * 2.0f + rng.range(-0.7f, 0.7f));
                    const float y = (k == 0 ? 0.95f : 0.05f) + rng.range(-0.35f, 0.35f) - 0.8f * smoothstep(len - 7, len, t);
                    const Vec3 size{r * rng.range(0.8f, 1.25f), r * rng.range(0.65f, 0.9f), r * rng.range(0.8f, 1.25f)};
                    const std::uint32_t seed = rng.next();
                    boulder(near, {p.x, y, p.y}, size, seed, 6);
                    boulder(far, {p.x, y, p.y}, size, seed, 3);
                }
            DrawChunk chunk;
            chunk.lods[0] = c_.add(near);
            chunk.lods[1] = c_.add(far);
            chunk.bounds = near.bounds();
            chunk.kind = ChunkKind::Terrain;
            chunk.lodDistance = 110;
            c_.out.chunks.push_back(chunk);
        }
    }

    void boulders() {
        // Boulders on the slopes along the road and by the water.
        constexpr float cell = 9, block = 144;
        for (float bz = -480; bz < 680; bz += block)
            for (float bx = -800; bx < 520; bx += block) {
                MeshData near, far;
                for (float z = bz; z < bz + block; z += cell)
                    for (float x = bx; x < bx + block; x += cell) {
                        Rng rng(hash32(int(x), int(z), 1301));
                        const Vec2 p{x + rng.unit() * cell, z + rng.unit() * cell};
                        const RoadsideInfo road = c_.terrain.roadside(p.x, p.y);
                        const float shore = c_.terrain.shoreDistance(p.x, p.y);
                        const float chance = shore < 16 && shore > -5 ? 0.62f : 0.07f * smoothstep(0.93f, 0.80f, c_.terrain.normal(p.x, p.y, 3).y) + 0.022f;
                        if (rng.unit() > chance || road.distance < 2.6f || road.distance > 220) continue;
                        const float cliff = road.distance < 6 ? Terrain::cliffHeight(track_, road.lateral < 0 ? Side::Left : Side::Right, road.s) : 0;
                        if (cliff > 0.5f) continue;
                        bool free = true;
                        for (const Vec4& r : c_.reserved) free &= sq(p.x - r.x) + sq(p.y - r.z) > sq(r.w);
                        if (!free) continue;
                        const float r = (shore < 16 ? rng.range(0.6f, 2.1f) : rng.range(0.35f, 1.25f)) * (road.distance < 5 ? 0.55f : 1.0f);
                        const Vec3 size{r * rng.range(0.8f, 1.3f), r * rng.range(0.55f, 0.85f), r * rng.range(0.8f, 1.3f)};
                        const std::uint32_t seed = rng.next();
                        const Vec3 center{p.x, ground(p) + size.y * 0.22f, p.y};
                        boulder(near, center, size, seed, 6);
                        boulder(far, center, size, seed, 3);
                    }
                if (near.indices.empty()) continue;
                DrawChunk chunk;
                chunk.lods[0] = c_.add(near);
                chunk.lods[1] = c_.add(far);
                chunk.bounds = near.bounds();
                chunk.kind = ChunkKind::Terrain;
                chunk.lodDistance = 70;
                chunk.maxDistance = 900;
                c_.out.chunks.push_back(chunk);
            }
    }

    void boats() {
        const auto hull = [&](MeshBuilder& b, float length, float beam, const Vec3& tint, const Vec3& stripe) {
            // Hull lines: sections from the transom to the bow.
            for (const bool band : {false, true}) {
                b.color = tinted(Material::PaintedMetal, band ? stripe : tint);
                std::vector<std::vector<Vec3>> rings;
                for (int i = 0; i <= 12; ++i) {
                    const float t = float(i) / 12, z = length * (0.5f - t), w = beam / 2 * std::pow(std::max(1 - std::pow(t, 2.6f), 0.0f), 0.6f) + 0.01f, sheer = 0.62f + 0.42f * t * t;
                    if (band) rings.push_back({{-w * 1.012f, sheer - 0.10f, z}, {-w * 1.012f, sheer, z}, {w * 1.012f, sheer, z}, {w * 1.012f, sheer - 0.10f, z}});
                    else rings.push_back({{-w, sheer, z}, {-w * 0.86f, 0.10f, z}, {-w * 0.35f, -0.35f, z}, {w * 0.35f, -0.35f, z}, {w * 0.86f, 0.10f, z}, {w, sheer, z}});
                }
                b.loft(rings, true, true, 0.5f);
            }
        };
        struct Boat {
            Vec2 at;
            float turn, length;
            bool sail;
        };
        int k = 0;
        for (const Boat& boat : {Boat{{196, 632}, 0.4f, 7.5f, false}, Boat{{232, 654}, 0.9f, 6.2f, false}, Boat{{150, 646}, -0.2f, 8.4f, false}, Boat{{12, 560}, 1.3f, 6.0f, false}, Boat{{-118, 590}, 0.7f, 7.0f, false},
                                 Boat{{330, 980}, 1.1f, 13.0f, true}, Boat{{-160, 1160}, -0.6f, 14.0f, true}, Boat{{620, 1420}, 0.5f, 13.0f, true}, Boat{{-720, 980}, 0.9f, 12.0f, true}, Boat{{-430, 700}, 2.0f, 11.0f, true}}) {
            MeshBuilder b;
            constexpr std::array stripes{Vec3{0.05f, 0.14f, 0.32f}, Vec3{0.55f, 0.06f, 0.04f}, Vec3{0.03f, 0.22f, 0.20f}};
            b.transform = at(boat.at, boat.turn, 0.0f) * toMat4(Quat::axisAngle({0, 0, 1}, boat.sail ? 0.12f : 0.02f), {});
            hull(b, boat.length, boat.length * 0.30f, {0.92f, 0.91f, 0.87f}, stripes[std::size_t(k++ % 3)]);
            b.color = tinted(Material::Wood, {0.95f, 0.75f, 0.52f});
            b.box({0, 0.58f, boat.length * 0.05f}, {boat.length * 0.11f, 0.03f, boat.length * 0.34f});
            b.color = tinted(Material::Plastic, {0.90f, 0.90f, 0.87f});
            b.beveledBox({0, 1.0f, -boat.length * 0.04f}, {boat.length * 0.085f, 0.48f, boat.length * 0.14f}, 0.12f);
            b.color = tinted(Material::WindowGlass);
            b.box({0, 1.12f, -boat.length * 0.04f}, {boat.length * 0.0862f, 0.16f, boat.length * 0.11f});
            b.color = tinted(Material::GalvanizedSteel);
            const float mast = boat.sail ? boat.length * 1.25f : boat.length * 0.55f;
            b.cylinder({0, 0.6f, -boat.length * 0.10f}, {0, 0.6f + mast, -boat.length * 0.10f}, 0.055f, 0.035f, 8);
            if (boat.sail) {
                b.color = tinted(Material::Fabric, {0.96f, 0.95f, 0.91f});
                const float z = -boat.length * 0.10f;
                // Mainsail and jib with a slight belly.
                for (const bool jib : {false, true}) {
                    std::vector<std::vector<Vec3>> rings;
                    for (int i = 0; i <= 8; ++i) {
                        const float t = float(i) / 8, y = lerp(1.7f, 0.5f + mast * (jib ? 0.86f : 0.97f), t), reach = boat.length * (jib ? 0.40f : 0.42f) * (1 - t) + 0.05f;
                        std::vector<Vec3> r;
                        for (int j = 0; j <= 5; ++j) {
                            const float u = float(j) / 5;
                            r.push_back({0.55f * std::sin(u * kPi<float>) * (1 - 0.6f * t), y, jib ? z - lerp(boat.length * 0.40f * (1 - t), 0.0f, u) - 0.1f : z + 0.08f + reach * u});
                        }
                        rings.push_back(std::move(r));
                    }
                    b.loft(rings, false, false, 1.2f);
                }
                b.color = tinted(Material::GalvanizedSteel);
                b.cylinder({0, 1.55f, z}, {0, 1.55f, z + boat.length * 0.44f}, 0.04f, 0.03f, 6);
            }
            b.transform = {};
            c_.addChunk(b.mesh, ChunkKind::Prop, 1e9f, nullptr, 3000, false);
        }
    }

    void catchFence() {
        // Catch fence behind the hairpin run-off and above the start wall.
        struct Span {
            Side side;
            double from, to, beyond;
            float height;
        };
        for (const Span& span : {Span{Side::Left, 1452, 1552, 1.5, 3.2f}, Span{Side::Left, -52, -6, 0.75, 2.6f}, Span{Side::Left, 12, 26, 0.75, 2.6f}}) {
            for (double from = span.from; from < span.to - 1; from += 20) {
                MeshBuilder sheet, frame;
                sheet.color = Color{225, 226, 230, std::uint8_t(Material::AtlasCutout)};
                frame.color = tinted(Material::GalvanizedSteel, {0.8f, 0.81f, 0.83f});
                const AtlasRect uv = signRect(SignId::Mesh);
                const auto foot = [&](double s) {
                    const double q = wrap(s, track_.length());
                    const TrackFrame f = track_.frame(q);
                    const double lateral = sideSign(span.side) * (f.halfWidth + track_.sideProfile(span.side, q).barrierOffset + span.beyond);
                    Vec3 p = toFloat(track_.surfacePoint(q, lateral));
                    if (std::abs(lateral) > Terrain::outerEdge(track_, span.side, q)) p.y = ground({p.x, p.z});
                    return p;
                };
                const double to = std::min(from + 20, span.to);
                const int panels = std::max(1, int((to - from) / 2.5));
                for (int i = 0; i <= panels; ++i) {
                    const Vec3 p = foot(lerp(from, to, double(i) / panels));
                    frame.cylinder(p - Vec3{0, 0.5f, 0}, p + Vec3{0, span.height + 0.05f, 0}, 0.038f, 0.038f, 8);
                    if (i == panels) break;
                    const Vec3 q = foot(lerp(from, to, double(i + 1) / panels));
                    for (float y = 0.05f; y < span.height - 0.1f; y += span.height / 2)
                        sheet.quad(p + Vec3{0, y, 0}, q + Vec3{0, y, 0}, q + Vec3{0, y + span.height / 2, 0}, p + Vec3{0, y + span.height / 2, 0}, {uv.lo.x, uv.hi.y}, {uv.hi.x, uv.lo.y});
                    for (const float y : {0.08f, span.height}) frame.cylinder(p + Vec3{0, y, 0}, q + Vec3{0, y, 0}, 0.016f, 0.016f, 5);
                }
                c_.addChunk(sheet.mesh, ChunkKind::Cutout, 1e9f, nullptr, 260, false);
                c_.addChunk(frame.mesh, ChunkKind::Prop, 1e9f, nullptr, 320);
            }
        }
    }

    const WorldContext& c_;
    const Track& track_;
};

}  // namespace

void buildSettlement(const WorldContext& context) { SettlementBuilder(context).build(); }

}  // namespace kromka
