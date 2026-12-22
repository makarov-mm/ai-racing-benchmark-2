// Rockfall gallery: concrete roof, wall on the mountain side, columns towards the sea, lights, cables and signal lamps.
#include "core/random.hpp"
#include "world/builders.hpp"
#include "world/materials.hpp"
#include "world/sign_atlas.hpp"

namespace kromka {
namespace {

Color tinted(Material m, const Vec3& tint = {1, 1, 1}) { return Color::rgb(std::sqrt(tint.x), std::sqrt(tint.y), std::sqrt(tint.z)).withAlpha(std::uint8_t(m)); }

constexpr double kFrom = Track::kGalleryFrom, kTo = Track::kGalleryTo;
constexpr double kBay = 7.0;                     // column spacing
constexpr float kClear = float(Track::kGalleryClearHeight);
constexpr float kBeam = 0.55f, kSlab = 0.55f;    // height of the rib and the slab

class GalleryBuilder {
public:
    explicit GalleryBuilder(const WorldContext& context) : c_(context), track_(context.track) {}

    void build() {
        const int bays = int((kTo - kFrom) / kBay);
        // Two bays per chunk: culling also works inside the gallery.
        for (int i = 0; i < bays; i += 2) {
            MeshBuilder near, far;
            const int end = std::min(i + 2, bays);
            shell(near, i, end);
            shell(far, i, end);
            for (int k = i; k < end; ++k) {
                columns(near, k);
                columns(far, k);
                equipment(near, k);
            }
            c_.addChunk(near.mesh, ChunkKind::Prop, 170, &far.mesh);
        }
        portal(kFrom, true);
        portal(kTo, false);
        roofSoil();
    }

private:
    // Section frame: origin on the road axis, right and up without banking.
    struct Section {
        Vec3 origin, right, along;
        float left, wall;    // distances to the inner faces
        float along_{};
        Vec3 at(float x, float y) const { return origin + right * x + Vec3{0, y, 0}; }
    };
    Section section(double s) const {
        const TrackFrame f = track_.frame(s);
        Section q;
        q.origin = toFloat(f.position);
        q.right = toFloat(f.right);
        q.along = normalize(Vec3{float(f.tangent.x), 0, float(f.tangent.z)});
        q.left = float(f.halfWidth + track_.sideProfile(Side::Left, s).barrierOffset);
        q.wall = float(f.halfWidth + track_.sideProfile(Side::Right, s).barrierOffset);
        q.along_ = float(s);
        return q;
    }

    void strip(MeshBuilder& b, double s0, double s1, int pieces, const std::function<std::pair<Vec3, Vec3>(const Section&)>& edge) const {
        std::vector<std::vector<Vec3>> rings;
        for (int i = 0; i <= pieces; ++i) {
            const auto [a, c] = edge(section(lerp(s0, s1, double(i) / pieces)));
            rings.push_back({a, c});
        }
        b.loft(rings, false, false);
    }

    void shell(MeshBuilder& b, int from, int to) const {
        const double s0 = kFrom + from * kBay, s1 = kFrom + to * kBay;
        const int pieces = (to - from) * 3;
        // Inner surfaces: negative shading means "no sky visible".
        b.color = tinted(Material::Concrete, {0.92f, 0.90f, 0.86f});
        b.ao = -0.62f;
        strip(b, s0, s1, pieces, [](const Section& q) { return std::pair{q.at(q.wall, -0.5f), q.at(q.wall, 1.25f)}; });
        b.color = tinted(Material::Plaster, {0.78f, 0.77f, 0.74f});
        b.ao = -0.80f;
        strip(b, s0, s1, pieces, [](const Section& q) { return std::pair{q.at(q.wall, 1.25f), q.at(q.wall, 3.9f)}; });
        b.color = tinted(Material::Concrete, {0.80f, 0.78f, 0.75f});
        b.ao = -0.66f;
        strip(b, s0, s1, pieces, [](const Section& q) { return std::pair{q.at(q.wall, 3.9f), q.at(q.wall, kClear + kBeam)}; });
        b.ao = -0.60f;
        strip(b, s0, s1, pieces, [](const Section& q) { return std::pair{q.at(q.wall, kClear + kBeam), q.at(-q.left - 0.75f, kClear + kBeam)}; });
        // Outer surfaces: slab edge on the sea side and the cornice.
        b.ao = 0.9f;
        b.color = tinted(Material::Concrete, {0.95f, 0.93f, 0.88f});
        strip(b, s0, s1, pieces, [](const Section& q) { return std::pair{q.at(-q.left - 0.75f, kClear + kBeam), q.at(-q.left - 0.95f, kClear + kBeam + 0.08f)}; });
        strip(b, s0, s1, pieces, [](const Section& q) { return std::pair{q.at(-q.left - 0.95f, kClear + kBeam + 0.08f), q.at(-q.left - 0.95f, kClear + kBeam + kSlab)}; });
        strip(b, s0, s1, pieces, [](const Section& q) { return std::pair{q.at(-q.left - 0.95f, kClear + kBeam + kSlab), q.at(-q.left - 0.35f, kClear + kBeam + kSlab)}; });
        // Parapet between the columns: its inner face is the collision wall.
        b.color = tinted(Material::Concrete, {0.96f, 0.94f, 0.90f});
        b.ao = -0.75f;
        strip(b, s0, s1, pieces, [](const Section& q) { return std::pair{q.at(-q.left, 0.92f), q.at(-q.left, -0.5f)}; });
        b.ao = 0.85f;
        strip(b, s0, s1, pieces, [](const Section& q) { return std::pair{q.at(-q.left - 0.32f, 0.92f), q.at(-q.left, 0.92f)}; });
        b.ao = 0.8f;
        strip(b, s0, s1, pieces, [](const Section& q) { return std::pair{q.at(-q.left - 0.32f, -1.4f), q.at(-q.left - 0.32f, 0.92f)}; });
        // Hazard stripe on the wall and the parapet.
        b.color = tinted(Material::PaintedMetal, {0.85f, 0.62f, 0.10f});
        b.ao = -0.85f;
        strip(b, s0, s1, pieces, [](const Section& q) { return std::pair{q.at(q.wall - 0.004f, 1.02f), q.at(q.wall - 0.004f, 1.20f)}; });
        b.ao = 1;
    }

    void place(MeshBuilder& b, const Section& q, float x, float y) const { b.transform = Mat4::fromBasis(q.right, {0, 1, 0}, -q.along, q.at(x, y)); }

    void columns(MeshBuilder& b, int bay) const {
        const Section q = section(kFrom + bay * kBay + 0.35);
        // The column widens towards the top, the slab rib runs across.
        b.color = tinted(Material::Concrete, {0.97f, 0.95f, 0.90f});
        b.ao = 0.78f;
        std::vector<std::vector<Vec3>> rings;
        for (const auto& [y, x0, x1, half] : {std::tuple{-1.4f, 0.02f, 0.66f, 0.33f}, std::tuple{3.6f, 0.02f, 0.66f, 0.33f}, std::tuple{kClear, -0.55f, 0.75f, 0.33f}}) {
            const float x = -q.left;
            rings.push_back({q.at(x - x0, y) - q.along * half, q.at(x - x0, y) + q.along * half, q.at(x - x1, y) + q.along * half, q.at(x - x1, y) - q.along * half});
        }
        b.loft(rings, true, false, 0.2f);
        b.ao = -0.55f;
        b.color = tinted(Material::Concrete, {0.80f, 0.78f, 0.75f});
        place(b, q, 0, kClear + kBeam / 2);
        const float span = (q.wall + q.left + 0.75f) / 2, center = (q.wall - q.left - 0.75f) / 2;
        b.box({center, 0, 0}, {span, kBeam / 2, 0.30f});
        // Pilaster at the wall.
        b.box({q.wall - 0.12f, -kBeam / 2 - kClear / 2 + 0.6f, 0}, {0.14f, kClear / 2 + 0.7f, 0.26f});
        b.transform = {};
        b.ao = 1;
    }

    void equipment(MeshBuilder& b, int bay) const {
        const double s = kFrom + bay * kBay;
        // A luminaire in every second bay under the slab, closer to the wall.
        if (bay % 2 == 0) {
            const Section q = section(s + kBay * 0.5 + 0.35);
            place(b, q, 1.9f, kClear + kBeam - 0.02f);
            b.ao = -0.7f;
            b.color = tinted(Material::DarkMetal, {2.6f, 2.6f, 2.7f});
            b.beveledBox({0, -0.075f, 0}, {0.17f, 0.065f, 0.78f}, 0.02f);
            b.cylinder({0, 0.02f, -0.55f}, {0, -0.03f, -0.55f}, 0.02f, 0.02f, 6);
            b.cylinder({0, 0.02f, 0.55f}, {0, -0.03f, 0.55f}, 0.02f, 0.02f, 6);
            b.color = tinted(Material::LampWarm);
            b.box({0, -0.143f, 0}, {0.13f, 0.004f, 0.72f});
            b.transform = {};
            StaticLight lamp;
            lamp.position = q.at(1.9f, kClear + kBeam - 0.24f);
            lamp.color = Vec3{1.0f, 0.68f, 0.36f} * 46.0f;
            lamp.direction = {0, -1, 0};
            lamp.radius = 15;
            lamp.innerCosine = 0.75f;
            lamp.outerCosine = -0.05f;
            c_.out.lights.push_back(lamp);
        }
        // Cable tray, thick cable and pipe along the wall.
        b.ao = -0.6f;
        const auto line = [&](float x, float y, float radius, float sag, int segments) {
            std::vector<Vec3> path;
            for (int i = 0; i <= 7; ++i) {
                const float t = float(i) / 7;
                const Section q = section(s + kBay * double(t));
                path.push_back(q.at(q.wall - x, y - sag * std::sin(t * kPi<float>)));
            }
            b.tube(path, radius, segments);
        };
        b.color = tinted(Material::Plastic, {0.030f, 0.030f, 0.032f});
        line(0.16f, 4.36f, 0.030f, 0.05f, 6);
        line(0.21f, 4.31f, 0.022f, 0.09f, 6);
        line(0.11f, 4.30f, 0.018f, 0.03f, 5);
        b.color = tinted(Material::GalvanizedSteel, {0.8f, 0.8f, 0.82f});
        line(0.13f, 4.62f, 0.055f, 0, 8);
        for (const double t : {0.25, 0.75}) {
            const Section q = section(s + kBay * t);
            place(b, q, q.wall - 0.14f, 4.24f);
            b.box({0, 0, 0}, {0.14f, 0.012f, 0.025f});
            b.box({0.12f, 0.22f, 0}, {0.012f, 0.24f, 0.025f});
            b.transform = {};
        }
        // Reflectors and lights along the parapet.
        const Section m = section(s + kBay * 0.5 + 0.35);
        place(b, m, -m.left + 0.012f, 0.70f);
        b.color = tinted(Material::DarkMetal);
        b.box({0, 0, 0}, {0.012f, 0.055f, 0.075f});
        b.color = tinted(bay % 2 == 0 ? Material::SignalAmber : Material::Reflector, bay % 2 == 0 ? Vec3{1, 1, 1} : Vec3{0.95f, 0.95f, 0.9f});
        b.box({0.014f, 0, 0}, {0.004f, 0.038f, 0.055f});
        b.transform = {};
        place(b, m, m.wall - 0.012f, 0.72f);
        b.color = tinted(Material::DarkMetal);
        b.box({0, 0, 0}, {0.012f, 0.050f, 0.090f});
        b.color = tinted(Material::Reflector, {1.0f, 0.16f, 0.05f});
        b.box({-0.014f, 0, 0}, {0.004f, 0.034f, 0.070f});
        b.transform = {};
        // Cabinets, emergency phone niche and fire hydrant.
        if (bay % 5 == 2) {
            const Section q = section(s + 2.4);
            place(b, q, q.wall - 0.14f, 1.75f);
            b.color = tinted(Material::PaintedMetal, {0.62f, 0.035f, 0.025f});
            b.beveledBox({0, 0, 0}, {0.13f, 0.42f, 0.34f}, 0.015f);
            b.color = tinted(Material::Plastic, {0.9f, 0.9f, 0.88f});
            b.box({-0.134f, 0.12f, 0}, {0.003f, 0.10f, 0.18f});
            b.transform = {};
        }
        if (bay % 5 == 4) {
            const Section q = section(s + 4.6);
            place(b, q, q.wall - 0.10f, 1.95f);
            b.color = tinted(Material::PaintedMetal, {0.33f, 0.36f, 0.37f});
            b.beveledBox({0, 0, -0.45f}, {0.10f, 0.62f, 0.40f}, 0.012f);
            b.beveledBox({0, 0.10f, 0.42f}, {0.09f, 0.45f, 0.30f}, 0.012f);
            b.color = tinted(Material::SignalGreen);
            b.box({-0.102f, 0.48f, -0.70f}, {0.004f, 0.02f, 0.02f});
            b.transform = {};
        }
        b.ao = 1;
    }

    void portal(double s, bool entry) const {
        MeshBuilder b;
        const Section q = section(s);
        const float face = entry ? -1.0f : 1.0f;
        b.transform = Mat4::fromBasis(q.right, {0, 1, 0}, -q.along, q.origin);
        b.color = tinted(Material::Concrete, {1.02f, 0.99f, 0.93f});
        const float zFace = -face * 0.0f;
        // Portal frame: beam, support on the sea side and a splay towards the mountain.
        const float left = -q.left - 1.05f, right = q.wall, top = kClear + kBeam + kSlab + 0.55f;
        const float depth = 0.45f;
        b.ao = 0.95f;
        b.beveledBox({(left + right + 1.1f) / 2, (kClear + top) / 2, zFace}, {(right + 1.1f - left) / 2, (top - kClear) / 2, depth}, 0.05f);
        b.beveledBox({left + 0.50f, kClear / 2 - 0.9f, zFace}, {0.52f, kClear / 2 + 0.95f, depth}, 0.04f);
        b.beveledBox({right + 0.60f, kClear / 2 - 0.4f, zFace}, {0.59f, kClear / 2 + 0.45f, depth}, 0.04f);
        // The retaining wall steps down along the slope.
        for (int i = 0; i < 4; ++i) b.beveledBox({right + 1.9f + 1.5f * float(i), 2.8f - 0.45f * float(i), zFace}, {0.80f, 4.2f - 0.55f * float(i), 0.34f}, 0.04f);
        // Stripes on the support ends and the crash wedge.
        for (int k = 0; k < 6; ++k) {
            b.color = tinted(Material::PaintedMetal, k % 2 == 0 ? Vec3{0.85f, 0.10f, 0.06f} : Vec3{0.92f, 0.92f, 0.88f});
            b.box({right + 0.35f, 0.35f + 0.36f * float(k), -face * -(depth + 0.004f)}, {0.33f, 0.18f, 0.006f});
            b.box({left + 0.50f, 0.35f + 0.36f * float(k), -face * -(depth + 0.004f)}, {0.44f, 0.18f, 0.006f});
        }
        // Signal lamps above the entrance: green along the driving direction, red on the reverse side.
        for (const float x : {-1.9f, 1.9f}) {
            b.color = tinted(Material::DarkMetal);
            b.beveledBox({x, kClear + 0.62f, face * (depth + 0.09f)}, {0.27f, 0.27f, 0.09f}, 0.02f);
            b.color = tinted(entry ? Material::SignalGreen : Material::SignalRed);
            const float z = face * (depth + 0.185f);
            const Vec3 a{x, kClear + 0.45f, z}, w{0.035f, 0, 0};
            if (entry) {
                b.box({x, kClear + 0.66f, z}, {0.028f, 0.14f, 0.004f});
                b.quad(a + Vec3{-0.13f, 0.17f, 0}, a - w, a + w, a + Vec3{-0.08f, 0.20f, 0});
                b.quad(a - w, a + Vec3{0.13f, 0.17f, 0}, a + Vec3{0.08f, 0.20f, 0}, a + w);
            } else {
                for (const float d : {-1.0f, 1.0f}) b.quad({x - 0.15f, kClear + 0.62f - 0.13f * d, z}, {x - 0.11f, kClear + 0.62f - 0.17f * d, z}, {x + 0.15f, kClear + 0.62f + 0.13f * d, z}, {x + 0.11f, kClear + 0.62f + 0.17f * d, z});
            }
        }
        b.color = tinted(Material::SignalAmber);
        for (const float x : {left + 0.5f, right + 0.35f}) {
            b.color = tinted(Material::DarkMetal);
            b.cylinder({x, 2.75f, face * depth}, {x, 2.75f, face * (depth + 0.10f)}, 0.14f, 0.14f, 16);
            b.color = tinted(Material::SignalAmber);
            b.cylinder({x, 2.75f, face * (depth + 0.10f)}, {x, 2.75f, face * (depth + 0.115f)}, 0.11f, 0.10f, 16);
        }
        b.transform = {};
        c_.addChunk(b.mesh, ChunkKind::Prop);
    }

    void roofSoil() const {
        // The fill on the roof continues the slope: gravel and grass over the slab.
        constexpr int columns = 9;
        const int rows = int((kTo - kFrom) / 2.0) + 1;
        MeshData mesh;
        const auto point = [&](int r, int c) {
            const double s = kFrom + 0.3 + (kTo - kFrom - 0.6) * double(r) / (rows - 1);
            const Section q = section(s);
            const float t = float(c) / (columns - 1), x = lerp(-q.left - 0.45f, q.wall + 4.6f, t);
            Vec3 p = q.at(x, kClear + kBeam + kSlab - 0.02f + 0.55f * smoothstep(0.0f, 0.5f, t) + 0.16f * fbm(float(s) / 3.0f, x / 2.0f, 3, 91));
            const float ground = c_.terrain.height(p.x, p.z);
            const float merge = smoothstep(0.72f, 1.0f, t);
            p.y = lerp(p.y, ground - 0.25f, merge);
            return p;
        };
        for (int r = 0; r < rows; ++r)
            for (int c = 0; c < columns; ++c) {
                const Vec3 p = point(r, c);
                const Vec3 n = normalize(cross(point(std::min(r + 1, rows - 1), c) - point(std::max(r - 1, 0), c), point(r, std::max(c - 1, 0)) - point(r, std::min(c + 1, columns - 1))));
                const float t = float(c) / (columns - 1);
                mesh.vertices.push_back({p, packNormal(n.y > 0 ? n : -n, 1), {0.05f, 0.9f - 0.6f * t}, Color::rgb(0.92f, c_.terrain.sunVisibility(p + Vec3{0, 1, 0}), 0.95f, 0.10f)});
            }
        for (std::uint32_t r = 0; r + 1 < std::uint32_t(rows); ++r)
            for (std::uint32_t c = 0; c + 1 < std::uint32_t(columns); ++c) {
                const std::uint32_t a = r * columns + c, b = a + 1, d = a + columns, e = d + 1;
                mesh.indices.insert(mesh.indices.end(), {a, b, e, a, e, d});
            }
        c_.addChunk(mesh, ChunkKind::Terrain);
    }

    const WorldContext& c_;
    const Track& track_;
};

}  // namespace

void buildGallery(const WorldContext& context) { GalleryBuilder(context).build(); }

}  // namespace kromka
