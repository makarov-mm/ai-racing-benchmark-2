// Barriers along the whole track. The inner face matches the wall that the car hits.
#include "core/parallel.hpp"
#include "core/random.hpp"
#include "world/builders.hpp"
#include "world/materials.hpp"

namespace kromka {
namespace {

constexpr double kStep = 2.0;  // spacing of the collision walls

Color tinted(Material m, const Vec3& tint = {1, 1, 1}) { return Color::rgb(std::sqrt(tint.x), std::sqrt(tint.y), std::sqrt(tint.z)).withAlpha(std::uint8_t(m)); }

// A continuous stretch of one barrier type.
struct Run {
    Side side;
    BarrierKind kind;
    std::size_t first, count;  // steps of kStep
};

// Cross-section of the barrier: a point on its inner face, the direction away from the road and the vertical.
struct Section {
    Vec3 origin, right, up;
};

class BarrierBuilder {
public:
    explicit BarrierBuilder(const WorldContext& context) : c_(context), track_(context.track), steps_(std::size_t(std::llround(track_.length() / kStep))), ds_(track_.length() / double(steps_)) {}

    void build() {
        for (const Side side : {Side::Left, Side::Right})
            for (const Run& run : runs(side)) {
                constexpr std::size_t chunk = 20;
                for (std::size_t i = 0; i < run.count; i += chunk) {
                    const std::size_t n = std::min(chunk, run.count - i);
                    const bool head = i == 0, tail = i + n == run.count;
                    MeshBuilder near, far;
                    switch (run.kind) {
                        case BarrierKind::Guardrail: guardrail(near, far, side, run.first + i, n, head, tail); break;
                        case BarrierKind::ConcreteBlocks: blocks(near, far, side, run.first + i, n); break;
                        case BarrierKind::StoneWall: stoneWall(near, far, side, run.first + i, n, head, tail); break;
                        default: continue;
                    }
                    c_.addChunk(near.mesh, ChunkKind::Prop, run.kind == BarrierKind::StoneWall ? 90.0f : 55.0f, &far.mesh);
                }
            }
    }

private:
    std::vector<Run> runs(Side side) const {
        std::vector<Run> out;
        for (std::size_t i = 0; i < steps_; ++i) {
            const BarrierKind kind = track_.sideProfile(side, (double(i) + 0.5) * ds_).barrier;
            if (out.empty() || out.back().kind != kind) out.push_back({side, kind, i, 0});
            ++out.back().count;
        }
        return out;
    }

    Section place(Side side, double step) const {
        const double s = step * ds_, sign = sideSign(side);
        const TrackFrame f = track_.frame(s);
        const DVec3 p = track_.surfacePoint(s, sign * (f.halfWidth + track_.sideProfile(side, s).barrierOffset));
        return {toFloat(p), toFloat(f.right * sign), {0, 1, 0}};
    }
    static std::vector<Vec3> section(const Section& f, std::span<const Vec2> profile, bool reversed) {
        std::vector<Vec3> ring;
        for (const Vec2 p : profile) ring.push_back(f.origin + f.right * p.x + f.up * p.y);
        if (reversed) std::ranges::reverse(ring);
        return ring;
    }

    void guardrail(MeshBuilder& near, MeshBuilder& far, Side side, std::size_t first, std::size_t count, bool head, bool tail) const {
        // Double-wave profile: bulges towards the road, posts behind the beam.
        constexpr std::array wave{Vec2{0.080f, 0.452f}, Vec2{0.072f, 0.462f}, Vec2{0.012f, 0.500f}, Vec2{0.000f, 0.522f}, Vec2{0.012f, 0.546f}, Vec2{0.066f, 0.588f}, Vec2{0.072f, 0.608f}, Vec2{0.066f, 0.628f},
                                  Vec2{0.012f, 0.670f}, Vec2{0.000f, 0.694f}, Vec2{0.012f, 0.716f}, Vec2{0.072f, 0.754f}, Vec2{0.080f, 0.764f}};
        constexpr std::array plain{Vec2{0.02f, 0.452f}, Vec2{0.02f, 0.764f}};
        const bool flip = side == Side::Right;
        std::vector<std::vector<Vec3>> detailed, simple;
        for (std::size_t i = 0; i <= count; ++i) {
            Section f = place(side, double(first + i));
            // End sections dive into the ground and flare outwards.
            const float bend = head && i == 0 ? 1.0f : tail && i == count ? 1.0f : 0.0f;
            f.origin += f.right * (0.55f * bend) - Vec3{0, 0.42f * bend, 0};
            detailed.push_back(section(f, wave, flip));
            simple.push_back(section(f, plain, flip));
        }
        near.color = tinted(Material::GalvanizedSteel, {0.95f, 0.96f, 1.0f});
        near.loft(detailed, false, false, 1.2f);
        far.color = near.color;
        far.loft(simple, false, false);
        for (std::size_t i = 0; i < count; ++i) {
            const std::size_t k = first + i;
            if (k % 2 == 0) {
                const Section f = place(side, double(k) + 0.5);
                const Vec3 along = normalize(cross(f.right, f.up));
                near.color = tinted(Material::GalvanizedSteel, {0.72f, 0.72f, 0.74f});
                near.transform = Mat4::fromBasis(f.right, f.up, cross(f.right, f.up), f.origin);
                // Channel post, bracket and bolt.
                near.box({0.205f, 0.20f, 0}, {0.045f, 0.56f, 0.005f});
                near.box({0.165f, 0.20f, 0.028f}, {0.005f, 0.56f, 0.030f});
                near.box({0.250f, 0.20f, 0.028f}, {0.005f, 0.56f, 0.030f});
                near.box({0.115f, 0.608f, 0.012f}, {0.048f, 0.085f, 0.022f});
                near.cylinder({0.074f, 0.608f, 0.010f}, {0.058f, 0.608f, 0.010f}, 0.014f, 0.012f, 6);
                near.transform = {};
                (void)along;
            }
            if (k % 6 == 3) {
                // Reflector: amber on the right side, white on the left.
                const Section f = place(side, double(k) + 0.25);
                near.transform = Mat4::fromBasis(f.right, f.up, cross(f.right, f.up), f.origin);
                near.color = tinted(Material::DarkMetal);
                near.box({0.045f, 0.608f, 0}, {0.022f, 0.050f, 0.006f});
                near.color = tinted(Material::Reflector, side == Side::Right ? Vec3{1.0f, 0.34f, 0.02f} : Vec3{0.95f, 0.95f, 0.92f});
                near.box({0.036f, 0.608f, 0.007f}, {0.024f, 0.042f, 0.002f});
                near.box({0.036f, 0.608f, -0.007f}, {0.024f, 0.042f, 0.002f});
                near.transform = {};
            }
        }
    }

    void blocks(MeshBuilder& near, MeshBuilder& far, Side side, std::size_t first, std::size_t count) const {
        // Blocks 3.9 m long with a sloped foot, every other one carries painted stripes before the hairpin.
        constexpr std::array profile{Vec2{0.62f, -0.30f}, Vec2{0.62f, 0.09f}, Vec2{0.43f, 0.32f}, Vec2{0.385f, 0.84f}, Vec2{0.365f, 0.865f}, Vec2{0.235f, 0.865f}, Vec2{0.215f, 0.84f}, Vec2{0.17f, 0.32f}, Vec2{0.0f, 0.09f}, Vec2{0.0f, -0.30f}};
        const bool flip = side == Side::Left;
        for (std::size_t i = 0; i < count; i += 2) {
            const std::size_t k = first + i, end = std::min(k + 2, first + count);
            const double middle = double(k + end) * 0.5 * ds_;
            const bool marked = middle > track_.hairpinEntry() - 170 && middle < track_.hairpinApex() + 90;
            const bool red = (k / 2) % 2 == 0;
            const float shade = 0.82f + 0.30f * unitFloat(hash32(int(k), int(side), 71));
            const Color color = tinted(Material::Concrete, marked ? (red ? Vec3{0.92f, 0.13f, 0.08f} : Vec3{1.35f, 1.34f, 1.30f}) : Vec3{shade, shade * 0.99f, shade * 0.96f});
            std::vector<std::vector<Vec3>> rings;
            const int pieces = int(end - k) * 2;
            for (int j = 0; j <= pieces; ++j) {
                // A gap remains between the blocks, so their ends are visible.
                const double t = std::clamp(double(j) / pieces, 0.012, 0.988);
                rings.push_back(section(place(side, lerp(double(k), double(end), t)), profile, flip));
            }
            near.color = far.color = color;
            near.loft(rings, true, true, 0.35f);
            far.loft({rings.front(), rings.back()}, true, true, 0.35f);
            // Lifting loops and a reflector on the top face.
            const Section f = place(side, double(k + end) * 0.5);
            near.transform = Mat4::fromBasis(f.right, f.up, cross(f.right, f.up), f.origin);
            near.color = tinted(Material::DarkMetal);
            for (const float z : {-0.9f, 0.9f}) {
                const std::array loop{Vec3{0.30f, 0.85f, z - 0.07f}, Vec3{0.30f, 0.925f, z - 0.05f}, Vec3{0.30f, 0.925f, z + 0.05f}, Vec3{0.30f, 0.85f, z + 0.07f}};
                near.tube(loop, 0.009f, 5);
            }
            near.color = tinted(Material::Reflector, {1.0f, 0.30f, 0.03f});
            near.beveledBox({0.215f, 0.72f, 0}, {0.012f, 0.045f, 0.060f}, 0.006f);
            near.transform = {};
        }
    }

    void stoneWall(MeshBuilder& near, MeshBuilder& far, Side side, std::size_t first, std::size_t count, bool head, bool tail) const {
        // Limestone masonry with slabs on top; the height wanders slightly.
        const bool flip = side == Side::Left;
        const auto height = [&](double step) { return 0.88f + 0.05f * gradientNoise(float(step) * 0.31f, 3.0f, 81); };
        std::vector<std::vector<Vec3>> rings, simple;
        for (std::size_t i = 0; i <= count; ++i) {
            const double step = double(first + i);
            const Section f = place(side, step);
            const float h = height(step), wave = 0.02f * gradientNoise(float(step) * 0.8f, 9.0f, 82);
            const std::array profile{Vec2{0.52f, -0.45f}, Vec2{0.47f, h}, Vec2{0.05f + wave, h}, Vec2{0.0f, -0.45f}};
            rings.push_back(section(f, profile, flip));
            const std::array outline{Vec2{0.52f, -0.45f}, Vec2{0.49f, h + 0.10f}, Vec2{0.01f, h + 0.10f}, Vec2{0.0f, -0.45f}};
            simple.push_back(section(f, outline, flip));
        }
        near.color = far.color = tinted(Material::Masonry, {1.02f, 0.99f, 0.93f});
        near.loft(rings, true, head || tail, 0.3f);
        far.loft(simple, true, head || tail, 0.3f);
        // The cap slabs are laid unevenly, so the wall edge looks alive.
        for (std::size_t i = 0; i < count * 2; ++i) {
            const double step = double(first) + (double(i) + 0.5) * 0.5;
            const std::uint32_t h = hash32(int(first * 2 + i), int(side), 83);
            if (unitFloat(h) < 0.03f) continue;  // missing slab
            const Section f = place(side, step);
            const Vec3 along = cross(f.right, f.up);
            const Vec3 slope = normalize(place(side, step + 0.25).origin - place(side, step - 0.25).origin);
            const Vec3 axis = dot(slope, along) > 0 ? slope : -slope;
            const float yaw = (unitFloat(hash32(h)) - 0.5f) * 0.05f, tilt = (unitFloat(hash32(h + 1)) - 0.5f) * 0.035f;
            const Vec3 up = normalize(cross(axis, f.right) + f.right * tilt);
            const Vec3 right = normalize(rejectFrom(f.right + axis * yaw, up));
            near.transform = Mat4::fromBasis(right, up, cross(right, up), f.origin + f.right * 0.26f + Vec3{0, height(step) + 0.045f, 0});
            const float shade = 0.95f + 0.35f * (unitFloat(hash32(h + 2)) - 0.5f);
            near.color = tinted(Material::Concrete, Vec3{1.22f, 1.17f, 1.05f} * shade);
            near.beveledBox({0, 0, 0}, {0.275f + 0.02f * unitFloat(hash32(h + 3)), 0.050f, 0.485f}, 0.014f);
        }
        near.transform = {};
    }

    const WorldContext& c_;
    const Track& track_;
    std::size_t steps_;
    double ds_;
};

}  // namespace

void buildBarriers(const WorldContext& context) { BarrierBuilder(context).build(); }

}  // namespace kromka
