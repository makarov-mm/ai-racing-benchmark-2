// Roadside furniture: start arch, boards before the hairpin, chevrons, signs, lamps, power line, banners.
#include "core/random.hpp"
#include "world/builders.hpp"
#include "world/materials.hpp"
#include "world/sign_atlas.hpp"

namespace kromka {
namespace {

Color tinted(Material m, const Vec3& tint = {1, 1, 1}) { return Color::rgb(std::sqrt(tint.x), std::sqrt(tint.y), std::sqrt(tint.z)).withAlpha(std::uint8_t(m)); }

class RoadsideBuilder {
public:
    explicit RoadsideBuilder(const WorldContext& context) : c_(context), track_(context.track) {}

    void build() {
        startArch();
        brakingBoards();
        chevrons();
        warningSigns();
        streetLamps();
        powerLine();
        banners();
        markerPosts();
    }

private:
    double edge(Side side, double s) const { return track_.frame(s).halfWidth + track_.sideProfile(side, s).barrierOffset; }

    // Point behind the barrier at terrain height and an "along the road" frame.
    RoadBasis outside(Side side, double s, double beyond) const {
        RoadBasis b = roadBasis(track_, s, 0);
        const TrackFrame f = track_.frame(s);
        const DVec3 p = f.position + f.right * (sideSign(side) * (edge(side, s) + beyond));
        b.origin = toFloat(p);
        const double strip = Terrain::outerEdge(track_, side, s) - edge(side, s);
        b.origin.y = beyond < strip ? float(track_.surfacePoint(s, sideSign(side) * (edge(side, s) + beyond)).y) : c_.terrain.height(b.origin.x, b.origin.z);
        return b;
    }

    // Sheet with artwork from the atlas: its face looks along the frame normal, the back is grey metal.
    void sheet(MeshBuilder& b, SignId id, float width, float height, float y) const {
        const AtlasRect r = signRect(id);
        b.color = tinted(Material::Atlas);
        b.quad({-width / 2, y, 0.012f}, {width / 2, y, 0.012f}, {width / 2, y + height, 0.012f}, {-width / 2, y + height, 0.012f}, {r.lo.x, r.hi.y}, {r.hi.x, r.lo.y});
        b.color = tinted(Material::GalvanizedSteel, {0.75f, 0.76f, 0.78f});
        b.box({0, y + height / 2, 0}, {width / 2 + 0.012f, height / 2 + 0.012f, 0.010f});
    }
    void post(MeshBuilder& b, float x, float height, float radius = 0.034f, float depth = 0.6f) const {
        b.color = tinted(Material::GalvanizedSteel, {0.85f, 0.86f, 0.88f});
        b.cylinder({x, -depth, -0.045f}, {x, height, -0.045f}, radius, radius, 10);
        b.color = tinted(Material::Concrete, {0.9f, 0.9f, 0.88f});
        b.cylinder({x, -depth, -0.045f}, {x, 0.06f, -0.045f}, 0.16f, 0.13f, 10);
    }
    // Sign frame: faces the approaching car.
    static Mat4 facing(const RoadBasis& b, float yaw = 0) {
        return Mat4::fromBasis(b.right, {0, 1, 0}, -b.forward, b.origin) * toMat4(Quat::axisAngle({0, 1, 0}, yaw), {});
    }

    void startArch() const {
        const RoadBasis road = roadBasis(track_, Track::kArchS, 0);
        const auto left = float(edge(Side::Left, Track::kArchS)) + 1.15f, right = float(edge(Side::Right, Track::kArchS)) + 1.25f;
        MeshBuilder b;
        b.transform = Mat4::fromBasis(road.right, {0, 1, 0}, -road.forward, road.origin);
        constexpr float beamLow = 6.05f, beamHigh = 7.55f, half = 0.52f;
        const Color frame = tinted(Material::DarkMetal, {1.6f, 1.65f, 1.8f}), shell = tinted(Material::PaintedMetal, {0.030f, 0.045f, 0.070f});

        // Supports: a truss inside a tapered shell.
        for (const float side : {-1.0f, 1.0f}) {
            const float x = side < 0 ? -left : right;
            b.color = tinted(Material::Concrete, {0.95f, 0.94f, 0.90f});
            b.beveledBox({x, 0.10f, 0}, {0.75f, 0.75f, 0.85f}, 0.06f);
            b.color = frame;
            for (const float dx : {-0.36f, 0.36f})
                for (const float dz : {-0.42f, 0.42f}) b.cylinder({x + dx, 0.8f, dz}, {x + dx, beamHigh, dz}, 0.050f, 0.050f, 10);
            for (int k = 0; k < 8; ++k) {
                const float y0 = 0.9f + 0.78f * float(k), y1 = y0 + 0.78f, flip = k % 2 == 0 ? 1.0f : -1.0f;
                for (const float dz : {-0.42f, 0.42f}) b.cylinder({x - 0.36f * flip, y0, dz}, {x + 0.36f * flip, y1, dz}, 0.022f, 0.022f, 6);
                for (const float dx : {-0.36f, 0.36f}) b.cylinder({x + dx, y0, -0.42f * flip}, {x + dx, y1, 0.42f * flip}, 0.022f, 0.022f, 6);
            }
            // The outer fairing narrows towards the top.
            b.color = shell;
            const float outer = x + side * 0.50f;
            b.loft({{{outer - side * 0.10f, 0.85f, 0.56f}, {outer + side * 0.34f, 0.85f, 0.36f}, {outer + side * 0.34f, 0.85f, -0.36f}, {outer - side * 0.10f, 0.85f, -0.56f}},
                    {{outer - side * 0.10f, beamHigh + 0.10f, 0.56f}, {outer + side * 0.12f, beamHigh + 0.10f, 0.36f}, {outer + side * 0.12f, beamHigh + 0.10f, -0.36f}, {outer - side * 0.10f, beamHigh + 0.10f, -0.56f}}}, true, true, 0.3f);
            // Vertical light strips on the inner faces.
            b.color = tinted(Material::LampCold);
            const float inner = x - side * 0.43f;
            for (const float dz : {-0.36f, 0.36f}) b.box({inner, 3.6f, dz}, {0.012f, 2.35f, 0.030f});
            b.color = tinted(Material::SignalAmber);
            b.box({inner, 0.98f, 0}, {0.014f, 0.05f, 0.30f});
        }

        // Beam: truss, front panels, light strips along the lower edge.
        const float center = (right - left) / 2, span = (right + left) / 2 + 0.45f;
        b.color = frame;
        for (const float y : {beamLow, beamHigh})
            for (const float z : {-half, half}) b.cylinder({center - span, y, z}, {center + span, y, z}, 0.055f, 0.055f, 10);
        const int cells = 14;
        for (int k = 0; k < cells; ++k) {
            const float x0 = center - span + 2 * span * float(k) / cells, x1 = center - span + 2 * span * float(k + 1) / cells;
            b.cylinder({x0, k % 2 ? beamLow : beamHigh, half}, {x1, k % 2 ? beamHigh : beamLow, half}, 0.024f, 0.024f, 6);
            b.cylinder({x0, k % 2 ? beamLow : beamHigh, -half}, {x1, k % 2 ? beamHigh : beamLow, -half}, 0.024f, 0.024f, 6);
            b.cylinder({x0, beamLow, -half}, {x1, beamLow, half}, 0.022f, 0.022f, 6);
            b.cylinder({x0, beamHigh, half}, {x1, beamHigh, -half}, 0.022f, 0.022f, 6);
        }
        const float panel = 7.4f;  // half of the panel length
        for (const bool front : {true, false}) {
            const AtlasRect r = signRect(front ? SignId::ArchFront : SignId::ArchBack);
            const float z = front ? half + 0.085f : -half - 0.085f, y0 = beamLow + 0.10f, y1 = beamHigh - 0.02f;
            const float mid = center;
            b.color = tinted(Material::Atlas);
            if (front) b.quad({mid - panel, y0, z + 0.022f}, {mid + panel, y0, z + 0.022f}, {mid + panel, y1, z + 0.022f}, {mid - panel, y1, z + 0.022f}, {r.lo.x, r.hi.y}, {r.hi.x, r.lo.y});
            else b.quad({mid + panel, y0, z - 0.022f}, {mid - panel, y0, z - 0.022f}, {mid - panel, y1, z - 0.022f}, {mid + panel, y1, z - 0.022f}, {r.lo.x, r.hi.y}, {r.hi.x, r.lo.y});
            b.color = shell;
            b.box({mid, (y0 + y1) / 2, z}, {panel + 0.03f, (y1 - y0) / 2 + 0.03f, 0.018f});
        }
        b.color = tinted(Material::LampCold);
        for (const float z : {-half, -0.17f, 0.17f, half}) b.box({center, beamLow - 0.075f, z}, {span - 0.75f, 0.018f, 0.032f});
        b.color = tinted(Material::LampCold);
        b.box({center, beamHigh + 0.085f, half + 0.06f}, {panel, 0.016f, 0.016f});
        // Five start lights under the beam: the outer pair is lit at 3, the next one at 2, the middle one at 1.
        for (int k = -2; k <= 2; ++k) {
            const float x = float(k) * 0.62f;
            b.color = tinted(Material::DarkMetal);
            b.beveledBox({x, beamLow - 0.38f, half + 0.10f}, {0.23f, 0.23f, 0.10f}, 0.03f);
            b.color = tinted(Material::Plastic, {0.012f, 0.012f, 0.014f});  // matt, so that the visor does not glint like a lit lamp
            b.cylinder({x, beamLow - 0.38f, half + 0.20f}, {x, beamLow - 0.38f, half + 0.31f}, 0.17f, 0.18f, 18, false);
            const float step = float(3 - std::abs(k)) / 4;
            b.color = tinted(Material::StartLight, {step, step, step});
            b.cylinder({x, beamLow - 0.38f, half + 0.20f}, {x, beamLow - 0.38f, half + 0.215f}, 0.145f, 0.135f, 18);
        }
        // Guy wires.
        b.color = tinted(Material::GalvanizedSteel);
        for (const float side : {-1.0f, 1.0f}) {
            const float x = side < 0 ? -left - 0.55f : right + 0.55f;
            for (const float z : {-3.4f, 3.4f}) {
                Vec3 anchor{x + side * 2.2f, 0, z};
                const Vec3 world = transformPoint(b.transform, anchor);
                anchor.y = c_.terrain.height(world.x, world.z) - road.origin.y - 0.05f;
                b.cylinder(anchor, {x, beamHigh - 0.2f, z * 0.10f}, 0.012f, 0.012f, 5);
            }
        }
        b.transform = {};
        c_.addChunk(b.mesh, ChunkKind::Prop);
        for (const float x : {-4.5f, 0.0f, 4.5f}) {
            StaticLight lamp;
            lamp.position = road.origin + road.right * x + Vec3{0, 5.8f, 0};
            lamp.color = Vec3{0.80f, 0.92f, 1.0f} * 26.0f;
            lamp.direction = {0, -1, 0};
            lamp.radius = 14;
            lamp.innerCosine = 0.8f;
            lamp.outerCosine = 0.1f;
            c_.out.lights.push_back(lamp);
        }
    }

    void brakingBoards() const {
        // Exactly 150, 100 and 50 m before braking starts at the hairpin, on both sides.
        for (const auto& [distance, id] : {std::pair{150.0, SignId::Board150}, std::pair{100.0, SignId::Board100}, std::pair{50.0, SignId::Board50}}) {
            const double s = track_.hairpinEntry() - distance;
            for (const Side side : {Side::Left, Side::Right}) {
                MeshBuilder b;
                const bool rock = track_.sideProfile(side, s).barrier == BarrierKind::Rock;
                // Next to the rock the board hangs on brackets in front of the face, above the car roof.
                RoadBasis base = outside(side, s, rock ? -0.05 : 0.95);
                if (rock) base.origin.y = float(track_.surfacePoint(s, sideSign(side) * edge(side, s)).y);
                b.transform = facing(base, side == Side::Left ? -0.12f : 0.12f);
                const float y = rock ? 1.75f : 1.30f;
                if (!rock)
                    for (const float x : {-0.42f, 0.42f}) post(b, x, y + 1.62f);
                else {
                    b.color = tinted(Material::GalvanizedSteel);
                    for (const float dy : {0.3f, 1.3f}) b.box({float(sideSign(side)) * 0.75f, y + dy, -0.05f}, {0.55f, 0.025f, 0.025f});
                }
                sheet(b, id, 1.20f, 1.60f, y);
                b.transform = {};
                c_.addChunk(b.mesh, ChunkKind::Prop, 1e9f, nullptr, 900);
            }
        }
    }

    void chevrons() const {
        // Arrows stand on the outside of tight corners.
        double last = -100;
        for (double s = 0; s < track_.length(); s += 1.0) {
            const double k = track_.frame(s).curvature;
            const double radius = 1 / std::max(std::abs(k), 1e-6);
            if (radius > 78 || track_.insideGallery(s - 6) || track_.insideGallery(s + 6)) continue;
            const double spacing = std::clamp(radius * 0.26, 6.0, 15.0);
            if (s - last < spacing) continue;
            last = s;
            const Side side = k > 0 ? Side::Left : Side::Right;
            const BarrierKind kind = track_.sideProfile(side, s).barrier;
            if (kind == BarrierKind::Gallery) continue;
            const bool rock = kind == BarrierKind::Rock;
            MeshBuilder b;
            RoadBasis base = outside(side, s, rock ? -0.04 : 0.80);
            if (rock) base.origin.y = float(track_.surfacePoint(s, sideSign(side) * edge(side, s)).y);
            // Facing the driver who approaches along the arc.
            b.transform = facing(base, float(sideSign(side)) * 0.62f);
            const float y = rock ? 1.55f : 1.02f;
            if (!rock)
                for (const float x : {-0.30f, 0.30f}) post(b, x, y + 0.86f, 0.028f);
            else {
                b.color = tinted(Material::GalvanizedSteel);
                b.box({float(sideSign(side)) * 0.45f, y + 0.45f, -0.05f}, {0.45f, 0.025f, 0.025f});
            }
            sheet(b, k > 0 ? SignId::ChevronRight : SignId::ChevronLeft, 0.90f, 0.90f, y);
            b.transform = {};
            c_.addChunk(b.mesh, ChunkKind::Prop, 1e9f, nullptr, 520);
        }
    }

    void triangle(MeshBuilder& b, SignId id, float y) const {
        // The triangular sheet with rounded corners is cut as geometry.
        const AtlasRect r = signRect(id);
        const auto uv = [&](Vec2 p) { return Vec2{lerp(r.lo.x, r.hi.x, p.x / 256), lerp(r.lo.y, r.hi.y, p.y / 256)}; };
        std::vector<Vec2> outline;
        const std::array corners{Vec2{128, 26}, Vec2{236, 228}, Vec2{20, 228}};
        for (std::size_t i = 0; i < 3; ++i) {
            const Vec2 a = corners[(i + 2) % 3], p = corners[i], d = corners[(i + 1) % 3];
            const Vec2 in = p + normalize(a - p) * 22.0f, out = p + normalize(d - p) * 22.0f;
            for (int k = 0; k <= 4; ++k) {
                const float t = float(k) / 4;
                outline.push_back(lerp(lerp(in, p, t), lerp(p, out, t), t));
            }
        }
        constexpr float scale = 1.05f / 256;
        const auto place = [&](Vec2 p, float z) { return Vec3{(p.x - 128) * scale, y + (240 - p.y) * scale, z}; };
        for (const bool back : {false, true}) {
            b.color = back ? tinted(Material::GalvanizedSteel, {0.72f, 0.73f, 0.75f}) : tinted(Material::Atlas);
            const float z = back ? -0.004f : 0.010f;
            const Vec3 n{0, 0, back ? -1.0f : 1.0f};
            const std::uint32_t first = b.vertex(place({128, 160}, z), n, uv({128, 160}));
            for (const Vec2 p : outline) b.vertex(place(p, z), n, uv(p));
            const auto count = std::uint32_t(outline.size());
            for (std::uint32_t i = 0; i < count; ++i) {
                const std::uint32_t p = first + 1 + i, q = first + 1 + (i + 1) % count;
                if (back) b.triangle(first, p, q);
                else b.triangle(first, q, p);
            }
        }
    }

    void warningSigns() const {
        struct Sign {
            double s;
            Side side;
            SignId id;
        };
        for (const Sign& sign : {Sign{96, Side::Right, SignId::WarnSlope}, Sign{186, Side::Right, SignId::WarnWet}, Sign{402, Side::Right, SignId::WarnBend}, Sign{772, Side::Left, SignId::WarnBend},
                                 Sign{1064, Side::Left, SignId::WarnGallery}, Sign{1284, Side::Left, SignId::WarnHairpin}, Sign{1692, Side::Right, SignId::WarnWet}, Sign{1826, Side::Right, SignId::WarnBend},
                                 Sign{2036, Side::Right, SignId::WarnWet}, Sign{2236, Side::Right, SignId::WarnBend}, Sign{2566, Side::Right, SignId::WarnBend}}) {
            MeshBuilder b;
            b.transform = facing(outside(sign.side, sign.s, 0.9), sign.side == Side::Left ? -0.10f : 0.10f);
            post(b, 0, 3.05f);
            triangle(b, sign.id, 1.98f);
            if (sign.id == SignId::WarnHairpin) {
                // Round recommended-speed sign under the triangle.
                const AtlasRect r = signRect(SignId::SpeedAdvice);
                b.color = tinted(Material::Atlas);
                const std::uint32_t first = b.vertex({0, 1.52f, 0.012f}, {0, 0, 1}, {(r.lo.x + r.hi.x) / 2, (r.lo.y + r.hi.y) / 2});
                for (int i = 0; i <= 28; ++i) {
                    const float a = 2 * kPi<float> * float(i) / 28;
                    b.vertex({0.41f * std::cos(a), 1.52f + 0.41f * std::sin(a), 0.012f}, {0, 0, 1}, {lerp(r.lo.x, r.hi.x, 0.5f + 0.485f * std::cos(a)), lerp(r.lo.y, r.hi.y, 0.5f - 0.485f * std::sin(a))});
                }
                for (std::uint32_t i = 1; i <= 28; ++i) b.triangle(first, first + i, first + i + 1);
                b.color = tinted(Material::GalvanizedSteel);
                b.cylinder({0, 1.52f, -0.004f}, {0, 1.52f, 0.008f}, 0.415f, 0.415f, 28);
            }
            b.transform = {};
            c_.addChunk(b.mesh, ChunkKind::Prop, 1e9f, nullptr, 420);
        }
        // Direction signs: viewpoint and village.
        for (const auto& [s, side, id, width] : {std::tuple{388.0, Side::Left, SignId::Viewpoint, 1.9f}, std::tuple{-112.0, Side::Right, SignId::PlaceName, 2.1f}}) {
            MeshBuilder b;
            b.transform = facing(outside(side, s, 1.0), side == Side::Left ? -0.12f : 0.12f);
            for (const float x : {-width * 0.36f, width * 0.36f}) post(b, x, 2.62f);
            sheet(b, id, width, width * 0.42f, 1.75f);
            b.transform = {};
            c_.addChunk(b.mesh, ChunkKind::Prop, 1e9f, nullptr, 500);
        }
    }

    void markerPosts() const {
        // Delineator posts and kilometre signs help to feel the speed.
        MeshBuilder b;
        int count = 0;
        const auto flush = [&] {
            c_.addChunk(b.mesh, ChunkKind::Prop, 1e9f, nullptr, 260, false);
            b = {};
            count = 0;
        };
        for (double s = 12; s < track_.length() - 6; s += 24) {
            for (const Side side : {Side::Left, Side::Right}) {
                const BarrierKind kind = track_.sideProfile(side, s).barrier;
                if (kind != BarrierKind::Guardrail) continue;
                b.transform = facing(outside(side, s, 0.62));
                b.color = tinted(Material::Plastic, {0.92f, 0.92f, 0.90f});
                b.box({0, 0.45f, 0}, {0.050f, 0.62f, 0.028f});
                b.color = tinted(Material::Plastic, {0.02f, 0.02f, 0.022f});
                b.box({0, 0.86f, 0}, {0.0515f, 0.11f, 0.0295f});
                b.color = tinted(Material::Reflector, side == Side::Right ? Vec3{1.0f, 0.35f, 0.03f} : Vec3{0.95f, 0.95f, 0.92f});
                b.box({0, 0.86f, 0}, {0.028f, 0.060f, 0.0310f});
                ++count;
            }
            if (count >= 8) flush();
        }
        flush();
        for (const double s : {700.0, 1700.0, 2400.0}) {
            b.transform = facing(outside(Side::Right, s, 0.8));
            post(b, 0, 1.55f, 0.028f);
            sheet(b, SignId::Kilometre, 0.36f, 0.45f, 1.05f);
            b.transform = {};
        }
        flush();
    }

    void streetLamps() const {
        const auto lamp = [&](Side side, double s, double beyond) {
            MeshBuilder b;
            const RoadBasis base = outside(side, s, beyond);
            const float toRoad = -float(sideSign(side));
            b.transform = Mat4::fromBasis(base.right, {0, 1, 0}, -base.forward, base.origin);
            b.color = tinted(Material::Concrete);
            b.cylinder({0, -0.5f, 0}, {0, 0.22f, 0}, 0.24f, 0.20f, 12);
            b.color = tinted(Material::PaintedMetal, {0.070f, 0.085f, 0.095f});
            b.cylinder({0, 0.2f, 0}, {0, 7.4f, 0}, 0.085f, 0.055f, 12);
            b.box({0.005f, 1.05f, 0.075f}, {0.045f, 0.18f, 0.02f});
            std::vector<Vec3> arm;
            for (int i = 0; i <= 8; ++i) {
                const float a = float(i) / 8 * 1.35f;
                arm.push_back({toRoad * 1.9f * std::sin(a), 7.38f + 0.75f * (1 - std::cos(a)) * 1.0f, 0});
            }
            b.tube(arm, 0.040f, 8);
            const Vec3 tip = arm.back();
            b.beveledBox(tip + Vec3{toRoad * 0.34f, 0.015f, 0}, {0.42f, 0.045f, 0.13f}, 0.03f);
            b.color = tinted(Material::Plastic, {0.85f, 0.86f, 0.88f});
            b.box(tip + Vec3{toRoad * 0.36f, -0.034f, 0}, {0.32f, 0.006f, 0.10f});
            b.transform = {};
            c_.addChunk(b.mesh, ChunkKind::Prop, 1e9f, nullptr, 700);
        };
        for (double s = -176; s < 350; s += 38) lamp(Side::Left, wrap(s, track_.length()), 1.4);
        for (const double s : {372.0, 412.0, 452.0, 492.0, 532.0, 572.0}) lamp(Side::Left, s, 1.2);
        for (const double s : {1452.0, 1482.0, 1512.0, 1542.0}) lamp(Side::Right, s, 1.6);
    }

    void powerLine() const {
        // Wooden poles to the right of the straight, the wires sag along a catenary.
        std::vector<std::pair<Vec3, Vec3>> tops;  // attachment point and crossarm direction
        for (double s = -148; s < 470; s += 41) {
            const double q = wrap(s, track_.length());
            RoadBasis base = outside(Side::Right, q, 6.5 + 1.2 * std::sin(s * 0.05));
            const float lean = 0.03f * gradientNoise(float(s) * 0.31f, 2.0f, 95);
            MeshBuilder b;
            b.transform = Mat4::fromBasis(base.right, {0, 1, 0}, -base.forward, base.origin);
            const Vec3 top{8.6f * lean, 8.4f, 0};
            b.color = tinted(Material::Wood, {0.62f, 0.60f, 0.58f});
            b.cylinder({0, -0.8f, 0}, top, 0.145f, 0.105f, 9);
            b.box(top + Vec3{0, -0.45f, 0.13f}, {0.95f, 0.055f, 0.045f});
            for (const float x : {-0.80f, 0.0f, 0.80f}) {
                const Vec3 foot = top + Vec3{x, x == 0 ? 0.02f : -0.38f, x == 0 ? 0.0f : 0.13f};
                b.color = tinted(Material::Plastic, {0.36f, 0.42f, 0.38f});
                const Mat4 keep = b.transform;
                b.transform = b.transform * Mat4::translation(foot);
                constexpr std::array insulator{Vec2{0.014f, 0.0f}, Vec2{0.016f, 0.05f}, Vec2{0.045f, 0.060f}, Vec2{0.040f, 0.085f}, Vec2{0.022f, 0.090f}, Vec2{0.036f, 0.110f}, Vec2{0.028f, 0.140f}, Vec2{0.0f, 0.145f}};
                b.lathe(insulator, 10);
                b.transform = keep;
            }
            b.color = tinted(Material::GalvanizedSteel);
            b.cylinder(top + Vec3{0.45f, -0.46f, 0.10f}, top + Vec3{0.02f, -1.05f, 0.11f}, 0.015f, 0.015f, 5);
            tops.emplace_back(transformPoint(b.transform, top), base.right);
            b.transform = {};
            c_.addChunk(b.mesh, ChunkKind::Prop, 1e9f, nullptr, 700);
        }
        for (std::size_t i = 0; i + 1 < tops.size(); ++i) {
            MeshBuilder b;
            b.color = tinted(Material::Plastic, {0.045f, 0.045f, 0.050f});
            for (const float x : {-0.80f, 0.0f, 0.80f}) {
                std::vector<Vec3> wire;
                for (int k = 0; k <= 14; ++k) {
                    const float t = float(k) / 14, sag = 0.85f * 4 * t * (1 - t);
                    const Vec3 a = tops[i].first + tops[i].second * x, d = tops[i + 1].first + tops[i + 1].second * x;
                    wire.push_back(lerp(a, d, t) + Vec3{0, (x == 0 ? 0.16f : -0.24f) - sag, 0});
                }
                b.tube(wire, 0.011f, 4);
            }
            c_.addChunk(b.mesh, ChunkKind::Prop, 1e9f, nullptr, 420, false);
        }
    }

    void banners() const {
        // Advertising boards of fictional local brands above the retaining wall at the start.
        constexpr std::array ids{SignId::BannerSea, SignId::BannerPine, SignId::BannerLight};
        int index = 0;
        for (const double s : {-92.0, -58.0, 30.0, 62.0, 96.0, 132.0, 226.0, 262.0}) {
            const double q = wrap(s, track_.length());
            if (track_.sideProfile(Side::Left, q).barrier != BarrierKind::StoneWall) continue;
            MeshBuilder b;
            RoadBasis base = outside(Side::Left, q, 0.62);
            base.origin.y = float(track_.surfacePoint(q, -edge(Side::Left, q)).y);
            // Facing across the road: readable from the grid and at speed.
            b.transform = Mat4::fromBasis(base.forward, {0, 1, 0}, base.right, base.origin) * toMat4(Quat::axisAngle({0, 1, 0}, 0.30f), {});
            for (const float x : {-2.3f, 0.0f, 2.3f}) post(b, x, 2.72f, 0.030f, 0.5f);
            sheet(b, ids[std::size_t(index++ % 3)], 5.10f, 1.50f, 1.16f);
            b.transform = {};
            c_.addChunk(b.mesh, ChunkKind::Prop, 1e9f, nullptr, 600);
        }
    }

    const WorldContext& c_;
    const Track& track_;
};

}  // namespace

void buildRoadside(const WorldContext& context) { RoadsideBuilder(context).build(); }

}  // namespace kromka
