#include "world/car_parts.hpp"
#include "world/font.hpp"

namespace kromka {

CarToolkit::CarToolkit(const CarShape& shape, CarMeshes& out, SignId plate, MeshDetail detail) : shape_(shape), out_(out), plate_(plate), detail_(detail) { frame(); }

CarToolkit::~CarToolkit() { out_.body.append(b_.mesh); }

void CarToolkit::frame(const Vec3& origin, const Quat& turn) { b_.transform = Mat4::translation({0, -float(design().centerHeight), 0}) * toMat4(turn, origin); }

std::vector<Vec3> CarToolkit::ring(std::span<const Vec2> profile, const Vec3& origin, const Vec3& right, const Vec3& up, Vec2 scale) {
    std::vector<Vec3> out;
    for (const Vec2 p : profile) out.push_back(origin + right * (p.x * scale.x) + up * (p.y * scale.y));
    return out;
}

void CarToolkit::blade(const std::vector<Vec3>& path, std::span<const Vec2> profile, bool taper) {
    std::vector<std::vector<Vec3>> rings;
    for (std::size_t i = 0; i < path.size(); ++i) {
        const Vec3 along = normalize(path[std::min(i + 1, path.size() - 1)] - path[i > 0 ? i - 1 : 0]);
        const Vec3 outward = normalize(cross(along, Vec3{0, 1, 0}));
        const float t = float(i) / float(path.size() - 1);
        const float k = taper ? smoothstep(0.0f, 0.10f, std::min(t, 1 - t)) : 1.0f;
        rings.push_back(ring(profile, path[i], outward, {0, 1, 0}, {lerp(0.35f, 1.0f, k), lerp(0.15f, 1.0f, k)}));
    }
    b_.loft(rings, true, true, 0.5f);
}

void CarToolkit::slats(float x0, float x1, float y0, float y1, int count, float depth, bool rear, const Feature& inside) {
    material(CarMaterial::GlossBlack);
    constexpr std::array profile{Vec2{0.0f, 0.0045f}, Vec2{-0.030f, 0.0015f}, Vec2{-0.030f, -0.0015f}, Vec2{0.0f, -0.0035f}, Vec2{0.003f, 0.0f}};
    const int steps = segments(28);
    for (int k = 0; k < count; ++k) {
        const float y = lerp(y0, y1, (float(k) + 0.5f) / float(count));
        std::vector<std::vector<Vec3>> rings;
        for (int i = 0; i <= steps; ++i) {
            const float x = lerp(x0, x1, float(i) / float(steps));
            if (inside(DVec3{std::abs(x), y, rear ? 2.0 : -2.0}) >= 0.006) continue;
            if (rear) rings.push_back(ring(profile, {x, y, rearZ(x, y) - depth}, {0, 0, 1}, {0, 1, 0}));
            else rings.push_back(ring(profile, {x, y, frontZ(x, y) + depth}, {0, 0, -1}, {0, 1, 0}));
        }
        if (rear) std::ranges::reverse(rings);
        if (rings.size() > 1) b_.loft(rings, true, true);
    }
}

void CarToolkit::glowLine(std::span<const Vec2> line, float side, float radius, float depth, bool rear) {
    std::vector<Vec3> path;
    for (const Vec2 p : line) path.push_back({side * p.x, p.y, rear ? rearZ(p.x, p.y) - depth : frontZ(p.x, p.y) + depth});
    if (side < 0) std::ranges::reverse(path);
    b_.tube(path, radius, segments(8));
}

void CarToolkit::projector(float side, float x, float y, float r, float depth) {
    frame({side * x, y, frontZ(x, y) + depth}, Quat::axisAngle({0, 1, 0}, side * -0.10f) * Quat::axisAngle({1, 0, 0}, -kPi<float> / 2));
    material(CarMaterial::Metal, {0.55f, 0.56f, 0.60f});
    const std::array rim{Vec2{r * 1.10f, -0.050f}, Vec2{r * 1.12f, 0.002f}, Vec2{r * 1.06f, 0.006f}, Vec2{r * 0.98f, 0.004f}, Vec2{r * 0.94f, -0.004f}};
    b_.lathe(rim, segments(26));
    material(CarMaterial::Reflector);
    std::vector<Vec2> lens;
    const int steps = fine() ? 7 : 3;
    for (int k = 0; k <= steps; ++k) {
        const float a = float(k) / float(steps) * kPi<float> / 2;
        lens.push_back({r * 0.95f * std::cos(a), -0.004f + r * 0.62f * std::sin(a)});
    }
    b_.lathe(lens, segments(24), 1.5f);
    frame();
}

void CarToolkit::tailpipe(float x, float y, float r, float from, float to, float tilt) {
    // Polished outside, sooty inside.
    b_.transform = Mat4::translation({x, y - float(design().centerHeight), 0}) * toMat4(Quat::axisAngle({1, 0, 0}, kPi<float> / 2 - tilt), {});
    material(CarMaterial::Metal, {0.85f, 0.83f, 0.80f});
    const std::array outer{Vec2{r * 0.941f, from}, Vec2{r * 1.0118f, to - 0.068f}, Vec2{r * 1.0941f, to - 0.006f}, Vec2{r * 1.0706f, to}, Vec2{r, to}, Vec2{r * 0.9529f, to - 0.006f}};
    b_.lathe(outer, segments(28));
    material(CarMaterial::Cabin, {0.25f, 0.25f, 0.25f});
    const std::array inner{Vec2{r * 0.9529f, to - 0.006f}, Vec2{r * 0.9176f, to - 0.168f}, Vec2{0.0f, to - 0.168f}};
    b_.ao = 0.35f;
    b_.lathe(inner, segments(28));
    b_.ao = 1;
    frame();
}

void CarToolkit::diffuserFin(float x, float half, std::span<const Vec3> top, std::span<const Vec3> bottom) {
    std::vector<std::vector<Vec3>> rings;
    for (std::size_t i = 0; i < top.size(); ++i) {
        const float w = half * top[i].x;
        rings.push_back({{x - w, top[i].y, top[i].z}, {x + w, top[i].y, top[i].z}, {x + w, bottom[i].y, bottom[i].z}, {x - w, bottom[i].y, bottom[i].z}});
    }
    b_.loft(rings, true, true);
}

void CarToolkit::plates(float rearY, float rearTilt, float frontY, float frontTilt, float lampY) {
    const auto plate = [&](float y, float z, float tilt, bool rear) {
        b_.transform = Mat4::translation({0, y - float(design().centerHeight), z}) * toMat4(Quat::axisAngle({0, 1, 0}, rear ? 0.0f : kPi<float>) * Quat::axisAngle({1, 0, 0}, tilt), {});
        material(CarMaterial::Plastic);
        b_.beveledBox({0, 0, -0.006f}, {0.268f, 0.063f, 0.006f}, 0.003f);
        material(CarMaterial::Plate);
        const AtlasRect r = signRect(plate_);
        b_.quad({-0.260f, -0.055f, 0.0015f}, {0.260f, -0.055f, 0.0015f}, {0.260f, 0.055f, 0.0015f}, {-0.260f, 0.055f, 0.0015f}, {r.lo.x, r.hi.y}, {r.hi.x, r.lo.y});
        if (fine()) {
            material(CarMaterial::Metal);
            for (const float x : {-0.17f, 0.17f}) b_.cylinder({x, 0.036f, 0.001f}, {x, 0.036f, 0.0035f}, 0.0048f, 0.0040f, 8);
        }
        frame();
    };
    plate(rearY, rearZ(0, rearY) - 0.008f, rearTilt, true);
    plate(frontY, frontZ(0, frontY) - 0.004f, frontTilt, false);
    material(CarMaterial::Running);
    for (const float x : {-0.12f, 0.12f}) b_.box({x, lampY, rearZ(0, lampY - 0.004f) - 0.010f}, {0.018f, 0.002f, 0.006f});
}

void CarToolkit::mirrors(const Mirror& m) {
    const int around = segments(28), stalkSegments = segments(12), stalkRows = fine() ? 8 : 3;
    for (const float side : {-1.0f, 1.0f}) {
        const Vec3 base{side * m.base.x, m.base.y, m.base.z}, head{side * m.head.x, m.head.y, m.head.z};
        material(CarMaterial::GlossBlack);
        std::vector<std::vector<Vec3>> stalk;
        for (int i = 0; i <= stalkRows; ++i) {
            const float t = float(i) / float(stalkRows);
            const Vec3 p = lerp(base, head + Vec3{side * -0.045f, -0.030f, 0}, t) + Vec3{0, -0.014f * std::sin(t * kPi<float>), 0};
            std::vector<Vec3> r;
            for (int k = 0; k < stalkSegments; ++k) {
                const float a = float(k) / float(stalkSegments) * 2 * kPi<float>;
                r.push_back(p + Vec3{0, std::sin(a) * lerp(0.013f, 0.008f, t), std::cos(a) * lerp(0.040f, 0.028f, t)});
            }
            if (side < 0) std::ranges::reverse(r);
            stalk.push_back(std::move(r));
        }
        b_.loft(stalk, true, true, 1.0f);
        // Housing: a streamlined drop in front, a flat face with the mirror behind.
        const auto shell = [&](float inset, float zFrom, float zTo, int rows) {
            std::vector<std::vector<Vec3>> rings;
            for (int i = 0; i <= rows; ++i) {
                const float t = float(i) / float(rows);
                const float grow = std::pow(std::sin((0.06f + 0.94f * t) * kPi<float> / 2), 0.62f);
                std::vector<Vec3> r;
                for (int k = 0; k < around; ++k) {
                    const float a = float(k) / float(around) * 2 * kPi<float>, c = std::cos(a), s = std::sin(a);
                    const float px = std::copysign(std::pow(std::abs(c), 0.72f), c) * (m.halfWidth * grow - inset), py = std::copysign(std::pow(std::abs(s), 0.72f), s) * (m.halfHeight * grow - inset);
                    r.push_back(head + Vec3{side * (px + 0.012f * (1 - t) * -1.0f), py + 0.010f * px, lerp(zFrom, zTo, t) + 0.10f * px * 0.35f});
                }
                if (side < 0) std::ranges::reverse(r);
                rings.push_back(std::move(r));
            }
            return rings;
        };
        if (m.painted) paint();
        else material(CarMaterial::GlossBlack);
        b_.loft(shell(0, -0.075f, 0.040f, fine() ? 10 : 4), true, true, 1.0f);
        material(CarMaterial::GlossBlack);
        b_.loft(shell(0.001f, 0.040f, 0.052f, 1), true, true, 0.5f);
        material(CarMaterial::Metal, {0.9f, 0.93f, 0.96f});
        const std::vector<Vec3> outline = shell(0.009f, 0.0f, 0.0535f, 1).back();
        std::vector<Vec3> lifted = outline;
        for (Vec3& p : lifted) p.z += 0.0008f;
        b_.loft({outline, lifted}, true, true, 0.5f);
    }
}

void CarToolkit::handles(float y, float z0, float z1) {
    if (!fine()) return;
    for (const float side : {-1.0f, 1.0f})
        // A thin body-coloured bar over a dark recess.
        for (const bool grip : {false, true}) {
            if (grip) paint();
            else material(CarMaterial::GlossBlack);
            std::vector<std::vector<Vec3>> rings;
            for (int i = 0; i <= 10; ++i) {
                const float t = float(i) / 10, z = lerp(z0, z1, t) + (grip ? 0.0f : 0.004f * (t - 0.5f)), lift = grip ? 0.0035f + 0.0085f * std::sin(t * kPi<float>) : 0.0006f;
                const float height = grip ? 0.0095f : 0.0150f, h = height * std::pow(std::sin((0.08f + 0.84f * t) * kPi<float>), 0.25f), x = sideX(y, z);
                std::vector<Vec3> r;
                for (const Vec2 p : {Vec2{-0.012f, -1}, Vec2{lift * 0.6f, -0.95f}, Vec2{lift, -0.6f}, Vec2{lift, 0.6f}, Vec2{lift * 0.6f, 0.95f}, Vec2{-0.012f, 1}})
                    r.push_back({side * (x + p.x), y + p.y * h + 0.10f * (z - z0), z});
                if (side > 0) std::ranges::reverse(r);
                rings.push_back(std::move(r));
            }
            b_.loft(rings, true, true, 0.9f);
        }
}

void CarToolkit::wipers(std::span<const std::pair<float, float>> spans, float bladeFrom, float bladeTo, float pivotZ, float bow) {
    if (!fine()) return;
    // The wipers rest on the lower edge of the glass.
    material(CarMaterial::Plastic);
    for (const auto& [x0, x1] : spans) {
        std::vector<Vec3> bladePath;
        for (int i = 0; i <= 12; ++i) {
            const float t = float(i) / 12, x = lerp(x0, x1, t), z = lerp(bladeFrom, bladeTo, t) + bow * x * x;
            bladePath.push_back({x, topY(x, z) + 0.010f, z});
        }
        b_.tube(bladePath, 0.0045f, 6);
        const float px = x0 + 0.05f, pz = pivotZ + bow * sq(px);
        const Vec3 pivot{px, topY(px, pz) + 0.006f, pz};
        const std::vector<Vec3> arm{pivot, lerp(pivot, bladePath[7], 0.5f) + Vec3{0, 0.014f, 0}, bladePath[7] + Vec3{0, 0.006f, 0}};
        b_.tube(arm, 0.0042f, 6);
        b_.cylinder(pivot - Vec3{0, 0.02f, 0}, pivot + Vec3{0, 0.006f, 0}, 0.012f, 0.010f, 12);
    }
}

void CarToolkit::letteringOnTail(std::string_view text, float x, float y, float capHeight, float spacing) {
    if (!fine()) return;
    const Vec3 right{1, 0, 0}, up{0, 1, 0}, normal = cross(right, up);
    const Font& font = Font::instance();
    const float scale = capHeight / Font::kCapHeight;
    float width = 0;
    std::vector<std::pair<const Glyph*, float>> letters;
    font.layout(text, [&](const Glyph& g, float) {
        letters.emplace_back(&g, width);
        width += g.width * scale + spacing;
    });
    width -= spacing;
    for (const auto& [glyph, start] : letters)
        for (const auto& stroke : glyph->strokes)
            for (std::size_t i = 0; i + 1 < stroke.size(); ++i) {
                const auto place = [&](Vec2 p) {
                    const Vec3 q = Vec3{x, y, 0} + right * (start - width / 2 + p.x * scale) + up * ((p.y - 5) * scale);
                    return Vec3{q.x, q.y, rearZ(q.x, q.y) + 0.0003f};
                };
                const Vec3 a = place(stroke[i]), b = place(stroke[i + 1]);
                const float half = Font::kHalfStroke * scale;
                const Vec3 along = normalize(b - a, right), out = normalize(cross(normal, along)) * half;
                const Vec3 ext = along * (half * 0.6f), top = normal * 0.0032f;
                b_.quad(a - ext - out + top, b + ext - out + top, b + ext + out + top, a - ext + out + top);
                b_.quad(a - ext - out, b + ext - out, b + ext - out + top, a - ext - out + top);
                b_.quad(b + ext + out, a - ext + out, a - ext + out + top, b + ext + out + top);
                b_.quad(b + ext - out, b + ext + out, b + ext + out + top, b + ext - out + top);
                b_.quad(a - ext + out, a - ext - out, a - ext - out + top, a - ext + out + top);
            }
}

void CarToolkit::wheelWells(float frontInner, float rearInner, float lowOuter) {
    const CarDesign& d = design();
    const int steps = segments(30);
    for (const bool front : {true, false})
        for (const float side : {-1.0f, 1.0f}) {
            const float axle = float(front ? d.frontAxle : d.rearAxle), inner = front ? frontInner : rearInner, radius = float(d.archRadius) + 0.038f, middle = float(d.axleHeight) + 0.02f;
            material(CarMaterial::Cabin, {0.55f, 0.55f, 0.55f});
            b_.ao = 0.16f;
            std::vector<std::vector<Vec3>> rings;
            for (int i = 0; i <= steps; ++i) {
                const float a = lerp(-0.62f, kPi<float> + 0.62f, float(i) / float(steps)), y = middle + radius * std::sin(a), z = axle + radius * std::cos(a);
                const float yHole = float(d.axleHeight) + float(d.archRadius) * std::sin(a), zHole = axle + float(d.archRadius) * std::cos(a);
                // Nothing hangs below the floor: seen from behind, the tyres stand free on the road.
                if (yHole < float(d.bottom(zHole)) - 0.004f) continue;
                const float outer = yHole > std::max(0.17f, float(d.bottom(zHole)) + 0.025f) ? sideX(yHole, zHole) - 0.050f : lowOuter;
                // The liner stays below the wing, otherwise it would poke through the bonnet.
                std::vector<Vec3> r;
                for (int k = 0; k <= 5; ++k) {
                    const float x = lerp(inner, outer - 0.03f, float(k) / 5);
                    r.push_back({side * x, a > 0.3f && a < kPi<float> - 0.3f ? std::min(y, topY(x, z) - 0.048f) : y, z});
                }
                r.push_back({side * outer, yHole, zHole});
                if (side < 0) std::ranges::reverse(r);
                rings.push_back(std::move(r));
            }
            b_.loft(rings, false, false, 0.6f);
            // The inner wall of the recess follows the edge of the liner.
            const std::uint32_t center = b_.vertex({side * inner, middle, axle}, {side, 0, 0}, {});
            for (const auto& r : rings) {
                const Vec3 edge = side < 0 ? r.back() : r.front();
                b_.vertex({side * inner, edge.y, edge.z}, {side, 0, 0}, {});
            }
            for (std::uint32_t i = 0; i + 1 < std::uint32_t(rings.size()); ++i) {
                if (side > 0) b_.triangle(center, center + 2 + i, center + 1 + i);
                else b_.triangle(center, center + 1 + i, center + 2 + i);
            }
            b_.ao = 1;
        }
}

}  // namespace kromka
