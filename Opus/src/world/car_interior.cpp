// Cabin: seats, dashboard, steering wheel, tunnel, doors. Visible through the tinted glass and in reflections.
#include "world/car_parts.hpp"

namespace kromka {
namespace {

constexpr Vec3 kLeather{1.6f, 1.55f, 1.5f};  // multipliers of the dark cabin material

// The cabin has its own axes: it is drawn once for the coupe and moved along the other cars. The skin is asked through them.
class Cabin {
public:
    Cabin(const CarShape& shape, const CabinDesign& design)
        : shape_(shape), design_(design), base_(Mat4::translation({0, design.lift - float(shape.design().centerHeight), design.shift})) {}

    const CabinDesign& design() const { return design_; }
    const Mat4& base() const { return base_; }
    float skinTop(float x, float z) const { return float(1.6 - shape_.hit({std::abs(x), 1.6, double(z + design_.shift)}, {0, -1, 0}, 1.5)) - design_.lift; }
    float skinSide(float y, float z) const { return float(1.3 - shape_.hit({1.3, double(y + design_.lift), double(z + design_.shift)}, {-1, 0, 0}, 1.2)); }
    // Distance from the hub of the rear wheel: the wheel housing reaches into the cabin there.
    float toRearWheel(float y, float z) const { return std::hypot(z + design_.shift - float(shape_.design().rearAxle), y + design_.lift - float(shape_.design().axleHeight) - 0.02f); }

private:
    const CarShape& shape_;
    const CabinDesign& design_;
    Mat4 base_;
};

// Cushion: a superellipse in width and thickness swept along a polyline.
struct Cushion {
    Vec3 center, along;   // along is not normalised: the "forwards on the cushion" direction for this point
    float width{}, thickness{}, bolster{};
};

void cushion(MeshBuilder& b, std::span<const Cushion> rows, const Color& middle, const Color& sides) {
    // Side bolsters rise above the middle.
    constexpr int segments = 26;
    std::vector<std::vector<Vec3>> rings;
    for (const Cushion& c : rows) {
        const Vec3 right{1, 0, 0}, up = normalize(cross(right, normalize(c.along)));
        std::vector<Vec3> r;
        for (int i = 0; i < segments; ++i) {
            const float a = 2 * kPi<float> * float(i) / segments, x = std::cos(a), y = std::sin(a);
            const float px = std::copysign(std::pow(std::abs(x), 0.55f), x), py = std::copysign(std::pow(std::abs(y), 0.60f), y);
            const float rise = c.bolster * smoothstep(0.55f, 0.92f, std::abs(px)) * (py > 0 ? 1.0f : 0.0f);
            r.push_back(c.center + right * (px * c.width) + up * (py * c.thickness + rise));
        }
        rings.push_back(std::move(r));
    }
    b.color = sides;
    b.loft(rings, true, true, 1.2f);
    // The middle is suede front and back: an overlay on the same profile points, so its edge is even.
    b.color = middle;
    for (const std::size_t start : {std::size_t(5), std::size_t(18)}) {
        std::vector<std::vector<Vec3>> strip;
        for (std::size_t i = 0; i < rings.size(); ++i) {
            const Vec3 up = normalize(cross(Vec3{1, 0, 0}, normalize(rows[i].along))) * (start == 5 ? 0.0025f : -0.0025f);
            std::vector<Vec3> part;
            for (std::size_t k = start; k <= start + 3; ++k) part.push_back(rings[i][k] + up);
            strip.push_back(std::move(part));
        }
        b.loft(strip, false, false, 1.2f);
    }
}

void seat(MeshBuilder& b, const Cabin& cabin, float x) {
    const Color leather = carColor(CarMaterial::Cabin, kLeather), suede = carColor(CarMaterial::Trim, cabin.design().accent);
    b.ao = 0.75f;
    const std::array base{Cushion{{x, 0.345f, 0.560f}, {0, 0.05f, -1}, 0.235f, 0.055f, 0.035f}, Cushion{{x, 0.352f, 0.400f}, {0, 0.10f, -1}, 0.250f, 0.062f, 0.050f},
                          Cushion{{x, 0.375f, 0.200f}, {0, 0.12f, -1}, 0.250f, 0.064f, 0.055f}, Cushion{{x, 0.392f, 0.075f}, {0, -0.10f, -1}, 0.240f, 0.052f, 0.040f}, Cushion{{x, 0.375f, 0.030f}, {0, -0.9f, -1}, 0.215f, 0.030f, 0.0f}};
    cushion(b, base, suede, leather);
    std::array back{Cushion{{x, 0.390f, 0.545f}, {0, -1, -0.24f}, 0.225f, 0.045f, 0.040f}, Cushion{{x, 0.520f, 0.585f}, {0, -1, -0.26f}, 0.245f, 0.055f, 0.060f},
                    Cushion{{x, 0.690f, 0.630f}, {0, -1, -0.27f}, 0.250f, 0.052f, 0.058f}, Cushion{{x, 0.840f, 0.672f}, {0, -1, -0.28f}, 0.225f, 0.048f, 0.038f},
                    Cushion{{x, 0.930f, 0.698f}, {0, -1, -0.28f}, 0.165f, 0.044f, 0.012f}, Cushion{{x, 1.010f, 0.716f}, {0, -1, -0.24f}, 0.125f, 0.042f, 0.0f},
                    Cushion{{x, 1.075f, 0.728f}, {0, -1, -0.20f}, 0.112f, 0.034f, 0.0f}, Cushion{{x, 1.095f, 0.731f}, {0, -1, -0.20f}, 0.080f, 0.016f, 0.0f}};
    for (Cushion& c : back) c.center.y = 0.390f + (c.center.y - 0.390f) * cabin.design().seatScale;
    cushion(b, back, suede, leather);
    // Seat belt and its guides.
    b.color = carColor(CarMaterial::Trim, {0.10f, 0.012f, 0.010f});
    const float s = x < 0 ? -1.0f : 1.0f;
    const float shoulder = 0.535f * cabin.design().seatScale + 0.390f;
    b.quad({x + s * 0.205f, shoulder, 0.640f}, {x + s * 0.165f, shoulder + 0.010f, 0.640f}, {x - s * 0.13f, 0.420f, 0.455f}, {x - s * 0.17f, 0.410f, 0.455f});
    b.color = carColor(CarMaterial::Plastic);
    b.box({x, 0.262f, 0.320f}, {0.200f, 0.018f, 0.240f});
    b.ao = 1;
}

void dashboard(MeshBuilder& b, const Cabin& cabin) {
    const Color leather = carColor(CarMaterial::Cabin, kLeather), suede = carColor(CarMaterial::Trim, cabin.design().accent), gloss = carColor(CarMaterial::GlossBlack);
    b.ao = 0.8f;
    // Dashboard top from the glass to the driver, then a rounded front overhang. Corners stay below the wing.
    b.color = leather;
    const auto top = [&](float x, float y, float z) { return Vec3{x, std::min(y, cabin.skinTop(x, z) - 0.014f), z}; };
    std::vector<std::vector<Vec3>> rings;
    for (int i = 24; i >= -24; --i) {
        const float x = 0.735f * float(i) / 24, t = std::abs(x) / 0.735f;
        const float curve = 0.05f * t * t;
        rings.push_back({top(x, 0.800f, cabin.design().dashFrom + 0.45f * x * x), top(x, 0.838f, -0.520f + curve), top(x, 0.846f, -0.360f + curve), top(x, 0.836f, -0.300f + curve), {x, 0.808f, -0.268f + curve}, {x, 0.770f, -0.262f + curve}, {x, 0.745f, -0.275f + curve}});
    }
    b.loft(rings, false, false, 0.9f);
    b.color = suede;
    rings.clear();
    for (int i = 24; i >= -24; --i) {
        const float x = 0.735f * float(i) / 24, curve = 0.05f * sq(x / 0.735f);
        rings.push_back({{x, 0.745f, -0.275f + curve}, {x, 0.715f, -0.262f + curve}, {x, 0.690f, -0.272f + curve}});
    }
    b.loft(rings, false, false, 0.9f);
    b.color = leather;
    rings.clear();
    for (int i = 24; i >= -24; --i) {
        const float x = 0.735f * float(i) / 24, curve = 0.05f * sq(x / 0.735f);
        rings.push_back({{x, 0.690f, -0.272f + curve}, {x, 0.600f, -0.315f + curve}, {x, 0.480f, -0.400f}, {x, 0.260f, -0.560f}});
    }
    b.loft(rings, false, false, 0.9f);

    // Hood and instrument screen in front of the driver (left-hand drive).
    constexpr float dx = -0.365f;
    b.color = leather;
    rings.clear();
    for (int i = 0; i <= 16; ++i) {
        const float a = kPi<float> * float(i) / 16, x = dx + 0.185f * std::cos(a), y = 0.838f + 0.062f * std::pow(std::sin(a), 0.6f);
        rings.push_back({{x, y, -0.300f}, {x, y + 0.004f, -0.420f}, {dx + 0.150f * std::cos(a), 0.838f + 0.030f * std::sin(a), -0.520f}});
    }
    b.loft(rings, false, false, 1.0f);
    b.color = gloss;
    b.quad({dx - 0.175f, 0.812f, -0.318f}, {dx + 0.175f, 0.812f, -0.318f}, {dx + 0.165f, 0.890f, -0.345f}, {dx - 0.165f, 0.890f, -0.345f});
    b.ao = 1;
    const auto screen = [&](Vec3 center, Vec3 right, Vec3 up, const Vec3& tint) {
        b.color = carColor(CarMaterial::Screen, tint);
        b.quad(center - right - up, center + right - up, center + right + up, center - right + up);
    };
    const Vec3 tilt = normalize(Vec3{0, 0.945f, -0.327f});
    for (const float side : {-1.0f, 1.0f})
        for (int k = 0; k < 9; ++k) {
            const float a = lerp(-2.2f, 2.2f, float(k) / 8);
            screen(Vec3{dx + side * 0.085f, 0.850f, -0.3300f} + Vec3{std::sin(a) * 0.029f, 0, 0} + tilt * (std::cos(a) * 0.029f), {0.0035f, 0, 0}, tilt * 0.0035f, k > 6 ? Vec3{0.9f, 0.10f, 0.05f} : Vec3{0.75f, 0.80f, 0.85f});
        }
    screen({dx, 0.852f, -0.3300f}, {0.030f, 0, 0}, tilt * 0.012f, {0.85f, 0.45f, 0.12f});
    // Central screen with a map.
    b.ao = 0.9f;
    b.color = gloss;
    b.transform = b.transform * Mat4::translation({0.02f, 0.800f, -0.245f}) * toMat4(Quat::axisAngle({1, 0, 0}, -0.18f), {});
    b.beveledBox({0, 0, 0}, {0.140f, 0.078f, 0.008f}, 0.005f);
    b.color = carColor(CarMaterial::Screen, {0.020f, 0.045f, 0.060f});
    b.quad({-0.130f, -0.068f, 0.0085f}, {0.130f, -0.068f, 0.0085f}, {0.130f, 0.068f, 0.0085f}, {-0.130f, 0.068f, 0.0085f});
    b.color = carColor(CarMaterial::Screen, {0.75f, 0.32f, 0.08f});
    constexpr std::array route{Vec2{-0.09f, -0.04f}, Vec2{-0.05f, 0.02f}, Vec2{0.00f, 0.00f}, Vec2{0.03f, 0.045f}, Vec2{0.09f, 0.02f}};
    for (std::size_t i = 0; i + 1 < route.size(); ++i) {
        const Vec2 d = normalize(route[i + 1] - route[i]) * 0.0022f;
        const auto p = [&](Vec2 q, float s) { return Vec3{q.x - d.y * s, q.y + d.x * s, 0.009f}; };
        b.quad(p(route[i], -1), p(route[i + 1], -1), p(route[i + 1], 1), p(route[i], 1));
    }
    b.transform = cabin.base();
    // Air vents.
    for (const float x : {-0.64f, -0.105f, 0.165f, 0.64f}) {
        const float z = -0.268f + 0.05f * sq(x / 0.735f);
        b.color = carColor(CarMaterial::Metal, {0.6f, 0.6f, 0.62f});
        b.beveledBox({x, 0.716f, z + 0.004f}, {0.048f, 0.018f, 0.006f}, 0.003f);
        b.color = carColor(CarMaterial::Cabin, {0.2f, 0.2f, 0.2f});
        b.box({x, 0.716f, z + 0.010f}, {0.043f, 0.013f, 0.001f});
    }
}

void consoleAndTrim(MeshBuilder& b, const Cabin& cabin) {
    const Color leather = carColor(CarMaterial::Cabin, kLeather), suede = carColor(CarMaterial::Trim, cabin.design().accent), carpet = carColor(CarMaterial::Cabin, {0.7f, 0.7f, 0.7f});
    // Tunnel with the selector.
    b.ao = 0.7f;
    b.color = leather;
    std::vector<std::vector<Vec3>> rings;
    for (const auto& [z, y, w] : {std::tuple{-0.330f, 0.600f, 0.115f}, std::tuple{-0.200f, 0.505f, 0.110f}, std::tuple{0.050f, 0.480f, 0.105f}, std::tuple{0.200f, 0.520f, 0.100f}, std::tuple{0.560f, 0.525f, 0.098f}, std::tuple{0.620f, 0.480f, 0.090f}}) {
        const float h = y, half = w;
        rings.push_back({{-half, 0.235f, z}, {-half, h - 0.030f, z}, {-half + 0.022f, h, z}, {half - 0.022f, h, z}, {half, h - 0.030f, z}, {half, 0.235f, z}});
    }
    for (auto& r : rings) std::ranges::reverse(r);
    b.loft(rings, false, true, 0.9f);
    b.color = carColor(CarMaterial::Metal, {0.8f, 0.8f, 0.82f});
    b.cylinder({0, 0.480f, -0.060f}, {0, 0.575f, -0.045f}, 0.006f, 0.006f, 10);
    b.color = suede;
    b.beveledBox({0, 0.590f, -0.043f}, {0.020f, 0.026f, 0.020f}, 0.012f);
    b.color = leather;
    b.cylinder({0, 0.478f, -0.060f}, {0, 0.520f, -0.053f}, 0.042f, 0.014f, 14);

    // Floor, bulkhead, shelf behind the seats.
    b.ao = 0.4f;
    b.color = carpet;
    b.quad({-0.75f, 0.235f, 0.90f}, {0.75f, 0.235f, 0.90f}, {0.75f, 0.235f, -0.62f}, {-0.75f, 0.235f, -0.62f});
    b.quad({-0.47f, 0.235f, 1.25f}, {0.47f, 0.235f, 1.25f}, {0.47f, 0.235f, 0.90f}, {-0.47f, 0.235f, 0.90f});
    b.quad({-0.75f, 0.235f, -0.60f}, {0.75f, 0.235f, -0.60f}, {0.75f, 0.820f, -0.76f}, {-0.75f, 0.820f, -0.76f});
    b.ao = 0.7f;
    b.color = leather;
    // Rear row: two shallow bowls and a reclined backrest, with a shelf under the glass above it.
    for (const float x : {-0.31f, 0.31f}) {
        if (!cabin.design().rearSeats) break;
        const std::array base{Cushion{{x, 0.420f, 1.130f}, {0, 0.05f, -1}, 0.220f, 0.050f, 0.030f}, Cushion{{x, 0.430f, 0.960f}, {0, 0.05f, -1}, 0.235f, 0.055f, 0.040f}, Cushion{{x, 0.420f, 0.860f}, {0, -0.3f, -1}, 0.215f, 0.040f, 0.010f}};
        cushion(b, base, suede, leather);
        const std::array back{Cushion{{x, 0.450f, 1.140f}, {0, -1, -0.45f}, 0.215f, 0.045f, 0.030f}, Cushion{{x, 0.640f, 1.225f}, {0, -1, -0.45f}, 0.225f, 0.048f, 0.040f}, Cushion{{x, 0.800f, 1.300f}, {0, -1, -0.45f}, 0.190f, 0.036f, 0.010f}};
        cushion(b, back, suede, leather);
    }
    b.color = carpet;
    if (cabin.design().rearSeats) b.quad({-0.66f, 0.835f, 1.300f}, {-0.56f, 0.905f, 1.700f}, {0.56f, 0.905f, 1.700f}, {0.66f, 0.835f, 1.300f});
    else b.quad({-0.72f, 0.235f, 0.86f}, {-0.72f, 1.000f, 0.90f}, {0.72f, 1.000f, 0.90f}, {0.72f, 0.235f, 0.86f});  // bulkhead in front of the engine

    // The door trim follows the slope of the body.
    for (const float side : {-1.0f, 1.0f}) {
        const auto wall = [&](float y, float z) {
            const float x = cabin.skinSide(y, z) - (y > 0.80f ? 0.055f : 0.120f);
            // Above the rear arch the trim steps inwards: the wheel housing is there.
            const float toWheel = cabin.toRearWheel(y, z);
            return Vec3{side * lerp(std::min(x, 0.475f), x, smoothstep(0.440f, 0.500f, toWheel)), y, z};
        };
        const std::array<float, 7> heights{0.235f, 0.330f, 0.430f, 0.520f, 0.640f, 0.760f, 0.842f};
        for (std::size_t k = 0; k + 1 < heights.size(); ++k) {
            b.color = k == 3 || k == 4 ? suede : leather;
            std::vector<std::vector<Vec3>> strip;
            for (int i = 0; i <= 20; ++i) {
                const float z = lerp(-0.72f, cabin.design().rearSeats ? 1.28f : 0.86f, float(i) / 20);
                std::vector<Vec3> r{wall(heights[k], z), wall(heights[k + 1], z)};
                if (side > 0) std::ranges::reverse(r);
                strip.push_back(std::move(r));
            }
            for (auto& r : strip) std::ranges::reverse(r);
            b.loft(strip, false, false);
        }
        b.color = leather;
        b.beveledBox({side * 0.725f, 0.560f, 0.150f}, {0.040f, 0.022f, 0.230f}, 0.014f);
        b.color = carColor(CarMaterial::Metal, {0.8f, 0.8f, 0.82f});
        b.beveledBox({side * 0.745f, 0.700f, -0.050f}, {0.010f, 0.010f, 0.055f}, 0.004f);
    }
    // Interior mirror.
    b.color = carColor(CarMaterial::Plastic);
    b.ao = 0.9f;
    const float header = std::min(1.215f, cabin.skinTop(0, -0.090f) - 0.015f);
    b.beveledBox({0, header - 0.065f, -0.120f}, {0.110f, 0.027f, 0.010f}, 0.008f);
    b.cylinder({0, header - 0.040f, -0.125f}, {0, header, -0.090f}, 0.007f, 0.012f, 8);
    // Pedals.
    b.color = carColor(CarMaterial::Metal, {0.7f, 0.7f, 0.72f});
    for (const auto& [x, w] : {std::pair{-0.290f, 0.022f}, std::pair{-0.390f, 0.030f}}) b.beveledBox({x, 0.330f, -0.480f}, {w, 0.045f, 0.006f}, 0.003f);
}

MeshData steeringWheel(const Vec3& axis) {
    // Own axes: x to the right, axis towards the driver.
    MeshBuilder b;
    const Vec3 right{1, 0, 0}, up = normalize(cross(axis, right));
    b.transform = Mat4::fromBasis(right, up, axis, {});
    const Color leather = carColor(CarMaterial::Cabin, kLeather);
    b.color = leather;
    // Rim with a flat bottom.
    std::vector<Vec3> rim;
    for (int i = 0; i <= 48; ++i) {
        const float a = 2 * kPi<float> * float(i) / 48;
        rim.push_back({0.178f * std::cos(a), std::max(0.178f * std::sin(a), -0.150f), 0});
    }
    b.tube(rim, 0.0150f, 10);
    b.color = carColor(CarMaterial::Trim, {0.80f, 0.32f, 0.05f});
    b.beveledBox({0, 0.178f, 0.002f}, {0.012f, 0.0160f, 0.0162f}, 0.004f);  // centre mark
    b.color = leather;
    b.beveledBox({0, -0.005f, -0.010f}, {0.060f, 0.045f, 0.022f}, 0.016f);
    b.color = carColor(CarMaterial::GlossBlack);
    for (const float side : {-1.0f, 1.0f}) {
        b.beveledBox({side * 0.112f, 0.004f, -0.006f}, {0.056f, 0.016f, 0.006f}, 0.003f);
        b.beveledBox({side * 0.030f, -0.095f, -0.008f}, {0.008f, 0.052f, 0.005f}, 0.002f);
        b.color = carColor(CarMaterial::Carbon);
        b.beveledBox({side * 0.105f, 0.030f, -0.034f}, {0.040f, 0.040f, 0.003f}, 0.002f);  // shift paddles
        b.color = carColor(CarMaterial::GlossBlack);
    }
    b.cylinder({0, 0, -0.150f}, {0, 0, -0.020f}, 0.034f, 0.036f, 16);
    b.color = carColor(CarMaterial::Metal);
    b.cylinder({0, -0.002f, 0.012f}, {0, -0.002f, 0.0135f}, 0.014f, 0.013f, 20);
    return std::move(b.mesh);
}

}  // namespace

void buildCarInterior(const CarShape& shape, const CabinDesign& design, CarMeshes& out) {
    const Cabin cabin(shape, design);
    MeshBuilder b;
    b.transform = cabin.base();
    seat(b, cabin, -0.365f);
    seat(b, cabin, 0.365f);
    dashboard(b, cabin);
    consoleAndTrim(b, cabin);
    out.interior.append(b.mesh);
    out.steeringPivot = transformPoint(cabin.base(), {-0.365f, 0.772f, -0.150f});
    out.steeringAxis = normalize(Vec3{0, 0.42f, 1.0f});
    out.steeringWheel = steeringWheel(out.steeringAxis);
}

}  // namespace kromka
