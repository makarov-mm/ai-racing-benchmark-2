// Internal parts of the car builder: materials, the skin mesher, the toolkit for bolt-on parts and the recipes of the four cars.
#pragma once

#include <string_view>

#include "world/car_shape.hpp"
#include "world/sign_atlas.hpp"
#include "world/world.hpp"

namespace kromka {

// The numbers match the constants in shaders/car_common.glsl.
enum class CarMaterial : std::uint8_t {
    Paint, GlossBlack, Plastic, Rubber, Alloy, Disc, Caliper, Metal, Cabin, Trim, Lens, Tail, ReverseLamp, Running, Reflector, Plate, Carbon, Screen, Glass, Tread
};

// Colour is given in linear space and stored in the vertex as a square root: eight bits then suffice for dark tones too.
inline Color carColor(CarMaterial material, const Vec3& tint = {1, 1, 1}) {
    return Color::rgb(std::sqrt(tint.x), std::sqrt(tint.y), std::sqrt(tint.z)).withAlpha(std::uint8_t(material));
}

struct CarMeshes {
    MeshData body, glass, interior, steeringWheel;
    std::array<MeshData, 2> wheel;
    std::array<MeshData, 4> hub;  // wheel order: front left, front right, rear left, rear right
    Vec3 steeringPivot, steeringAxis;
    std::array<Vec3, 2> headlights, tailLights;
};

// Fine is the car next to the camera, Coarse the same shape for distant views, cube maps, ray tracing and soft shadows.
enum class MeshDetail : std::uint8_t { Fine, Coarse };

// ---------------------------------------------------------------- toolkit

// Builds bolt-on parts in drawing coordinates and settles them on the skin.
class CarToolkit {
public:
    CarToolkit(const CarShape& shape, CarMeshes& out, SignId plate, MeshDetail detail);
    ~CarToolkit();
    CarToolkit(const CarToolkit&) = delete;
    CarToolkit& operator=(const CarToolkit&) = delete;

    const CarShape& shape() const { return shape_; }
    const CarDesign& design() const { return shape_.design(); }
    MeshBuilder& mesh() { return b_; }
    CarMeshes& out() { return out_; }
    bool fine() const { return detail_ == MeshDetail::Fine; }
    int segments(int fine) const { return detail_ == MeshDetail::Fine ? fine : std::max(fine / 3, 5); }

    // Points of the skin found by projection.
    float frontZ(float x, float y) const { return float(-2.8 + shape_.hit({x, y, -2.8}, {0, 0, 1}, 2.4)); }
    float rearZ(float x, float y) const { return float(2.9 - shape_.hit({x, y, 2.9}, {0, 0, -1}, 2.4)); }
    float topY(float x, float z) const { return float(1.7 - shape_.hit({x, 1.7, z}, {0, -1, 0}, 1.7)); }
    float sideX(float y, float z) const { return float(1.4 - shape_.hit({1.4, y, z}, {-1, 0, 0}, 1.3)); }

    void material(CarMaterial m, const Vec3& tint = {1, 1, 1}) { b_.color = carColor(m, tint); }
    void paint() { material(CarMaterial::Paint, design().paint); }
    // Moves the origin of the following shapes; without arguments back to the drawing axes.
    void frame(const Vec3& origin = {}, const Quat& turn = {});

    // Ring of a closed profile (sideways, up) in the frame of a point.
    static std::vector<Vec3> ring(std::span<const Vec2> profile, const Vec3& origin, const Vec3& right, const Vec3& up, Vec2 scale = {1, 1});
    // Blade along the nose, tail or sill: body outline points and their horizontal normals.
    void blade(const std::vector<Vec3>& path, std::span<const Vec2> profile, bool taper);
    // Horizontal slats that follow the nose or tail between x0 and x1 wherever the area exists.
    void slats(float x0, float x1, float y0, float y1, int count, float depth, bool rear, const Feature& inside);
    // Light guide on the skin; the points are (across, height).
    void glowLine(std::span<const Vec2> line, float side, float radius, float depth, bool rear);
    // Projector lens in a metal tube, turned slightly outwards.
    void projector(float side, float x, float y, float radius, float depth = 0.040f);
    void tailpipe(float x, float y, float radius, float from, float to, float tilt = 0.05f);
    void diffuserFin(float x, float half, std::span<const Vec3> top, std::span<const Vec3> bottom);
    void plates(float rearY, float rearTilt, float frontY, float frontTilt, float lampY);
    struct Mirror {
        Vec3 base, head;
        float halfWidth{0.100f}, halfHeight{0.060f};
        bool painted{true};
    };
    void mirrors(const Mirror& mirror);
    void handles(float y, float from, float to);
    void wipers(std::span<const std::pair<float, float>> spans, float bladeFrom, float bladeTo, float pivot, float bow);
    // Raised letters made from the strokes of the in-house font.
    void letteringOnTail(std::string_view text, float x, float y, float capHeight, float spacing);
    // Wheel-arch liners close the arch from inside; their radius exceeds the cut-out, so the wheel clears the edge at full travel.
    void wheelWells(float frontInner, float rearInner, float lowOuter);

private:
    const CarShape& shape_;
    CarMeshes& out_;
    SignId plate_;
    MeshDetail detail_;
    MeshBuilder b_;
};

// ---------------------------------------------------------------- wheels

enum class SpokeStyle : std::uint8_t {
    SplitFive,   // five spokes that divide into a Y, machined face
    Blades,      // ten thin forged blades with a central lock
    Mesh,        // fifteen fine silver spokes
    Rally,       // eight flat spokes
};
constexpr int spokeCount(SpokeStyle style) { return std::array{5, 10, 15, 8}[std::size_t(style)]; }

struct WheelDesign {
    float radius{0.340f}, rim{0.2440f};
    std::array<float, 2> width{0.245f, 0.285f};        // front, rear
    std::array<float, 2> discRadius{0.188f, 0.178f};
    SpokeStyle style{SpokeStyle::SplitFive};
    Vec3 face{1.0f, 1.0f, 1.0f}, barrel{0.16f, 0.165f, 0.18f};  // tints of the alloy
    Vec3 caliper{0.86f, 0.62f, 0.035f};
};

// ---------------------------------------------------------------- cabin

struct CabinDesign {
    float shift{};            // of the whole cabin along the car, m
    float lift{};             // of the floor and seats
    float seatScale{1};       // height of the seat backs
    Vec3 accent{0.20f, 0.075f, 0.022f};  // inserts
    bool rearSeats{true};
    float dashFrom{-0.760f};  // where the dashboard meets the windscreen
};

// ---------------------------------------------------------------- recipes

struct CarRecipe {
    CarDesign design;
    WheelDesign wheels;
    CabinDesign cabin;
    SignId plate{};
    void (*parts)(CarToolkit& kit){};
};
CarRecipe merrowRecipe();
CarRecipe volnaRecipe();
CarRecipe sosnaRecipe();
CarRecipe iskraRecipe();

void buildCarBody(const CarShape& shape, CarMeshes& out, MeshDetail detail);
void buildCarInterior(const CarShape& shape, const CabinDesign& cabin, CarMeshes& out);
void buildCarWheels(const WheelDesign& design, CarMeshes& out, MeshDetail detail);

}  // namespace kromka
