// Vertex formats and the mesh builder for procedural models.
#pragma once

#include <array>
#include <functional>
#include <span>
#include <vector>

#include "core/math.hpp"

namespace kromka {

struct Color {
    std::uint8_t r{255}, g{255}, b{255}, a{255};

    static constexpr Color rgb(float r, float g, float b, float a = 1) {
        const auto q = [](float v) { return std::uint8_t(std::clamp(v, 0.0f, 1.0f) * 255.0f + 0.5f); };
        return {q(r), q(g), q(b), q(a)};
    }
    constexpr Color withAlpha(std::uint8_t alpha) const { return {r, g, b, alpha}; }
};

// The normal is stored in 16 bits: eight are not enough for a smooth highlight on the body.
struct Vertex {
    Vec3 position;
    std::array<std::int16_t, 4> normal{};  // xyz and ambient occlusion
    Vec2 uv;
    Color color;
};
static_assert(sizeof(Vertex) == 32);

// Instance of a plant or prop: rotation around the vertical only.
struct Instance {
    Vec4 position;  // xyz and scale
    Vec4 rotation;  // cos, sin, tint, sky visibility
};

// Tyre mark vertex: position with intensity and (length, across, segment number, type).
struct SkidVertex {
    Vec4 position;
    Vec4 data;
};

inline std::array<std::int16_t, 4> packNormal(const Vec3& n, float ao) {
    const auto q = [](float v) { return std::int16_t(std::lround(std::clamp(v, -1.0f, 1.0f) * 32767.0f)); };
    return {q(n.x), q(n.y), q(n.z), q(ao)};
}
inline Vec3 unpackNormal(const Vertex& v) {
    return {float(v.normal[0]) / 32767.0f, float(v.normal[1]) / 32767.0f, float(v.normal[2]) / 32767.0f};
}

struct MeshData {
    std::vector<Vertex> vertices;
    std::vector<std::uint32_t> indices;

    std::uint32_t indexCount() const { return std::uint32_t(indices.size()); }
    Aabb bounds() const;
    void append(const MeshData& other);
};

// Builder: keeps the transform, colour and material, adds common shapes.
class MeshBuilder {
public:
    MeshData mesh;
    Mat4 transform;
    Color color;
    float ao{1};
    Vec2 uvScale{1, 1};

    std::uint32_t vertex(const Vec3& p, const Vec3& n, Vec2 uv) {
        mesh.vertices.push_back({transformPoint(transform, p), packNormal(normalize(transformVector(transform, n)), ao), {uv.x * uvScale.x, uv.y * uvScale.y}, color});
        return std::uint32_t(mesh.vertices.size() - 1);
    }
    void triangle(std::uint32_t a, std::uint32_t b, std::uint32_t c) { mesh.indices.insert(mesh.indices.end(), {a, b, c}); }

    // Counter-clockwise quad; the texture is in metres unless uv is given.
    void quad(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d);
    void quad(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d, Vec2 uvMin, Vec2 uvMax);
    void box(const Vec3& center, const Vec3& half);
    void beveledBox(const Vec3& center, const Vec3& half, float bevel);
    // Truncated cone between two points.
    void cylinder(const Vec3& from, const Vec3& to, float radiusFrom, float radiusTo, int segments, bool caps = true);
    void tube(std::span<const Vec3> path, float radius, int segments);
    // Body of revolution around Y: profile (radius, height) from bottom to top; hard edges chosen by angle.
    void lathe(std::span<const Vec2> profile, int segments, float creaseAngle = 0.6f);
    // Surface through a series of sections: smooth along, with edges across wherever the angle between faces exceeds the threshold.
    void loft(const std::vector<std::vector<Vec3>>& rings, bool closed, bool caps, float creaseAngle = 0.7f);

private:
    void fan(std::span<const Vec3> ring, const Vec3& normal);
};

}  // namespace kromka
