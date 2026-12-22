// Proving ground: flat areas with one surface for measuring acceleration, braking and slides.
#pragma once

#include <utility>
#include <vector>

#include "sim/vehicle.hpp"

namespace kromka::testing {

// Strip along -Z from zero; surface and wetness are uniform over the whole area.
inline CollisionWorld makeStrip(double length, double halfWidth, Surface surface, double wetness = 0, std::vector<WallSegment> walls = {}) {
    GroundMesh mesh;
    constexpr double cell = 10.0;
    const auto rows = std::uint32_t(length / cell), columns = std::uint32_t(2 * halfWidth / cell);
    for (std::uint32_t r = 0; r <= rows; ++r)
        for (std::uint32_t c = 0; c <= columns; ++c) {
            const double x = -halfWidth + c * cell, s = r * cell - 60.0;
            mesh.vertices.push_back({{float(x), 0, float(-s)}, {0, 1, 0}, float(s), float(x)});
        }
    for (std::uint32_t r = 0; r < rows; ++r)
        for (std::uint32_t c = 0; c < columns; ++c) {
            const std::uint32_t a = r * (columns + 1) + c, b = a + 1, d = a + columns + 1, e = d + 1;
            mesh.triangles.push_back({{a, b, e}, surface});
            mesh.triangles.push_back({{a, e, d}, surface});
        }
    return CollisionWorld(std::move(mesh), std::move(walls), wetness);
}

inline Vehicle makeVehicle(double speed = 0, double yaw = 0) {
    Vehicle vehicle;
    vehicle.placeAt({0, 0, 0}, {-std::sin(yaw), 0, -std::cos(yaw)}, {0, 1, 0}, speed);
    return vehicle;
}

}  // namespace kromka::testing
