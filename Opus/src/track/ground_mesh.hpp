// Triangle mesh of the road, kerbs and verges.
// The same vertex and index arrays feed the renderer and the physics contacts.
#pragma once

#include <vector>

#include "track/track.hpp"

namespace kromka {

struct GroundVertex {
    Vec3 position;
    Vec3 normal;
    float s{};        // distance along the axis; does not wrap at the seam
    float lateral{};  // lateral coordinate
};

struct GroundTriangle {
    std::array<std::uint32_t, 3> index{};
    Surface surface{Surface::Asphalt};
};

// Continuous mesh section for culling and LOD.
struct GroundSection {
    double fromS{}, toS{};
    std::uint32_t firstVertex{}, rows{};
    std::uint32_t firstTriangle{}, triangleCount{};
};

struct GroundMesh {
    // Columns of a vertex row from left to right: verge, asphalt, verge.
    static constexpr std::uint32_t kSideColumns = 12;
    static constexpr std::uint32_t kRoadColumns = 11;
    static constexpr std::uint32_t kColumns = 2 * kSideColumns + kRoadColumns;
    static constexpr std::uint32_t kRowsPerSection = 32;

    std::vector<GroundVertex> vertices;
    std::vector<GroundTriangle> triangles;
    std::vector<GroundSection> sections;      // road with verges
    std::vector<GroundSection> kerbSections;  // ribbed kerbs
};

// Lateral coordinates of the columns of one row.
std::array<double, GroundMesh::kColumns> groundColumns(const Track& track, double s);
GroundMesh buildGroundMesh(const Track& track);

// Inner face of a barrier as a vertical wall.
struct WallSegment {
    DVec2 a, b;          // (x, z), along the driving direction
    DVec2 normal;        // towards the road
    double bottom{}, top{};
    BarrierKind kind{BarrierKind::Guardrail};
};
std::vector<WallSegment> buildWalls(const Track& track);

}  // namespace kromka
