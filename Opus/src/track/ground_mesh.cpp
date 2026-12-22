#include "track/ground_mesh.hpp"

namespace kromka {
namespace {

Vec3 triangleNormal(const Vec3& a, const Vec3& b, const Vec3& c) { return cross(b - a, c - a); }

// Area-weighted normals of the adjacent triangles: smooth, yet exactly matching the mesh.
void accumulateNormals(GroundMesh& mesh, std::size_t firstTriangle, std::size_t firstVertex) {
    for (std::size_t t = firstTriangle; t < mesh.triangles.size(); ++t) {
        const auto& i = mesh.triangles[t].index;
        const Vec3 n = triangleNormal(mesh.vertices[i[0]].position, mesh.vertices[i[1]].position, mesh.vertices[i[2]].position);
        for (const std::uint32_t k : i) mesh.vertices[k].normal += n;
    }
    for (std::size_t v = firstVertex; v < mesh.vertices.size(); ++v) mesh.vertices[v].normal = normalize(mesh.vertices[v].normal);
}

void buildRoad(const Track& track, GroundMesh& mesh) {
    const auto rows = std::uint32_t(track.sampleCount());
    constexpr std::uint32_t columns = GroundMesh::kColumns;
    // The first and last rows coincide: identical vertex coordinates close the seam.
    for (std::uint32_t row = 0; row <= rows; ++row) {
        const double s = double(row % rows) * track.step();
        const double unwrapped = double(row) * track.step();
        for (const double lateral : groundColumns(track, s))
            mesh.vertices.push_back({toFloat(track.surfacePoint(s, lateral)), {}, float(unwrapped), float(lateral)});
    }
    for (std::uint32_t first = 0; first < rows; first += GroundMesh::kRowsPerSection) {
        const std::uint32_t last = std::min(first + GroundMesh::kRowsPerSection, rows);
        const auto firstTriangle = std::uint32_t(mesh.triangles.size());
        for (std::uint32_t row = first; row < last; ++row) {
            const double s = (double(row) + 0.5) * track.step();
            for (std::uint32_t c = 0; c + 1 < columns; ++c) {
                const std::uint32_t a = row * columns + c, b = a + 1, d = a + columns, e = d + 1;
                const double lateral = 0.5 * double(mesh.vertices[a].lateral + mesh.vertices[b].lateral);
                const Surface surface = track.surfaceAt(s, lateral);
                // The row axis runs to the right, rows run forwards; counter-clockwise when seen from above.
                mesh.triangles.push_back({{a, b, e}, surface});
                mesh.triangles.push_back({{a, e, d}, surface});
            }
        }
        mesh.sections.push_back({double(first) * track.step(), double(last) * track.step(), first * columns, last - first + 1,
                                 firstTriangle, std::uint32_t(mesh.triangles.size()) - firstTriangle});
    }
    accumulateNormals(mesh, 0, 0);
    // Average the normals of the first and last rows so that lighting does not reveal the seam.
    for (std::uint32_t c = 0; c < columns; ++c) {
        Vec3& a = mesh.vertices[c].normal;
        Vec3& b = mesh.vertices[rows * columns + c].normal;
        a = b = normalize(a + b);
    }
}

void buildKerbs(const Track& track, GroundMesh& mesh) {
    constexpr double step = 0.25;
    constexpr std::array<double, 5> offsets{-0.03, 0.07, 0.46, 0.84, Track::kKerbWidth};
    constexpr std::array<double, 5> heights{-0.012, 0.016, 0.040, 0.052, -0.05};
    constexpr std::array<double, 5> ribs{0, 0.4, 1, 1, 0};
    constexpr auto columns = std::uint32_t(offsets.size());

    for (const Side side : {Side::Left, Side::Right}) {
        const double sign = sideSign(side);
        const auto total = std::uint32_t(track.length() / step);
        const auto present = [&](std::uint32_t i) { return track.sideProfile(side, double(i) * step).kerb > 0.03; };
        for (std::uint32_t i = 0; i < total;) {
            if (!present(i)) { ++i; continue; }
            std::uint32_t end = i;
            while (end < total && end - i < 128 && present(end)) ++end;
            const auto firstVertex = std::uint32_t(mesh.vertices.size());
            const auto firstTriangle = std::uint32_t(mesh.triangles.size());
            const std::uint32_t rows = end - i + 1;
            for (std::uint32_t r = 0; r < rows; ++r) {
                const double s = double(i + r) * step;
                const double w = track.frame(s).halfWidth, amount = track.sideProfile(side, s).kerb;
                const double rib = (i + r) % 2 == 0 ? 0.0 : 0.016;
                for (std::uint32_t c = 0; c < columns; ++c) {
                    const double lateral = sign * (w + offsets[c]);
                    DVec3 p = track.surfacePoint(s, lateral);
                    p.y += lerp(-0.03, heights[c] + rib * ribs[c], amount);
                    mesh.vertices.push_back({toFloat(p), {}, float(s), float(lateral)});
                }
            }
            for (std::uint32_t r = 0; r + 1 < rows; ++r) {
                for (std::uint32_t c = 0; c + 1 < columns; ++c) {
                    const std::uint32_t a = firstVertex + r * columns + c, b = a + 1, d = a + columns, e = d + 1;
                    if (side == Side::Right) {
                        mesh.triangles.push_back({{a, b, e}, Surface::Kerb});
                        mesh.triangles.push_back({{a, e, d}, Surface::Kerb});
                    } else {
                        mesh.triangles.push_back({{a, e, b}, Surface::Kerb});
                        mesh.triangles.push_back({{a, d, e}, Surface::Kerb});
                    }
                }
            }
            accumulateNormals(mesh, firstTriangle, firstVertex);
            mesh.kerbSections.push_back({double(i) * step, double(end) * step, firstVertex, rows, firstTriangle,
                                         std::uint32_t(mesh.triangles.size()) - firstTriangle});
            i = end;
        }
    }
}

}  // namespace

std::array<double, GroundMesh::kColumns> groundColumns(const Track& track, double s) {
    std::array<double, GroundMesh::kColumns> out{};
    const double w = track.frame(s).halfWidth;
    for (const Side side : {Side::Left, Side::Right}) {
        const double barrier = track.sideProfile(side, s).barrierOffset;
        constexpr double drainEnd = Track::kDrainStart + Track::kDrainWidth;
        const double inner = std::max(barrier - drainEnd, 0.9);
        const std::array<double, GroundMesh::kSideColumns> e{
            0.475, Track::kKerbWidth, Track::kShoulderWidth, Track::kDrainStart, Track::kDrainStart + 0.23, Track::kDrainStart + 0.47, drainEnd,
            drainEnd + inner * 0.33, drainEnd + inner * 0.67, drainEnd + inner, drainEnd + inner + 0.8, drainEnd + inner + 1.8};
        for (std::uint32_t i = 0; i < GroundMesh::kSideColumns; ++i) {
            if (side == Side::Left) out[GroundMesh::kSideColumns - 1 - i] = -w - e[i];
            else out[GroundMesh::kSideColumns + GroundMesh::kRoadColumns + i] = w + e[i];
        }
    }
    for (std::uint32_t i = 0; i < GroundMesh::kRoadColumns; ++i)
        out[GroundMesh::kSideColumns + i] = lerp(-w, w, double(i) / double(GroundMesh::kRoadColumns - 1));
    return out;
}

GroundMesh buildGroundMesh(const Track& track) {
    GroundMesh mesh;
    buildRoad(track, mesh);
    buildKerbs(track, mesh);
    return mesh;
}

std::vector<WallSegment> buildWalls(const Track& track) {
    constexpr double spacing = 2.0;
    const auto count = std::size_t(std::llround(track.length() / spacing));
    const double ds = track.length() / double(count);
    std::vector<WallSegment> walls;
    walls.reserve(count * 2);
    for (const Side side : {Side::Left, Side::Right}) {
        const double sign = sideSign(side);
        const auto point = [&](std::size_t i) {
            const double s = double(i % count) * ds;
            return track.surfacePoint(s, sign * (track.frame(s).halfWidth + track.sideProfile(side, s).barrierOffset));
        };
        for (std::size_t i = 0; i < count; ++i) {
            const DVec3 a = point(i), b = point(i + 1);
            const DVec2 along = normalize(DVec2{b.x - a.x, b.z - a.z});
            // Turn the tangent towards the road: left for the right wall, right for the left one.
            const DVec2 normal = DVec2{along.y, -along.x} * sign;
            walls.push_back({{a.x, a.z}, {b.x, b.z}, normal, std::min(a.y, b.y) - 2.0, std::max(a.y, b.y) + 6.0,
                             track.sideProfile(side, (double(i) + 0.5) * ds).barrier});
        }
    }
    return walls;
}

}  // namespace kromka
