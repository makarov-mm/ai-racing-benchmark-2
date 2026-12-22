// Intersection queries against the surface and barriers through a uniform grid.
#pragma once

#include <functional>
#include <optional>
#include <span>
#include <vector>

#include "track/ground_mesh.hpp"
#include "track/water.hpp"

namespace kromka {

struct GroundHit {
    double distance{};
    DVec3 point, normal;
    double s{}, lateral{};
    Surface surface{Surface::Asphalt};
    WaterSample water;
};

class CollisionWorld {
public:
    // Water as a function of road coordinates; test areas use it instead of the pools of the circuit.
    using WaterFunction = std::function<WaterSample(double s, double lateral)>;

    explicit CollisionWorld(const Track& track);
    // Arbitrary mesh with uniform wetness: 1 is saturated asphalt under a film of one millimetre.
    CollisionWorld(GroundMesh ground, std::vector<WallSegment> walls, double uniformWetness);
    CollisionWorld(GroundMesh ground, std::vector<WallSegment> walls, WaterFunction water);

    const GroundMesh& ground() const { return ground_; }
    std::span<const WallSegment> walls() const { return walls_; }
    const std::optional<WaterField>& water() const { return water_; }
    WaterSample waterAt(double s, double lateral) const { return water_ ? water_->sample(s, lateral) : waterFunction_(s, lateral); }

    // Nearest intersection of a ray with the surface triangles.
    std::optional<GroundHit> raycast(const DVec3& origin, const DVec3& direction, double maxDistance) const;
    // Indices of the walls whose cells touch the circle; the caller reuses the buffer.
    void collectWalls(DVec2 center, double radius, std::vector<std::uint32_t>& out) const;

private:
    // Compressed per-cell lists: offsets[cell]..offsets[cell + 1].
    struct CellIndex {
        double cellSize{1};
        DVec2 origin;
        int columns{}, rows{};
        std::vector<std::uint32_t> offsets, items;

        int column(double x) const { return std::clamp(int((x - origin.x) / cellSize), 0, columns - 1); }
        int row(double y) const { return std::clamp(int((y - origin.y) / cellSize), 0, rows - 1); }
        std::span<const std::uint32_t> cell(int cx, int cy) const {
            const auto i = std::size_t(cy) * std::size_t(columns) + std::size_t(cx);
            return {items.data() + offsets[i], items.data() + offsets[i + 1]};
        }
    };
    struct Rect {
        DVec2 lo, hi;
    };
    static CellIndex buildIndex(std::span<const Rect> rects, double cellSize);
    void buildIndices();

    const Track* track_{};
    std::optional<WaterField> water_;
    WaterFunction waterFunction_;
    GroundMesh ground_;
    std::vector<WallSegment> walls_;
    CellIndex triangleIndex_, wallIndex_;
};

}  // namespace kromka
