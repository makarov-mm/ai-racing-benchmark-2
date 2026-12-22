// Standing water on the road. One depth field feeds the picture, the tyre contacts, the drivers and the spray.
//
// Every wet zone owns a fine grid in road coordinates (distance along the axis, lateral offset). A pool is the part of the
// road relief that lies below the local water level, so its outline follows ruts and unevenness instead of a drawn ellipse.
#pragma once

#include <span>
#include <string_view>
#include <vector>

#include "track/track.hpp"

namespace kromka {

struct WaterSample {
    double depth{};  // m of standing water
    double damp{};   // 0 is dry asphalt, 1 is saturated asphalt
};

// Placement of a pool; the deepest point is limited further by the local slope.
struct WaterPool {
    std::string_view name;
    double s{}, lateral{};             // centre, m
    double halfLength{}, halfWidth{};  // m
    double depth{};                    // wanted deepest point, mm
};

class WaterField {
public:
    static constexpr double kCell = 0.0625;       // m
    static constexpr std::size_t kColumns = 896;  // along the road, 56 m
    static constexpr std::size_t kRows = 208;     // across the road, 13 m
    static constexpr double kMaxDepth = 0.013;    // m

    // A stretch of road with its own grid. Neighbouring pools may share one zone.
    struct Zone {
        double fromS{};
        double deepest{};             // m
        std::vector<Vec2> cells;      // depth in m and dampness, row by row
        DVec3 center, normal;         // water plane near the deepest point
        double deepS{}, deepLateral{};
        double length() const { return double(kColumns) * kCell; }
    };

    explicit WaterField(const Track& track);

    WaterSample sample(double s, double lateral) const;
    double depth(double s, double lateral) const { return sample(s, lateral).depth; }
    std::span<const Zone> zones() const { return zones_; }
    static std::span<const WaterPool> pools();

    // Deepest water that a surface with the given slope (tangent) can hold, m.
    static double capacity(double slope);

private:
    WaterSample evaluate(const Track& track, double s, double lateral) const;

    double trackLength_{};
    std::vector<Zone> zones_;
    std::vector<std::int8_t> zoneAt_;  // zone index for every metre of the track, -1 where it is dry
};

}  // namespace kromka
