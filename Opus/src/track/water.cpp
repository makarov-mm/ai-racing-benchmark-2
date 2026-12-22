#include "track/water.hpp"

#include "core/parallel.hpp"
#include "core/random.hpp"

namespace kromka {
namespace {

// Distances are measured from the start line. The circuit is mostly dry; the deepest pools lie where it is almost level.
constexpr WaterPool kPools[] = {
    {"Start descent", 152, 2.7, 13, 2.8, 3.2},          // shallow patch after the start
    {"Start descent, left film", 214, -2.4, 9, 2.0, 2.4},
    {"Lighthouse apex", 716, 4.8, 9, 1.15, 6.5},        // inside of the fast bend, reaches the right wheels
    {"Breakwater flat", 817, -2.7, 11, 2.0, 11.0},      // the flattest place by the sea
    {"Gallery seepage", 1211, 2.4, 14, 2.4, 6.5},       // shaded, fed by the mountain wall
    {"Hairpin braking zone", 1362, 2.6, 17, 2.7, 6.0},  // the right half of the braking zone
    {"Hairpin exit", 1549, -2.6, 10, 2.1, 3.4},
    {"Rock seepage", 1716, -2.2, 10, 2.0, 2.4},         // a film below the wet rock wall
    {"Pass, left pool", 2497, -2.9, 10, 1.6, 5.5},      // uneven pair on the summit straight
    {"Pass, right pool", 2521, 2.5, 11, 2.0, 11.5},
};

}  // namespace

std::span<const WaterPool> WaterField::pools() { return kPools; }

double WaterField::capacity(double slope) { return kMaxDepth * std::clamp(1.0 - slope / 0.078, 0.0, 1.0); }

WaterField::WaterField(const Track& track) : trackLength_(track.length()) {
    // Pools closer than a zone length share one grid.
    std::vector<double> centers;
    for (std::size_t i = 0; i < std::size(kPools); ++i) {
        if (i + 1 < std::size(kPools) && kPools[i + 1].s + kPools[i + 1].halfLength - kPools[i].s + kPools[i].halfLength < double(kColumns) * kCell - 8) {
            centers.push_back(0.5 * (kPools[i].s - kPools[i].halfLength + kPools[i + 1].s + kPools[i + 1].halfLength));
            ++i;
        } else {
            centers.push_back(kPools[i].s);
        }
    }
    zones_.resize(centers.size());
    zoneAt_.assign(std::size_t(trackLength_) + 2, -1);
    for (std::size_t z = 0; z < zones_.size(); ++z) {
        Zone& zone = zones_[z];
        zone.fromS = centers[z] - 0.5 * zone.length();
        zone.cells.resize(kColumns * kRows);
        for (auto m = std::size_t(zone.fromS); m <= std::size_t(zone.fromS + zone.length()); ++m) zoneAt_[m] = std::int8_t(z);
    }
    parallelFor(zones_.size() * kColumns, [&](std::size_t task) {
        Zone& zone = zones_[task / kColumns];
        const std::size_t column = task % kColumns;
        const double s = zone.fromS + (double(column) + 0.5) * kCell;
        for (std::size_t row = 0; row < kRows; ++row) {
            const WaterSample w = evaluate(track, s, (double(row) + 0.5 - 0.5 * double(kRows)) * kCell);
            zone.cells[row * kColumns + column] = {float(w.depth), float(w.damp)};
        }
    });
    for (Zone& zone : zones_) {
        const auto deepest = std::ranges::max_element(zone.cells, {}, &Vec2::x);
        const auto index = std::size_t(deepest - zone.cells.begin());
        zone.deepest = double(deepest->x);
        zone.deepS = zone.fromS + (double(index % kColumns) + 0.5) * kCell;
        zone.deepLateral = (double(index / kColumns) + 0.5 - 0.5 * double(kRows)) * kCell;
        zone.center = track.surfacePoint(zone.deepS, zone.deepLateral) + track.surfaceNormal(zone.deepS, zone.deepLateral) * zone.deepest;
        zone.normal = track.surfaceNormal(zone.deepS, zone.deepLateral);
    }
}

WaterSample WaterField::evaluate(const Track& track, double s, double lateral) const {
    const TrackFrame f = track.frame(s);
    const double edge = f.halfWidth - std::abs(lateral);
    if (edge < -0.6) return {};
    // Crossfall of the crowned road and the grade together decide how much water stays.
    const double crossfall = std::abs(std::tan(f.bank)) + 0.015 * (1.0 - smoothstep(0.01, 0.04, std::abs(f.bank)));
    const double limit = capacity(std::hypot(f.grade, crossfall)) * 1000;

    // Road relief in millimetres: long undulations, local settlement, coarse aggregate and the ruts of the racing line.
    const float a = float(s), b = float(lateral);
    const double broad = double(fbm(a * 0.23f, b * 0.52f, 3, 41));
    const double local = double(gradientNoise(a * 0.95f, b * 1.55f, 43));
    const double fine = double(gradientNoise(a * 3.6f, b * 4.4f, 47)) + 0.5 * double(gradientNoise(a * 9.0f, b * 9.0f, 48));
    const double lane = std::abs(lateral - track.racingLine(s));
    const double rut = std::exp(-sq((lane - 0.80) / 0.30));

    double depth = 0, damp = 0;
    for (const WaterPool& pool : kPools) {
        const double u = wrapDelta(s, pool.s, trackLength_) / pool.halfLength, v = (lateral - pool.lateral) / pool.halfWidth;
        const double r = std::sqrt(u * u + v * v);
        if (r > 1.9) continue;
        const double target = std::min(pool.depth, limit);
        const double basin = 1.30 * (1 - smoothstep(0.15, 1.15, r)) - 0.42 * smoothstep(0.7, 1.7, r) - 0.18;
        const double relief = 0.85 * broad + 0.30 * local + 0.07 * fine - 0.10 * rut;
        const double level = target * (basin - relief);
        // A smooth minimum keeps the level bed of the pool below the depth that this slope can hold.
        if (level > 0) depth = std::max(depth, level / (1 + level / std::max(3.2 * target, 0.01)) * 1.08);
        damp = std::max(damp, smoothstep(-0.75, 0.05, basin - relief) * smoothstep(0.0, 1.0, limit));
    }
    depth = std::min(depth, limit);
    // Kerbs stand above the water, and loose verges soak it up.
    const double inside = smoothstep(-0.05, 0.30, edge);
    return {depth * inside / 1000, damp * smoothstep(-0.55, 0.1, edge)};
}

WaterSample WaterField::sample(double s, double lateral) const {
    s = wrap(s, trackLength_);
    const auto index = zoneAt_[std::size_t(s)];
    if (index < 0) return {};
    const Zone& zone = zones_[std::size_t(index)];
    const double x = (s - zone.fromS) / kCell - 0.5, y = lateral / kCell + 0.5 * double(kRows) - 0.5;
    if (x < 0 || y < 0 || x >= double(kColumns - 1) || y >= double(kRows - 1)) return {};
    const auto i = std::size_t(x), j = std::size_t(y);
    const float tx = float(x - double(i)), ty = float(y - double(j));
    const Vec2* p = zone.cells.data() + j * kColumns + i;
    const Vec2 value = lerp(lerp(p[0], p[1], tx), lerp(p[kColumns], p[kColumns + 1], tx), ty);
    return {double(value.x), double(value.y)};
}

}  // namespace kromka
