#include "track/track.hpp"

#include <cassert>
#include <numeric>

#include "core/random.hpp"

namespace kromka {
namespace {

struct ControlPoint {
    double x, z, height, halfWidth;
};

// Control points of a closed uniform cubic B-spline.
// Four consecutive points on one line give a mathematically exact straight; curvature is continuous everywhere, including the seam.
constexpr ControlPoint kControl[] = {
    // onto the start straight, descent to the sea
    {268, -352, 52.8, 5.5}, {281, -274, 52.4, 5.9}, {287, -156, 49.0, 6.0}, {293, -38, 42.6, 6.0},
    {299, 80, 35.6, 6.0}, {305, 198, 29.2, 6.0}, {311, 316, 24.6, 5.9},
    // fast right-hand bend at the lighthouse
    {284, 404, 21.6, 5.7}, {214, 456, 19.8, 5.5}, {128, 462, 18.8, 5.3}, {56, 420, 18.4, 5.1},
    // S-bends above the cliff
    {4, 368, 18.4, 5.0}, {-48, 362, 18.2, 5.0}, {-96, 406, 17.6, 5.0}, {-146, 430, 16.8, 5.0},
    {-196, 398, 16.2, 5.0}, {-252, 360, 15.6, 5.0},
    // gallery
    {-314, 358, 14.8, 5.1}, {-374, 376, 13.6, 5.2},
    // braking zone
    {-434, 393, 12.0, 5.5}, {-492, 403, 10.4, 5.9}, {-538, 408, 9.4, 6.0},
    // right-hand hairpin
    {-573, 408, 9.0, 6.0}, {-589, 389, 9.0, 6.0}, {-579, 368, 9.5, 6.0}, {-549, 359, 10.9, 5.9}, {-506, 346, 13.2, 5.4},
    // climb through the pine forest
    {-452, 308, 17.0, 5.0}, {-416, 244, 21.6, 4.8}, {-380, 178, 26.2, 4.7}, {-320, 134, 30.6, 4.7},
    {-250, 138, 34.6, 4.7}, {-186, 152, 38.2, 4.7}, {-134, 114, 41.8, 4.7}, {-112, 44, 45.2, 4.7},
    {-84, -34, 48.6, 4.7}, {-20, -88, 51.2, 4.8},
    // the pass and the last corner
    {50, -122, 52.8, 4.9}, {104, -182, 53.8, 5.0}, {142, -262, 54.2, 5.0}, {184, -346, 54.0, 5.1}, {236, -384, 53.4, 5.3},
};
constexpr std::size_t kControlCount = std::size(kControl);

// Distance from the start of the spline parametrisation to the start line.
constexpr double kStartOffset = 126.0;

struct Sector {
    double from;
    std::string_view name;
};
constexpr Sector kSectors[] = {
    {0, "SEA DESCENT"}, {420, "LIGHTHOUSE BEND"}, {770, "BREAKWATERS"}, {1115, "GALLERY"},
    {1300, "HAIRPIN"}, {1580, "PINE CLIMB"}, {2260, "THE PASS"}, {2880, "SEA DESCENT"},  // the grid belongs to the first sector
};

struct BarrierRange {
    double from, to;
    BarrierKind kind;
    double offset;
    bool drain;
};

// The verges are listed from the start line along the driving direction.
constexpr BarrierRange kLeftSide[] = {
    {0, 350, BarrierKind::StoneWall, 3.2, false},       {350, 690, BarrierKind::Guardrail, 7.0, false},
    {690, 1122, BarrierKind::Guardrail, 1.9, false},    {1122, 1278, BarrierKind::Gallery, 1.25, false},
    {1278, 1440, BarrierKind::ConcreteBlocks, 2.0, false}, {1440, 1562, BarrierKind::Guardrail, 9.0, false},
    {1562, 1960, BarrierKind::Rock, 3.1, true},         {1960, 2090, BarrierKind::StoneWall, 2.9, true},
    {2090, 2330, BarrierKind::Rock, 3.1, true},         {2330, 2600, BarrierKind::Guardrail, 3.4, false},
    {2600, 2790, BarrierKind::ConcreteBlocks, 5.0, false}, {2790, 9999, BarrierKind::StoneWall, 3.2, false},
};
constexpr BarrierRange kRightSide[] = {
    {0, 430, BarrierKind::Guardrail, 2.6, true},        {430, 700, BarrierKind::StoneWall, 2.8, true},
    {700, 1122, BarrierKind::Rock, 3.1, true},          {1122, 1278, BarrierKind::Gallery, 1.25, false},
    {1278, 1448, BarrierKind::Rock, 3.2, true},         {1448, 1590, BarrierKind::ConcreteBlocks, 2.6, false},
    {1590, 2280, BarrierKind::Guardrail, 1.9, false},   {2280, 2620, BarrierKind::StoneWall, 2.8, false},
    {2620, 2760, BarrierKind::ConcreteBlocks, 2.4, false}, {2760, 9999, BarrierKind::Guardrail, 2.6, true},
};

const BarrierRange& findRange(std::span<const BarrierRange> ranges, double s) {
    for (const BarrierRange& r : ranges)
        if (s < r.to) return r;
    return ranges.back();
}

// Smoothing of a periodic array with a triangular kernel: a moving average applied twice.
void smoothPeriodic(std::vector<double>& v, std::size_t radius) {
    const std::size_t n = v.size();
    std::vector<double> tmp(n);
    for (int pass = 0; pass < 2; ++pass) {
        double sum = 0;
        for (std::size_t k = 0; k <= 2 * radius; ++k) sum += v[(n + k - radius) % n];
        for (std::size_t i = 0; i < n; ++i) {
            tmp[i] = sum / double(2 * radius + 1);
            sum += v[(i + radius + 1) % n] - v[(i + n - radius) % n];
        }
        v.swap(tmp);
    }
}

// Integral of smoothstep(a, b, t) over t from 0 to x for a >= 0.
double smoothstepIntegral(double a, double b, double x) {
    if (x <= a) return 0;
    const double t = std::min((x - a) / (b - a), 1.0);
    return (b - a) * (t * t * t - t * t * t * t / 2) + std::max(0.0, x - b);
}

}  // namespace

Track::Track() {
    buildCenterline();
    buildSides();
    buildRacingLine();
    buildGates();
}

void Track::buildCenterline() {
    struct Dense {
        DVec3 p;
        double halfWidth;
    };
    constexpr std::size_t perSegment = 256;
    std::vector<Dense> dense;
    dense.reserve(kControlCount * perSegment + 1);
    for (std::size_t i = 0; i < kControlCount; ++i) {
        for (std::size_t k = 0; k < perSegment; ++k) {
            const double t = double(k) / double(perSegment), t2 = t * t, t3 = t2 * t;
            const double b[4] = {(1 - t) * (1 - t) * (1 - t) / 6, (3 * t3 - 6 * t2 + 4) / 6, (-3 * t3 + 3 * t2 + 3 * t + 1) / 6, t3 / 6};
            Dense d{};
            for (std::size_t j = 0; j < 4; ++j) {
                const ControlPoint& c = kControl[(i + j) % kControlCount];
                d.p += DVec3{c.x, c.height, c.z} * b[j];
                d.halfWidth += c.halfWidth * b[j];
            }
            dense.push_back(d);
        }
    }
    dense.push_back(dense.front());

    std::vector<double> arc(dense.size());
    for (std::size_t i = 1; i < dense.size(); ++i) arc[i] = arc[i - 1] + distance(dense[i].p, dense[i - 1].p);
    length_ = arc.back();

    const auto count = std::size_t(std::llround(length_));
    step_ = length_ / double(count);
    frames_.resize(count);
    for (std::size_t i = 0; i < count; ++i) {
        const double s = wrap(double(i) * step_ + kStartOffset, length_);
        const auto it = std::upper_bound(arc.begin(), arc.end(), s);
        const auto k = std::min(std::size_t(it - arc.begin()), dense.size() - 1);
        const double t = inverseLerp(arc[k - 1], arc[k], s);
        frames_[i].position = lerp(dense[k - 1].p, dense[k].p, t);
        frames_[i].halfWidth = lerp(dense[k - 1].halfWidth, dense[k].halfWidth, t);
    }

    // Gentle waves of the longitudinal profile liven up the suspension without breaking the closure.
    for (std::size_t i = 0; i < count; ++i) {
        const double a = 2 * kPi<double> * double(i) / double(count);
        frames_[i].position.y += 0.030 * std::sin(a * 71) + 0.018 * std::sin(a * 113 + 1.3);
    }

    std::vector<double> bank(count);
    for (std::size_t i = 0; i < count; ++i) {
        TrackFrame& f = frames_[i];
        const DVec3 prev = frames_[(i + count - 1) % count].position, next = frames_[(i + 1) % count].position;
        const DVec3 d1 = (next - prev) / (2 * step_);
        const DVec3 d2 = (next - f.position * 2.0 + prev) / (step_ * step_);
        const double plan = std::hypot(d1.x, d1.z);
        f.tangent = normalize(d1);
        f.right = normalize(cross(f.tangent, DVec3{0, 1, 0}));
        f.grade = d1.y / plan;
        f.curvature = (d1.x * d2.z - d1.z * d2.x) / (plan * plan * plan);
        bank[i] = std::clamp(f.curvature * 5.2, -radians(5.5), radians(5.5));
    }
    smoothPeriodic(bank, 14);
    std::vector<double> curvature(count);
    std::ranges::transform(frames_, curvature.begin(), &TrackFrame::curvature);
    smoothPeriodic(curvature, 2);

    double sharpest = 0;
    for (std::size_t i = 0; i < count; ++i) {
        TrackFrame& f = frames_[i];
        f.bank = bank[i];
        f.curvature = curvature[i];
        const DVec3 across = f.right * std::cos(f.bank) - DVec3{0, 1, 0} * std::sin(f.bank);
        f.up = normalize(cross(across, f.tangent));
        if (std::abs(f.curvature) > sharpest) {
            sharpest = std::abs(f.curvature);
            hairpinApex_ = double(i) * step_;
        }
    }
    hairpinEntry_ = hairpinApex_;
    while (std::abs(frame(hairpinEntry_).curvature) > 0.010) hairpinEntry_ -= 1.0;
}

void Track::buildSides() {
    const std::size_t n = frames_.size();
    const std::array<std::span<const BarrierRange>, 2> ranges{kLeftSide, kRightSide};
    for (std::size_t side = 0; side < 2; ++side) {
        SideArrays& a = sides_[side];
        a.barrier.resize(n);
        a.barrierOffset.resize(n);
        a.drain.resize(n);
        a.kerb.assign(n, 0.0);
        const double sign = sideSign(Side(side));
        for (std::size_t i = 0; i < n; ++i) {
            const BarrierRange& r = findRange(ranges[side], double(i) * step_);
            a.barrier[i] = r.kind;
            a.barrierOffset[i] = r.offset;
            a.drain[i] = r.drain ? 1.0 : 0.0;
            // A kerb lies inside a noticeable corner and outside on its exit.
            const double inner = frames_[i].curvature * sign;
            const double outer = -frames_[(i + n - 22) % n].curvature * sign;
            if (!insideGallery(double(i) * step_) && (inner > 0.0072 || outer > 0.0125)) a.kerb[i] = 1.0;
        }
        // Fill short gaps, then round the ends.
        for (int pass = 0; pass < 2; ++pass) {
            std::vector<double> grown(n);
            for (std::size_t i = 0; i < n; ++i)
                for (std::size_t k = 0; k <= 12; ++k) grown[i] = std::max(grown[i], a.kerb[(i + n + k - 6) % n]);
            a.kerb.swap(grown);
        }
        smoothPeriodic(a.kerb, 2);
        smoothPeriodic(a.drain, 3);
        smoothPeriodic(a.barrierOffset, 7);
        // Inside the gallery the wall stands exactly, without smoothed transitions.
        for (std::size_t i = 0; i < n; ++i)
            if (a.barrier[i] == BarrierKind::Gallery) a.barrierOffset[i] = std::min(a.barrierOffset[i], 1.6);
    }
}

void Track::buildRacingLine() {
    // Minimises the sum of squared second differences of a polyline limited by the road width.
    // Long arcs settle on a coarse grid, apexes are refined on a fine one.
    std::vector<double> offset;
    double ds = 0;
    std::size_t n = 0;
    for (const double spacing : {48.0, 24.0, 12.0, 6.0}) {
        const std::size_t coarse = n;
        n = std::size_t(length_ / spacing);
        ds = length_ / double(n);
        std::vector<TrackFrame> f(n);
        std::vector<double> current(n, 0.0);
        for (std::size_t i = 0; i < n; ++i) {
            f[i] = frame(double(i) * ds);
            if (coarse == 0) continue;
            const double u = double(i) * double(coarse) / double(n);
            const auto k = std::size_t(u);
            current[i] = lerp(offset[k], offset[(k + 1) % coarse], u - double(k));
        }
        offset = std::move(current);
        const auto point = [&](std::size_t i) { return f[i].position + f[i].right * offset[i]; };
        for (int iteration = 0; iteration < 400; ++iteration) {
            for (std::size_t i = 0; i < n; ++i) {
                const DVec3 a = point((i + n - 2) % n), b = point((i + n - 1) % n), c = point((i + 1) % n), d = point((i + 2) % n);
                const DVec3 target = ((b + c) * 4.0 - a - d) / 6.0;
                // On straights the line stays farther from the edge than at the apexes.
                const double limit = f[i].halfWidth - lerp(2.4, 1.35, smoothstep(0.002, 0.012, std::abs(f[i].curvature)));
                const double wanted = dot(target - f[i].position, f[i].right);
                offset[i] = std::clamp(lerp(offset[i], wanted, 0.8), -limit, limit);
            }
        }
    }
    const std::size_t count = frames_.size();
    racingLine_.resize(count);
    for (std::size_t i = 0; i < count; ++i) {
        const double u = double(i) * step_ / ds;
        const auto k = std::size_t(u) % n;
        const double t = u - std::floor(u);
        const double p0 = offset[(k + n - 1) % n], p1 = offset[k], p2 = offset[(k + 1) % n], p3 = offset[(k + 2) % n];
        racingLine_[i] = 0.5 * (2 * p1 + (p2 - p0) * t + (2 * p0 - 5 * p1 + 4 * p2 - p3) * t * t + (3 * p1 - p0 - 3 * p2 + p3) * t * t * t);
    }
    smoothPeriodic(racingLine_, 4);

    racingCurvature_.resize(count);
    const auto linePoint = [&](std::size_t i) {
        const TrackFrame& q = frames_[i % count];
        return DVec2{q.position.x + q.right.x * racingLine_[i % count], q.position.z + q.right.z * racingLine_[i % count]};
    };
    for (std::size_t i = 0; i < count; ++i) {
        const DVec2 a = linePoint(i + count - 6), b = linePoint(i), c = linePoint(i + 6);
        const double area2 = cross(b - a, c - b);
        racingCurvature_[i] = 2 * area2 / (kromka::length(b - a) * kromka::length(c - b) * kromka::length(c - a));
    }
    smoothPeriodic(racingCurvature_, 3);
}

void Track::buildGates() {
    gates_.reserve(kGateCount);
    for (std::size_t i = 0; i < kGateCount; ++i) {
        const double s = length_ * double(i) / double(kGateCount);
        const TrackFrame f = frame(s);
        gates_.push_back({s, f.position, normalize(DVec3{f.tangent.x, 0, f.tangent.z}), f.right,
                          f.halfWidth + sideProfile(Side::Left, s).barrierOffset + 0.4,
                          f.halfWidth + sideProfile(Side::Right, s).barrierOffset + 0.4});
    }
}

double Track::lerpSamples(const std::vector<double>& values, double s) const {
    const double u = wrap(s, length_) / step_;
    const auto i = std::size_t(u) % values.size();
    return lerp(values[i], values[(i + 1) % values.size()], u - std::floor(u));
}

TrackFrame Track::frame(double s) const {
    const double u = wrap(s, length_) / step_;
    const auto i = std::size_t(u) % frames_.size();
    const double t = u - std::floor(u);
    const TrackFrame &a = frames_[i], &b = frames_[(i + 1) % frames_.size()];
    return {lerp(a.position, b.position, t),        normalize(lerp(a.tangent, b.tangent, t)), normalize(lerp(a.right, b.right, t)),
            normalize(lerp(a.up, b.up, t)),         lerp(a.curvature, b.curvature, t),        lerp(a.grade, b.grade, t),
            lerp(a.bank, b.bank, t),                lerp(a.halfWidth, b.halfWidth, t)};
}

SideProfile Track::sideProfile(Side side, double s) const {
    const SideArrays& a = sideArrays(side);
    const auto i = std::size_t(wrap(s, length_) / step_) % frames_.size();
    return {a.barrier[i], lerpSamples(a.barrierOffset, s), lerpSamples(a.kerb, s), lerpSamples(a.drain, s)};
}

double Track::profileHeight(double s, double lateral) const {
    const TrackFrame f = frame(s);
    const double tanBank = std::tan(f.bank);
    // The 1.5 % crossfall from the axis to the edges gives way smoothly to the banking.
    const double crown = 0.015 * (1.0 - smoothstep(0.01, 0.04, std::abs(f.bank)));
    const auto roadHeight = [&](double d) { return -tanBank * d - crown * (std::sqrt(d * d + 0.25) - 0.5); };
    // Barely visible asphalt unevenness, shared by the visible and the physical surface.
    const double ripple = 0.006 * double(gradientNoise(float(s) * 0.15f, float(lateral) * 0.22f, 5));
    const double e = std::abs(lateral) - f.halfWidth;
    if (e <= 0) return roadHeight(lateral) + ripple;

    const Side side = lateral < 0 ? Side::Left : Side::Right;
    const double sign = sideSign(side);
    const SideProfile p = sideProfile(side, s);
    // Beyond the edge the banking turns smoothly into a verge slope of 5 % outwards.
    const double edgeSlope = -tanBank * sign - crown;
    double h = ripple + roadHeight(sign * f.halfWidth) + edgeSlope * e + (-0.05 - edgeSlope) * smoothstepIntegral(0.2, 2.2, e);
    h -= 0.025 * smoothstep(0.0, 0.12, e) * (1 - p.kerb);
    if (p.drain > 0) {
        const double t = (e - kDrainStart) / kDrainWidth;
        if (t > 0 && t < 1) h -= p.drain * kDrainDepth * std::min({t * 3.2, (1 - t) * 3.2, 1.0});
    }
    // The loose verge is uneven, right at the edge it is smooth.
    const float rough = gradientNoise(float(s) * 0.9f, float(lateral) * 1.1f, 7) + 0.5f * gradientNoise(float(s) * 2.3f, float(lateral) * 2.1f, 8);
    const bool concrete = p.drain > 0.5 && e > kDrainStart - 0.05 && e < kDrainStart + kDrainWidth + 0.05;
    if (!concrete) h += 0.014 * double(rough) * smoothstep(0.3, 1.2, e);
    return h;
}

DVec3 Track::surfacePoint(double s, double lateral) const {
    const TrackFrame f = frame(s);
    return f.position + f.right * lateral + DVec3{0, profileHeight(s, lateral), 0};
}

DVec3 Track::surfaceNormal(double s, double lateral) const {
    constexpr double e = 0.25;
    const DVec3 along = surfacePoint(s + e, lateral) - surfacePoint(s - e, lateral);
    const DVec3 across = surfacePoint(s, lateral + e) - surfacePoint(s, lateral - e);
    return normalize(cross(across, along));
}

Surface Track::surfaceAt(double s, double lateral) const {
    const double e = std::abs(lateral) - frame(s).halfWidth;
    if (e <= 0) return Surface::Asphalt;
    const SideProfile p = sideProfile(lateral < 0 ? Side::Left : Side::Right, s);
    if (p.barrier == BarrierKind::Gallery) return Surface::Concrete;
    if (p.kerb > 0.4 && e < kKerbWidth) return Surface::Kerb;
    if (e < kShoulderWidth) return Surface::Gravel;
    if (p.drain > 0.5 && e < kDrainStart + kDrainWidth) return Surface::Concrete;
    // Wide run-off areas are filled with gravel, the rest is overgrown with grass.
    return p.barrierOffset > 6.0 ? Surface::Gravel : Surface::Grass;
}

TrackCoord Track::project(const DVec3& p) const {
    std::size_t best = 0;
    double bestDistance = 1e30;
    for (std::size_t i = 0; i < frames_.size(); ++i) {
        const DVec3 d = p - frames_[i].position;
        // Height takes part with a small weight: it separates the levels of the switchbacks.
        const double dist = d.x * d.x + d.z * d.z + d.y * d.y * 0.5;
        if (dist < bestDistance) {
            bestDistance = dist;
            best = i;
        }
    }
    return project(p, double(best) * step_);
}

TrackCoord Track::project(const DVec3& p, double hintS) const {
    double s = hintS;
    for (int i = 0; i < 12; ++i) {
        const TrackFrame f = frame(s);
        const DVec3 d = p - f.position;
        const DVec2 dir = normalize(DVec2{f.tangent.x, f.tangent.z});
        const double along = d.x * dir.x + d.z * dir.y;
        const double lateral = d.x * f.right.x + d.z * f.right.z;
        // Inside a bend a step along the axis is longer than along the offset line.
        const double scale = std::clamp(1.0 - f.curvature * lateral, 0.35, 2.5);
        s += std::clamp(along / scale, -12.0, 12.0);
        if (std::abs(along) < 1e-4) break;
    }
    const TrackFrame f = frame(s);
    const DVec3 d = p - f.position;
    return {wrap(s, length_), d.x * f.right.x + d.z * f.right.z};
}

double Track::racingLine(double s) const { return lerpSamples(racingLine_, s); }
double Track::racingCurvature(double s) const { return lerpSamples(racingCurvature_, s); }


std::string_view Track::sectorName(double s) const {
    std::string_view name = kSectors[0].name;
    for (const Sector& sector : kSectors)
        if (s >= sector.from) name = sector.name;
    return name;
}

}  // namespace kromka
