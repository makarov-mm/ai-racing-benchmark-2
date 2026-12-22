#include "world/car_shape.hpp"

namespace kromka {

// The blend is infinitely differentiable, so highlights run over the edge without a break.
double softMax(double a, double b, double k) {
    const double hi = std::max(a, b), gap = std::abs(a - b) / k;
    return gap > 36 ? hi : hi + k * std::log1p(std::exp(-gap));
}

namespace {

double softMin(double a, double b, double k) { return -softMax(-a, -b, k); }
double sigmoid(double v) { return v > 36 ? 1 : v < -36 ? 0 : 1 / (1 + std::exp(-v)); }
double bell(double v) { return std::exp(-v * v); }
double cube(double v) { return v * v * v; }
double positive(double v) { return std::max(v, 0.0); }
// Smooth window from a to b with transition width soft.
double window(double v, double a, double b, double soft) { return sigmoid((v - a) / soft) * sigmoid((b - v) / soft); }
double ease(double a, double b, double v) {
    const double t = saturate((v - a) / (b - a));
    return t * t * t * (t * (t * 6 - 15) + 10);
}

}  // namespace

DesignCurve::DesignCurve(std::initializer_list<DVec2> stations) : knots_(stations), second_(stations.size()) {
    const std::size_t n = knots_.size();
    std::vector<double> u(n);
    for (std::size_t i = 1; i + 1 < n; ++i) {
        const double h0 = knots_[i].x - knots_[i - 1].x, h1 = knots_[i + 1].x - knots_[i].x;
        const double ratio = h0 / (h0 + h1), p = ratio * second_[i - 1] + 2;
        second_[i] = (ratio - 1) / p;
        const double bend = (knots_[i + 1].y - knots_[i].y) / h1 - (knots_[i].y - knots_[i - 1].y) / h0;
        u[i] = (6 * bend / (h0 + h1) - ratio * u[i - 1]) / p;
    }
    second_[n - 1] = 0;
    for (std::size_t i = n - 1; i-- > 0;) second_[i] = second_[i] * second_[i + 1] + u[i];
}

double DesignCurve::operator()(double x) const {
    std::size_t i = 1;
    while (i + 1 < knots_.size() && x > knots_[i].x) ++i;
    const DVec2 a = knots_[i - 1], b = knots_[i];
    const double h = b.x - a.x;
    if (x < knots_.front().x || x > knots_.back().x) {
        // Beyond the outer stations the line continues along its tangent.
        const bool before = x < knots_.front().x;
        const double slope = (b.y - a.y) / h + (before ? -(2 * second_[i - 1] + second_[i]) : second_[i - 1] + 2 * second_[i]) * h / 6;
        return (before ? a.y + slope * (x - a.x) : b.y + slope * (x - b.x));
    }
    const double p = (b.x - x) / h, q = 1 - p;
    return p * a.y + q * b.y + ((cube(p) - p) * second_[i - 1] + (cube(q) - q) * second_[i]) * h * h / 6;
}

Outline::Outline(std::vector<DVec2> points, double rounding, bool smooth) : points_(std::move(points)), rounding_(rounding) {
    if (!smooth) return;
    // Smooth closed curve through the same points; breaks sharper than 38 degrees remain corners.
    constexpr int steps = 7;
    const std::size_t n = points_.size();
    const auto at = [&](std::size_t i) { return points_[i % n]; };
    const auto tangent = [&](std::size_t i, DVec2 own) {
        const DVec2 before = at(i) - at(i + n - 1), after = at(i + 1) - at(i);
        const double l1 = length(before), l2 = length(after);
        if (dot(before, after) < std::cos(radians(38.0)) * l1 * l2) return own;
        return (before * (l2 / l1) + after * (l1 / l2)) * (1 / (l1 + l2));
    };
    std::vector<DVec2> dense;
    for (std::size_t i = 0; i < n; ++i) {
        const DVec2 a = at(i), b = at(i + 1), chord = b - a;
        const double l = length(chord);
        const DVec2 from = tangent(i, chord * (1 / l)) * l, to = tangent(i + 1, chord * (1 / l)) * l;
        for (int k = 0; k < steps; ++k) {
            const double t = double(k) / steps, t2 = t * t, t3 = t2 * t;
            dense.push_back(a * (2 * t3 - 3 * t2 + 1) + from * (t3 - 2 * t2 + t) + b * (3 * t2 - 2 * t3) + to * (t3 - t2));
        }
    }
    points_ = std::move(dense);
}

double Outline::distance(DVec2 p) const {
    double best = 1e18;
    bool inside = false;
    for (std::size_t i = 0, j = points_.size() - 1; i < points_.size(); j = i++) {
        const DVec2 a = points_[j], b = points_[i], ab = b - a, ap = p - a;
        const double t = saturate(dot(ap, ab) / std::max(dot(ab, ab), 1e-18));
        const DVec2 d = ap - ab * t;
        best = std::min(best, dot(d, d));
        if ((a.y > p.y) != (b.y > p.y) && p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x) inside = !inside;
    }
    return (inside ? -std::sqrt(best) : std::sqrt(best)) - rounding_;
}

Outline Outline::circle(DVec2 center, double radius) {
    std::vector<DVec2> points;
    constexpr int count = 40;
    for (int i = 0; i < count; ++i) {
        const double a = 2 * kPi<double> * i / count;
        points.push_back({center.x + radius * std::cos(a), center.y + radius * std::sin(a)});
    }
    return Outline(std::move(points));
}

Feature topView(Outline outline, double minHeight) {
    return [outline = std::move(outline), minHeight](const DVec3& p) { return std::max(outline.distance({std::abs(p.x), p.z}), minHeight - p.y); };
}
Feature sideView(Outline outline, double minAcross) {
    return [outline = std::move(outline), minAcross](const DVec3& p) { return std::max(outline.distance({p.z, p.y}), minAcross - std::abs(p.x)); };
}
Feature frontView(Outline outline, double maxZ) {
    return [outline = std::move(outline), maxZ](const DVec3& p) { return std::max(outline.distance({std::abs(p.x), p.y}), p.z - maxZ); };
}
Feature rearView(Outline outline, double minZ) {
    return [outline = std::move(outline), minZ](const DVec3& p) { return std::max(outline.distance({std::abs(p.x), p.y}), minZ - p.z); };
}
Feature unionOf(std::vector<Feature> parts) {
    return [parts = std::move(parts)](const DVec3& p) {
        double best = 1e9;
        for (const Feature& f : parts) best = std::min(best, f(p));
        return best;
    };
}

// ---------------------------------------------------------------- sections

double CarShape::deckHeight(double x, double z) const {
    const double t = x / d_.halfWidth(z);
    const double top = d_.deck(z) + d_.ducktail * ease(d_.ducktailFrom, d_.ducktailTo, z);
    double h = lerp(top, d_.shoulder(z) + 0.012, t * t * std::sqrt(std::max(t, 0.0)));
    h += d_.frontCrest(z) * ease(d_.frontCrestFrom, d_.frontCrestFrom + 0.3, z) * bell((x - d_.frontCrestX) / d_.frontCrestWidth) * sigmoid((0.25 - z) / 0.08);
    h += d_.rearCrest(z) * bell((x - d_.rearCrestX) / d_.rearCrestWidth) * sigmoid((z - d_.rearCrestFrom) / 0.08);
    // Bonnet pressing: two creases converge towards the nose.
    if (d_.ridge != 0) {
        const double ridge = lerp(d_.ridgeNose, d_.ridgeScreen, saturate((z - d_.ridgeStart) / d_.ridgeLength));
        h += d_.ridge * sigmoid((ridge - x) / 0.011) * window(z, d_.ridgeReach.from, d_.ridgeReach.to, d_.ridgeReach.soft);
    }
    return h;
}

double CarShape::sideWidth(double y, double z) const {
    const double middle = d_.shoulder(z) - d_.waist;
    double w = d_.halfWidth(z);
    w -= d_.tumbleLow * cube(positive(middle - y)) + d_.tumbleHigh * cube(positive(y - middle));
    // Concave lower door and a sharp undercut below the shoulder line.
    w -= d_.hollow * bell((y - d_.hollowHeight) / d_.hollowWidth) * window(z, d_.hollowReach.from, d_.hollowReach.to, d_.hollowReach.soft);
    const double under = d_.crease(z) - y;
    w -= d_.creaseDepth * window(z, d_.creaseReach.from, d_.creaseReach.to, d_.creaseReach.soft) * sigmoid(under / 0.0050) * std::exp(-positive(under) / 0.105);
    // Arch flanges.
    const double front = std::hypot(z - d_.frontAxle, y - d_.axleHeight), rear = std::hypot(z - d_.rearAxle, y - d_.axleHeight);
    w += d_.flange * bell((front - d_.archRadius - 0.012) / 0.050) + d_.flange * bell((rear - d_.archRadius - 0.012) / 0.050);
    // The sill protrudes as a step.
    w += d_.sill * sigmoid((d_.sillTop - y) / 0.0040) * window(z, d_.sillReach.from, d_.sillReach.to, d_.sillReach.soft);
    return w;
}

double CarShape::lowerBody(double x, double y, double z) const {
    const double shell = softMax(x - sideWidth(y, z), y - deckHeight(x, z), d_.shoulderRadius(z));
    return softMax(shell, d_.bottom(z) - y, 0.009);
}

double CarShape::cabin(double x, double y, double z) const {
    // The windscreen wraps around the cabin and the rear glass is slightly concave in plan: outer points see a shifted roof profile.
    const double front = 1 - ease(d_.screenWrapReach.x, d_.screenWrapReach.y, z), rear = ease(d_.rearWrapReach.x, d_.rearWrapReach.y, z);
    const double top = d_.roof(z + x * x * (d_.rearWrap * rear - d_.screenWrap * front)) - d_.roofCrown * x * x;
    const double rise = std::max(y - d_.leanFrom, -0.10);  // below the waistline the cabin hides inside the body
    const double side = d_.cabinWidth(z) - d_.lean * rise - d_.leanCurve * rise * std::abs(rise);
    return softMax(softMax(y - top, x - side, d_.roofEdge), d_.cabinFloor - y, 0.01);
}

CarShape::Faces CarShape::faces(const DVec3& p) const {
    const double x = std::abs(p.x);
    const double body = softMin(lowerBody(x, p.y, p.z), cabin(x, p.y, p.z), d_.belt(p.z));
    const double nose = d_.noseProfile(std::clamp(p.y, 0.0, 0.95)) + d_.noseRound * std::pow(x / 0.93, d_.nosePower);
    const double tail = d_.tailProfile(std::clamp(p.y, 0.0, d_.profileTop)) - d_.tailRound * std::pow(x / 0.93, d_.tailPower);
    return {body, nose - p.z, p.z - tail};
}

double CarShape::field(const DVec3& p) const {
    const Faces f = faces(p);
    return softMax(softMax(f.body, f.nose, d_.noseFillet), f.tail, d_.tailFillet);
}

double CarShape::noseEdge(const DVec3& p) const {
    const Faces f = faces(p);
    return (f.nose - f.body) / d_.noseFillet;
}

double CarShape::tailEdge(const DVec3& p) const {
    const Faces f = faces(p);
    return (f.tail - f.body) / d_.tailFillet;
}

DVec3 CarShape::normal(const DVec3& p) const {
    constexpr double h = 0.0012;
    const DVec3 g{field({p.x + h, p.y, p.z}) - field({p.x - h, p.y, p.z}), field({p.x, p.y + h, p.z}) - field({p.x, p.y - h, p.z}), field({p.x, p.y, p.z + h}) - field({p.x, p.y, p.z - h})};
    return normalize(g);
}

DVec3 CarShape::surface(DVec2 uv) const {
    // The middle of the car unrolls with rays across the axis, the ends with a fan from the outermost points.
    const double from = d_.fanFrom, to = d_.fanTo;
    const double v = std::clamp(uv.y, 0.0, kAlong);
    double z = lerp(from, to, saturate(v - 1)), tilt = 0;
    if (v < 1) tilt = (1 - v) * kPi<double> / 2;
    if (v > 2) tilt = -(v - 2) * kPi<double> / 2;
    const DVec3 origin{0, d_.axisHeight(z), z};
    const DVec3 dir{std::cos(uv.x) * std::cos(tilt), std::sin(uv.x) * std::cos(tilt), -std::sin(tilt)};
    double lo = 0.02, hi = 0.05;
    while (hi < 1.9 && field(origin + dir * hi) < 0) {
        lo = hi;
        hi += 0.05;
    }
    double fLo = field(origin + dir * lo), fHi = field(origin + dir * hi);
    double r = hi;
    for (int i = 0; i < 24; ++i) {
        // Illinois method: converges almost like the secant method but never loses the bracket.
        r = (lo * fHi - hi * fLo) / (fHi - fLo);
        const double f = field(origin + dir * r);
        if (std::abs(f) < 1e-9) break;
        if ((f < 0) == (fLo < 0)) {
            lo = r;
            fLo = f;
            fHi *= 0.5;
        } else {
            hi = r;
            fHi = f;
            fLo *= 0.5;
        }
    }
    return origin + dir * r;
}

double CarShape::hit(const DVec3& origin, const DVec3& direction, double reach) const {
    double previous = 0;
    for (double t = 0; t <= reach; t += 0.008) {
        if (field(origin + direction * t) > 0) {
            previous = t;
            continue;
        }
        double lo = previous, hi = t;
        for (int i = 0; i < 30; ++i) {
            const double middle = (lo + hi) / 2;
            (field(origin + direction * middle) > 0 ? lo : hi) = middle;
        }
        return hi;
    }
    return -1;
}

double CarShape::occlusion(const DVec3& p, const DVec3& n) const {
    double hidden = 0, weight = 0.62;
    for (const double d : {0.025, 0.07, 0.18}) {
        hidden += weight * saturate((d - field(p + n * d)) / d);
        weight *= 0.72;
    }
    return saturate(1 - hidden);
}

double CarShape::arch(const DVec3& p) const {
    const double axle = p.z < 0 ? d_.frontAxle : d_.rearAxle;
    return std::max(std::hypot(p.z - axle, p.y - d_.axleHeight) - d_.archRadius, 0.44 - std::abs(p.x));
}

}  // namespace kromka
