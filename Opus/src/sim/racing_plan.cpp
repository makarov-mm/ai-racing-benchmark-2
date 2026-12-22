#include "sim/racing_plan.hpp"

#include <algorithm>

namespace kromka {

RoadSurvey::RoadSurvey(const Track& track, const CollisionWorld& world) : length_(track.length()) {
    const auto count = std::size_t(length_ / kSpacing);
    step_ = length_ / double(count);
    nodes_.resize(count);
    constexpr auto lanes = std::size_t(2 * kLaneExtent / kLaneSpacing) + 1;
    water_.assign(count * lanes, 0.0f);
    for (std::size_t i = 0; i < count; ++i) {
        const double s = double(i) * step_;
        const TrackFrame f = track.frame(s);
        nodes_[i] = {f.curvature, f.grade, f.bank, f.halfWidth, track.racingLine(s)};
        for (std::size_t lane = 0; lane < lanes; ++lane) {
            const double lateral = double(lane) * kLaneSpacing - kLaneExtent;
            double depth = 0;
            for (const double along : {-0.35, 0.0, 0.35})
                for (const double across : {-0.08, 0.08}) depth = std::max(depth, world.waterAt(s + along * step_, lateral + across).depth);
            water_[i * lanes + lane] = float(depth * 1000);
        }
    }
}

RoadSurvey::Node RoadSurvey::at(double s) const {
    const double u = wrap(s, length_) / step_;
    const auto i = std::size_t(u) % nodes_.size();
    const double t = u - std::floor(u);
    const Node &a = nodes_[i], &b = nodes_[(i + 1) % nodes_.size()];
    return {lerp(a.curvature, b.curvature, t), lerp(a.grade, b.grade, t), lerp(a.bank, b.bank, t), lerp(a.halfWidth, b.halfWidth, t), lerp(a.line, b.line, t)};
}

double RoadSurvey::water(std::size_t node, double lateral) const {
    constexpr auto lanes = std::size_t(2 * kLaneExtent / kLaneSpacing) + 1;
    const double u = std::clamp((lateral + kLaneExtent) / kLaneSpacing, 0.0, double(lanes - 1));
    return double(water_[(node % nodes_.size()) * lanes + std::size_t(u + 0.5)]);
}

RacingPlan::RacingPlan(const RoadSurvey& survey, const DriverProfile& profile, const VehicleConfig& car) : survey_(&survey), profile_(profile), nodes_(survey.size()) {
    shapeLine(car);
    shapeSpeed();
}

double RacingPlan::interpolate(double Node::*member, double s) const {
    const double u = wrap(s, survey_->length()) / survey_->step();
    const auto i = std::size_t(u) % nodes_.size();
    return lerp(nodes_[i].*member, nodes_[(i + 1) % nodes_.size()].*member, u - std::floor(u));
}

// Takes the ideal line, keeps the driver's margin to the edge and steers around water that is too deep for this driver.
void RacingPlan::shapeLine(const VehicleConfig& car) {
    const std::size_t n = nodes_.size();
    const double track = 0.5 * (car.front.halfTrack + car.rear.halfTrack), body = car.hull.halfWidth;
    std::vector<double> shift(n, 0.0);
    for (std::size_t i = 0; i < n; ++i) {
        const RoadSurvey::Node& road = survey_->node(i);
        const double limit = road.halfWidth - body - 0.25;
        nodes_[i].offset = std::clamp(road.line * profile_.lineShare, -limit, limit);
        const auto depthAt = [&](double lateral) { return std::max(survey_->water(i, lateral - track), survey_->water(i, lateral + track)); };
        const double here = depthAt(nodes_[i].offset);
        if (here <= profile_.puddleDepth) continue;
        // Nearest lateral position with shallow water; a longer detour must save more depth.
        double best = here, chosen = 0;
        for (double d = 0.25; d <= 5.0; d += 0.25)
            for (const double side : {-1.0, 1.0}) {
                const double lateral = nodes_[i].offset + side * d;
                if (std::abs(lateral) > limit) continue;
                const double cost = std::max(depthAt(lateral), 0.6 * profile_.puddleDepth) + 0.55 * d;
                if (cost < best) best = cost, chosen = side * d;
            }
        shift[i] = chosen;
    }
    // Spread the detours over the approach and the exit: widest demand within the window, then two smoothing passes.
    std::vector<double> wide(n);
    for (std::size_t i = 0; i < n; ++i) {
        double strongest = 0;
        for (std::size_t k = 0; k <= 16; ++k) {
            const double v = shift[(i + n + k - 8) % n];
            if (std::abs(v) > std::abs(strongest)) strongest = v;
        }
        wide[i] = strongest;
    }
    constexpr std::size_t radius = 14;
    for (int pass = 0; pass < 2; ++pass) {
        std::vector<double> smooth(n);
        for (std::size_t i = 0; i < n; ++i) {
            double sum = 0;
            for (std::size_t k = 0; k <= 2 * radius; ++k) sum += wide[(i + n + k - radius) % n];
            smooth[i] = sum / double(2 * radius + 1);
        }
        wide.swap(smooth);
    }
    for (std::size_t i = 0; i < n; ++i) {
        const double limit = survey_->node(i).halfWidth - body - 0.25;
        nodes_[i].offset = std::clamp(nodes_[i].offset + wide[i], -limit, limit);
    }
    // Curvature of the shaped line: axis curvature at this offset plus the bending of the offset itself.
    const double h = 3 * survey_->step();
    std::vector<double> curvature(n);
    for (std::size_t i = 0; i < n; ++i) {
        const double a = nodes_[(i + n - 3) % n].offset, b = nodes_[i].offset, c = nodes_[(i + 3) % n].offset;
        const double axis = survey_->node(i).curvature;
        curvature[i] = axis / std::max(1 - axis * b, 0.3) + (c - 2 * b + a) / (h * h);
    }
    for (std::size_t i = 0; i < n; ++i) {
        double sum = 0;
        for (std::size_t k = 0; k < 5; ++k) sum += curvature[(i + n + k - 2) % n];
        nodes_[i].curvature = sum / 5;
    }
}

double RacingPlan::cornerSpeed(double s, double curvature, double lateral) const {
    const RoadSurvey::Node road = survey_->at(s);
    // Both wheel tracks share the load, so water on one side costs half as much as a pool across the car.
    const auto node = std::size_t(wrap(s, survey_->length()) / survey_->step());
    const double left = survey_->water(node, lateral - 0.8) / 1000, right = survey_->water(node, lateral + 0.8) / 1000;
    const double k = std::max(std::abs(curvature), 1e-5);
    const double inside = std::tan(road.bank) * (curvature > 0 ? 1 : -1);  // banking towards the inside helps
    double v = kTopSpeed;
    // Grip on water depends on the speed itself: two rounds settle the estimate.
    for (int i = 0; i < 2; ++i) v = std::min(std::sqrt(std::max(kLateral * 0.5 * (Vehicle::waterGrip(left, v) + Vehicle::waterGrip(right, v)) + kGravity * inside, 1.5) / k), kTopSpeed);
    return v * profile_.cornerSpeed;
}

double RacingPlan::brakingLimit(double s, double v, double curvature) const {
    const RoadSurvey::Node road = survey_->at(s);
    const double lateral = std::min(v * v * std::abs(curvature) / kLateral, 0.96);
    return profile_.brakeUse * kBraking * std::sqrt(1 - lateral * lateral) + kDrag * v * v + kGravity * road.grade;
}

void RacingPlan::shapeSpeed() {
    const std::size_t n = nodes_.size();
    const double ds = survey_->step();
    const auto gripAt = [&](std::size_t i, double v) {
        return 0.5 * (Vehicle::waterGrip(survey_->water(i, nodes_[i].offset - 0.8) / 1000, v) + Vehicle::waterGrip(survey_->water(i, nodes_[i].offset + 0.8) / 1000, v));
    };
    for (std::size_t i = 0; i < n; ++i) nodes_[i].speed = cornerSpeed(double(i) * ds, nodes_[i].curvature, nodes_[i].offset);
    // Braking constraints run backwards around the closed lap, acceleration limits forwards; two rounds close the loop.
    for (std::size_t k = 2 * n; k-- > 0;) {
        const std::size_t i = k % n;
        const double next = nodes_[(i + 1) % n].speed;
        nodes_[i].speed = std::min(nodes_[i].speed, std::sqrt(next * next + 2 * ds * std::max(brakingLimit(double(i) * ds, next, nodes_[i].curvature) * gripAt(i, next), 0.5)));
    }
    for (std::size_t k = 0; k < 2 * n; ++k) {
        const std::size_t i = k % n;
        const double v = nodes_[i].speed;
        const double push = std::min(kTraction, kPower / std::max(v, 5.0)) - kDrag * v * v - kGravity * survey_->node(i).grade;
        const std::size_t j = (i + 1) % n;
        nodes_[j].speed = std::min(nodes_[j].speed, std::sqrt(std::max(v * v + 2 * ds * push, 25.0)));
    }
}

double RacingPlan::deceleration(double s, double v) const {
    const double h = 4.0;
    const double a = speed(s), b = speed(s + h);
    return std::max(v, 1.0) / std::max(a, 1.0) * (a * a - b * b) / (2 * h);
}

}  // namespace kromka
