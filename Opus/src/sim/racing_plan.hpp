// What a driver knows about the circuit: a distance-indexed racing line with a speed for every point.
#pragma once

#include <vector>

#include "sim/driver_profile.hpp"
#include "sim/vehicle.hpp"

namespace kromka {

// Facts about the road that do not depend on the driver, sampled along the closed lap.
class RoadSurvey {
public:
    static constexpr double kSpacing = 2.0;       // m along the axis
    static constexpr double kLaneSpacing = 0.25;  // m across the road
    static constexpr double kLaneExtent = 6.5;

    struct Node {
        double curvature{}, grade{}, bank{};  // plus bank lowers the right edge
        double halfWidth{};                   // m, asphalt
        double line{};                        // m, lateral position of the ideal line
    };

    explicit RoadSurvey(const Track& track, const CollisionWorld& world);

    std::size_t size() const { return nodes_.size(); }
    double step() const { return step_; }
    double length() const { return length_; }
    const Node& node(std::size_t i) const { return nodes_[i % nodes_.size()]; }
    Node at(double s) const;
    // Deepest water in mm under a tyre track at this lateral position.
    double water(std::size_t node, double lateral) const;

private:
    double length_{}, step_{};
    std::vector<Node> nodes_;
    std::vector<float> water_;  // mm, one row of lanes per node
};

class RacingPlan {
public:
    // Limits of the car used for planning; measured with the headless tests and kept slightly on the safe side.
    static constexpr double kLateral = 10.3;   // m/s^2 on a flat dry road at the grip peak
    static constexpr double kBraking = 9.3;    // m/s^2
    static constexpr double kTraction = 6.4;   // m/s^2
    static constexpr double kPower = 205;      // W/kg at the wheels
    static constexpr double kDrag = 0.00036;   // 1/m, aerodynamic deceleration per v^2
    static constexpr double kTopSpeed = 70.0;  // m/s

    RacingPlan(const RoadSurvey& survey, const DriverProfile& profile, const VehicleConfig& car);

    double offset(double s) const { return interpolate(&Node::offset, s); }
    double curvature(double s) const { return interpolate(&Node::curvature, s); }
    double speed(double s) const { return interpolate(&Node::speed, s); }
    // Wanted deceleration along the plan, m/s^2, negative while accelerating.
    double deceleration(double s, double v) const;

    // Highest speed on a line of the given curvature that this driver trusts here.
    double cornerSpeed(double s, double curvature, double lateral) const;
    double brakingLimit(double s, double v, double curvature) const;

    const RoadSurvey& survey() const { return *survey_; }

private:
    struct Node {
        double offset{}, curvature{}, speed{};
    };
    double interpolate(double Node::*member, double s) const;
    void shapeLine(const VehicleConfig& car);
    void shapeSpeed();

    const RoadSurvey* survey_;
    DriverProfile profile_;
    std::vector<Node> nodes_;
};

}  // namespace kromka
