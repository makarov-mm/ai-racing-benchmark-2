// Autopilot for tests: drives the car with the same pedals and steering as the player.
#pragma once

#include <vector>

#include "sim/vehicle.hpp"

namespace kromka {

class Autopilot {
public:
    explicit Autopilot(const Track& track, double pace = 0.88);
    Controls drive(const Vehicle& vehicle, double hintS) const;
    double targetSpeed(double s) const;

private:
    const Track& track_;
    std::vector<double> speed_;  // speed profile that accounts for braking
    double step_{};
};

}  // namespace kromka
