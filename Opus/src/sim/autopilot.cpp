#include "sim/autopilot.hpp"

namespace kromka {

Autopilot::Autopilot(const Track& track, double pace) : track_(track) {
    const auto n = std::size_t(track.length() / 4.0);
    step_ = track.length() / double(n);
    speed_.resize(n);
    for (std::size_t i = 0; i < n; ++i) {
        const double curvature = std::abs(track.racingCurvature(double(i) * step_));
        speed_[i] = std::min(62.0, std::sqrt(pace * 9.6 / std::max(curvature, 1e-4)));
    }
    // Backward pass over the closed lap: brake in time for the next point.
    for (std::size_t k = 2 * n; k-- > 0;) {
        const double next = speed_[(k + 1) % n];
        speed_[k % n] = std::min(speed_[k % n], std::sqrt(next * next + 2 * pace * 7.6 * step_));
    }
}

double Autopilot::targetSpeed(double s) const {
    const double u = wrap(s, track_.length()) / step_;
    const auto i = std::size_t(u) % speed_.size();
    return lerp(speed_[i], speed_[(i + 1) % speed_.size()], u - std::floor(u));
}

Controls Autopilot::drive(const Vehicle& vehicle, double hintS) const {
    const VehicleState& state = vehicle.state();
    const double v = std::max(vehicle.forwardSpeed(), 0.0);
    const TrackCoord here = track_.project(state.position, hintS);

    // Pursuit of a point on the line ahead of the car.
    const double lookahead = 6.0 + 0.42 * v;
    const double aimS = here.s + lookahead;
    const DVec3 aim = track_.surfacePoint(aimS, track_.racingLine(aimS));
    const DVec3 local = rotateInverse(state.orientation, aim - state.position);
    const double angle = std::atan2(local.x, -local.z);
    // The curvature of the arc through the target becomes the wanted yaw rate, the same quantity the steering key requests.
    const double yawRate = v * 2 * std::sin(angle) / std::max(std::hypot(local.x, local.z), 1.0);

    Controls c;
    c.steer = std::clamp(yawRate / vehicle.maxYawRate(), -1.0, 1.0);
    const double error = targetSpeed(here.s + v * 0.12) - v;
    c.throttle = saturate(0.25 + error * 0.45);
    c.brake = saturate((-error - 0.6) * 0.35);
    if (c.brake > 0) c.throttle = 0;
    // The throttle is released when the rear axle slides strongly.
    c.throttle *= 1 - smoothstep(0.10, 0.28, std::abs(vehicle.slipAngle()));
    return c;
}

}  // namespace kromka
