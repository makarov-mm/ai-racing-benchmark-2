// Computer driver. It sees the road plan and the other cars and answers with steering, throttle and brakes only.
#pragma once

#include <array>
#include <span>

#include "sim/racing_plan.hpp"

namespace kromka {

// One car as the others see it, in road coordinates.
struct CarView {
    double s{}, lateral{};
    double along{}, across{};          // velocity along the road and to the right, m/s
    double halfLength{}, halfWidth{};  // extents along and across the road at the current heading
    bool present{};
};

class AiDriver {
public:
    static constexpr std::size_t kMaxCars = 4;

    enum class Mode : std::uint8_t { Line, Follow, Pass, Reverse, Rejoin, Cooldown };

    struct Decision {
        Controls controls;
        bool requestReset{};  // recovery by driving has failed
    };
    struct Situation {
        std::size_t self{};
        std::span<const CarView> cars;
        double sinceStart{};   // s, negative during the countdown
        bool finished{};       // this driver has completed the race
        bool gateMissed{};
        int lap{};
    };

    AiDriver(const Track& track, const RoadSurvey& survey, const DriverProfile& profile, const VehicleConfig& car, std::uint32_t seed);

    void restart(double gridS, double gridLateral);
    void reseed(std::uint32_t seed) { seed_ = seed; }  // other small errors in the next race
    // The car was placed on the road again: forget the intentions.
    void afterReset();
    Decision drive(const Vehicle& self, const Situation& situation);

    const DriverProfile& profile() const { return profile_; }
    const RacingPlan& plan() const { return plan_; }
    Mode mode() const { return mode_; }

    // Current intentions for diagnostics.
    struct Trace {
        Mode mode{};
        std::size_t target{};
        double lane{}, blend{}, low{}, high{}, speed{}, path{};
    };
    Trace trace() const { return {mode_, target_, lane_, blend_, low_, high_, wantedSpeed_, wantedLateral_}; }

private:
    struct Rival {
        std::size_t index{};
        double ahead{};    // m along the road between the centres
        double lateral{}, along{}, across{};
        double halfLength{}, halfWidth{};
        double gap(double myHalfLength) const { return std::abs(ahead) - halfLength - myHalfLength; }
    };
    struct Self {
        double s{}, lateral{}, v{}, slope{};  // slope is lateral motion per metre of road
        double halfLength{}, halfWidth{};
        double headingError{};
        double curvature{};  // of the path that the car follows right now, 1/m
    };

    void observe(std::span<const CarView> cars);
    std::size_t rivals(const Self& me, std::size_t self, std::span<const CarView> cars, std::array<Rival, kMaxCars>& out) const;
    void judgePace(const Self& me, std::span<const Rival> rivals);
    double advantage(const Self& me, const Rival& target) const;
    void decide(const Self& me, std::span<const Rival> rivals, double sinceStart);
    double scorePass(const Self& me, const Rival& target, std::span<const Rival> rivals, double side, double& lane) const;
    void updateLane(const Self& me, std::span<const Rival> rivals);
    double wander(double s) const;
    double pathLateral(double s) const;
    double pathCurvature(double s) const;
    double targetSpeed(const Self& me, std::span<const Rival> rivals);
    double steering(const Vehicle& car, const Self& me);
    Decision recover(const Vehicle& car, const Self& me, std::span<const Rival> rivals);
    void updateMistakes(const Self& me, int lap);

    const Track* track_;
    DriverProfile profile_;
    RacingPlan plan_;
    std::uint32_t seed_;

    std::array<std::array<CarView, kMaxCars>, 64> history_{};
    std::uint64_t ticks_{};
    double lastS_{};                // distance along the axis without wrapping at the line
    double sinceDecision_{};

    Mode mode_{Mode::Line};
    std::size_t target_{kMaxCars};  // car that is being passed or followed
    double lane_{}, laneGoal_{};    // absolute lateral position used instead of the line
    double blend_{}, blendGoal_{};  // 0 follows the line, 1 the lane
    double blendSpeed_{};           // 1/s
    double low_{}, high_{};         // lateral limits from the road and the cars alongside
    double side_{};                 // of the car being passed: -1 left, 1 right
    double doubt_{};                // s during which the pass has looked impossible
    double abandoned_{};            // s before another pass is tried
    double hereS_{}, hereV_{};      // own place and speed, for limits that apply only nearby
    std::array<double, kMaxCars> pace_{};  // corner speed of the others compared with the own plan
    bool launching_{};
    double launchEnd_{};
    double wantedSpeed_{}, wantedLateral_{};
    double saturation_{};           // how long the steering has been at its limit, 0..1

    double lateBraking_{}, wideLine_{};  // current mistake
    double mistakeFrom_{}, mistakeTo_{};
    int lastCorner_{-1};

    double stuckTime_{}, reverseTime_{}, troubleTime_{}, launchDelay_{};
    double reverseFrom_{};
    int attempts_{};
};

}  // namespace kromka
