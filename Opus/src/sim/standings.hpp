// Live order of all drivers, time gaps and the final classification.
#pragma once

#include <span>
#include <vector>

#include "sim/race.hpp"
#include "sim/vehicle_config.hpp"

namespace kromka {

struct ClassificationRow {
    enum class Status : std::uint8_t { Racing, Finished, Retired };
    std::size_t driver{};
    Status status{Status::Racing};
    std::size_t place{};      // by total time for finishers, by road order for the others
    std::size_t roadPlace{};  // order on the road or at the finish line
    std::optional<double> bestLap;
    double elapsed{};         // from GO to the finish, without penalties
    double penalty{};
    double total{};           // elapsed plus penalties
    double gap{};             // s behind the winner, finishers only
    std::size_t laps{};
};

class Standings {
public:
    static constexpr double kGraceTime = 30.0;  // s for the others after the player's finish
    static constexpr double kMark = 8.0;        // m between time marks for the gaps

    void restart(const Track& track, std::size_t drivers);
    // Called after the sessions of all drivers have advanced by the same tick.
    void tick(std::span<const RaceSession* const> sessions, std::span<const double> progress);

    std::span<const std::size_t> order() const { return order_; }        // from the first to the last on the road
    std::size_t positionOf(std::size_t driver) const;                    // 1 is the leader
    double progressOf(std::size_t driver) const { return drivers_[driver].progress; }
    // Seconds between two cars at the place of the one behind; negative when unknown.
    double gap(std::size_t ahead, std::size_t behind) const;

    std::vector<ClassificationRow> classify(std::span<const RaceSession* const> sessions) const;

private:
    struct Driver {
        double progress{};
        double finishTime{-1};
        bool retired{};
        std::vector<double> marks;  // race clock at every mark
    };
    static constexpr double kMarksFrom = -48.0;  // m, behind the last grid slot

    std::vector<Driver> drivers_;
    std::vector<std::size_t> order_;
    double clock_{};
};

}  // namespace kromka
