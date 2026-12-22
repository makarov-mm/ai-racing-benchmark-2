// Race rules: countdown, checkpoint gates, laps, penalties and the reasons for not counting.
#pragma once

#include <optional>
#include <utility>
#include <vector>

#include "track/track.hpp"

namespace kromka {

enum class RacePhase : std::uint8_t { Countdown, Running, Finished };

// Where the first lap begins. The time trial has always counted the standing start; in a race the grid slots differ,
// so the first crossing of the line starts the lap and the total time runs from GO.
enum class LapOrigin : std::uint8_t { Go, Line };

enum class NoticeKind : std::uint8_t {
    None,
    MissedGate,    // the next gates were passed while the expected one was skipped
    LapRejected,   // the finish line was crossed without the full set of gates
    WrongWay,
    PenaltyReset,  // recovery to the track with a penalty
    LapFinished,
    NewRecord,
};

struct Notice {
    NoticeKind kind{NoticeKind::None};
    std::size_t gate{};   // gate number the message refers to
    double value{};       // lap time or the size of the penalty
    double timeLeft{};
};

struct LapResult {
    double time{};      // including the penalty
    double penalty{};
    bool record{};
};

struct RecordTable {
    std::optional<double> bestLap;
    std::optional<double> bestRace;
};

// Progress of one driver through the gates.
class RaceSession {
public:
    static constexpr std::size_t kLapCount = 2;
    static constexpr double kPenalty = 3.0;
    static constexpr double kLeadIn = 0.8;      // pause before the digit 3
    static constexpr double kCountdown = 3.0;

    explicit RaceSession(const Track& track, LapOrigin origin = LapOrigin::Go) : track_(&track), origin_(origin) { restart(); }

    void restart();
    // Motion of the car centre during one physics tick.
    void tick(const DVec3& from, const DVec3& to, double alongSpeed, double dt);
    void addPenalty();
    // The race is over for this driver without a finish.
    void retire();

    RacePhase phase() const { return phase_; }
    bool holdOnGrid() const { return phase_ == RacePhase::Countdown; }
    double countdownLeft() const { return countdown_; }        // until GO
    double sinceStart() const { return clock_; }
    std::size_t currentLap() const { return std::min(lapsDone(), kLapCount - 1); }  // zero based
    std::size_t lapsDone() const { return laps_.size(); }
    const std::vector<LapResult>& laps() const { return laps_; }
    double lapTime() const;     // current lap including the penalty
    double lapPenalty() const { return lapPenalty_; }
    double totalPenalty() const { return totalPenalty_; }
    double elapsed() const { return phase_ == RacePhase::Finished ? finishTime_ : clock_; }  // since GO, without penalties
    double totalTime() const;
    bool finished() const { return phase_ == RacePhase::Finished && !retired_; }
    bool retired() const { return retired_; }
    bool raceRecord() const { return raceRecord_; }
    std::optional<double> bestLapThisRace() const;

    std::size_t nextGate() const { return passed_ % Track::kGateCount; }
    std::size_t gatesPassed() const { return passed_; }
    bool gateMissed() const { return gateMissed_; }
    // The distance between the last counted gate and the next one bounds the safe recovery point.
    double lastGateS() const;
    // Metres driven from the start line. Only counted gates give credit, so a shortcut never moves a driver up.
    double progress(double s) const;
    static double raceDistance(const Track& track) { return double(kLapCount) * track.length(); }

    const Notice& notice() const { return notice_; }
    const RecordTable& records() const { return records_; }
    void setRecords(const RecordTable& records) { records_ = records; }
    bool takeRecordChanged() { return std::exchange(recordsChanged_, false); }

    enum class Crossing : std::uint8_t { None, Forward, Backward };
    struct CrossingResult {
        Crossing direction{Crossing::None};
        double fraction{};
    };
    static CrossingResult crossGate(const Gate& gate, const DVec3& from, const DVec3& to);

private:
    void passGate(double fraction, double dt);
    void show(NoticeKind kind, double seconds, std::size_t gate = 0, double value = 0);

    const Track* track_;
    LapOrigin origin_;
    RacePhase phase_{RacePhase::Countdown};
    double countdown_{}, clock_{}, lapStart_{}, finishTime_{};
    double lapPenalty_{}, totalPenalty_{};
    double wrongWayTimer_{};
    std::size_t passed_{};
    bool gateMissed_{}, raceRecord_{}, recordsChanged_{}, retired_{};
    std::vector<LapResult> laps_;
    Notice notice_;
    RecordTable records_;
};

}  // namespace kromka
