#include "sim/race.hpp"

namespace kromka {

void RaceSession::restart() {
    phase_ = RacePhase::Countdown;
    countdown_ = kLeadIn + kCountdown;
    clock_ = lapStart_ = finishTime_ = lapPenalty_ = totalPenalty_ = wrongWayTimer_ = 0;
    passed_ = 0;
    gateMissed_ = raceRecord_ = retired_ = false;
    laps_.clear();
    notice_ = {};
}

void RaceSession::show(NoticeKind kind, double seconds, std::size_t gate, double value) { notice_ = {kind, gate, value, seconds}; }

double RaceSession::lapTime() const {
    if (phase_ == RacePhase::Countdown) return 0;
    if (phase_ == RacePhase::Finished) return laps_.empty() ? 0 : laps_.back().time;
    if (origin_ == LapOrigin::Line && passed_ == 0) return lapPenalty_;
    return clock_ - lapStart_ + lapPenalty_;
}

double RaceSession::totalTime() const { return elapsed() + totalPenalty_; }

double RaceSession::progress(double s) const {
    const double length = track_->length(), spacing = length / double(Track::kGateCount);
    if (passed_ == 0) return std::min(wrapDelta(s, 0.0, length), 0.0);
    return double(passed_ - 1) * spacing + std::clamp(wrapDelta(s, lastGateS(), length), -spacing, spacing);
}

void RaceSession::retire() {
    if (phase_ == RacePhase::Finished) return;
    phase_ = RacePhase::Finished;
    finishTime_ = clock_;
    retired_ = true;
    notice_ = {};
}

std::optional<double> RaceSession::bestLapThisRace() const {
    if (laps_.empty()) return std::nullopt;
    return std::ranges::min(laps_, {}, &LapResult::time).time;
}

double RaceSession::lastGateS() const {
    if (passed_ == 0) return Track::kGridS;
    return track_->gates()[(passed_ - 1) % Track::kGateCount].s;
}

RaceSession::CrossingResult RaceSession::crossGate(const Gate& gate, const DVec3& from, const DVec3& to) {
    const double before = dot(from - gate.center, gate.forward), after = dot(to - gate.center, gate.forward);
    if ((before < 0) == (after < 0)) return {};
    const double fraction = before / (before - after);
    const DVec3 p = lerp(from, to, fraction) - gate.center;
    const double lateral = dot(p, gate.right);
    // The height test prevents counting the neighbouring level of the switchbacks.
    if (lateral < -gate.left || lateral > gate.rightExtent || p.y < -2.0 || p.y > 5.0) return {};
    return {after > before ? Crossing::Forward : Crossing::Backward, fraction};
}

void RaceSession::tick(const DVec3& from, const DVec3& to, double alongSpeed, double dt) {
    if (notice_.timeLeft > 0) {
        notice_.timeLeft -= dt;
        if (notice_.timeLeft <= 0) notice_ = {};
    }
    if (phase_ == RacePhase::Countdown) {
        countdown_ -= dt;
        if (countdown_ > 1e-9) return;
        countdown_ = 0;
        phase_ = RacePhase::Running;
        return;
    }
    clock_ += dt;
    if (phase_ == RacePhase::Finished) return;

    const std::size_t expected = nextGate();
    const auto gates = track_->gates();
    for (std::size_t i = 0; i < gates.size(); ++i) {
        const CrossingResult crossing = crossGate(gates[i], from, to);
        if (crossing.direction != Crossing::Forward) continue;
        if (i == expected) {
            passGate(crossing.fraction, dt);
            if (phase_ == RacePhase::Finished) return;
            continue;
        }
        const std::size_t ahead = (i + Track::kGateCount - expected) % Track::kGateCount;
        if (i == 0 && passed_ > 0) {
            // The finish line without a full lap: a U-turn or a shortcut.
            show(NoticeKind::LapRejected, 6.0, expected);
            gateMissed_ = gateMissed_ || ahead < Track::kGateCount / 2;
        } else if (ahead < Track::kGateCount / 2) {
            gateMissed_ = true;
            show(NoticeKind::MissedGate, 6.0, expected);
        }
    }
    if (gateMissed_ && notice_.kind == NoticeKind::None) show(NoticeKind::MissedGate, 1.0, expected);

    wrongWayTimer_ = alongSpeed < -3.0 ? wrongWayTimer_ + dt : 0.0;
    if (wrongWayTimer_ > 0.6 && !gateMissed_) show(NoticeKind::WrongWay, 0.5, expected);
}

void RaceSession::passGate(double fraction, double dt) {
    gateMissed_ = false;
    if (notice_.kind == NoticeKind::MissedGate || notice_.kind == NoticeKind::LapRejected) notice_ = {};
    ++passed_;
    if ((passed_ - 1) % Track::kGateCount != 0) return;

    // The crossing moment is refined within the tick.
    const double crossing = clock_ - dt * (1 - fraction);
    if (passed_ == 1) {
        if (origin_ == LapOrigin::Line) lapStart_ = crossing;
        return;
    }
    LapResult lap{crossing - lapStart_ + lapPenalty_, lapPenalty_, false};
    if (!records_.bestLap || lap.time < *records_.bestLap) {
        records_.bestLap = lap.time;
        lap.record = recordsChanged_ = true;
    }
    laps_.push_back(lap);
    lapStart_ = crossing;
    lapPenalty_ = 0;
    show(lap.record ? NoticeKind::NewRecord : NoticeKind::LapFinished, 4.0, 0, lap.time);

    if (laps_.size() == kLapCount) {
        phase_ = RacePhase::Finished;
        finishTime_ = crossing;
        if (!records_.bestRace || totalTime() < *records_.bestRace) {
            records_.bestRace = totalTime();
            raceRecord_ = recordsChanged_ = true;
        }
    }
}

void RaceSession::addPenalty() {
    if (phase_ != RacePhase::Running) return;
    lapPenalty_ += kPenalty;
    totalPenalty_ += kPenalty;
    gateMissed_ = false;
    show(NoticeKind::PenaltyReset, 2.5, nextGate(), kPenalty);
}

}  // namespace kromka
