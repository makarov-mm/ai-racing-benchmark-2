#include "sim/standings.hpp"

#include <algorithm>
#include <numeric>

namespace kromka {

void Standings::restart(const Track& track, std::size_t drivers) {
    clock_ = 0;
    drivers_.assign(drivers, {});
    for (Driver& d : drivers_) d.marks.reserve(std::size_t((RaceSession::raceDistance(track) - kMarksFrom) / kMark) + 4);
    order_.resize(drivers);
    std::iota(order_.begin(), order_.end(), std::size_t{});
}

void Standings::tick(std::span<const RaceSession* const> sessions, std::span<const double> progress) {
    clock_ = sessions.empty() ? 0 : sessions[0]->sinceStart();
    for (std::size_t i = 0; i < drivers_.size(); ++i) {
        Driver& d = drivers_[i];
        const double before = d.progress;
        d.progress = progress[i];
        d.retired = sessions[i]->retired();
        if (sessions[i]->finished()) d.finishTime = sessions[i]->elapsed();
        // The first visit of every mark is remembered; the moment is refined between two ticks.
        for (;;) {
            const double next = kMarksFrom + double(d.marks.size()) * kMark;
            if (d.progress < next || d.marks.size() == d.marks.capacity()) break;
            const double share = d.progress > before ? std::clamp((next - before) / (d.progress - before), 0.0, 1.0) : 1.0;
            d.marks.push_back(d.marks.empty() || clock_ == 0 ? clock_ : clock_ - kPhysicsStep * (1 - share));
        }
    }
    std::ranges::stable_sort(order_, [&](std::size_t a, std::size_t b) {
        const Driver &x = drivers_[a], &y = drivers_[b];
        const bool fx = x.finishTime >= 0, fy = y.finishTime >= 0;
        if (fx != fy) return fx;
        if (fx) return x.finishTime < y.finishTime;
        if (x.retired != y.retired) return y.retired;
        return x.progress > y.progress;
    });
}

std::size_t Standings::positionOf(std::size_t driver) const {
    return std::size_t(std::ranges::find(order_, driver) - order_.begin()) + 1;
}

double Standings::gap(std::size_t ahead, std::size_t behind) const {
    const Driver &a = drivers_[ahead], &b = drivers_[behind];
    if (a.finishTime >= 0 && b.finishTime >= 0) return b.finishTime - a.finishTime;
    const double u = (b.progress - kMarksFrom) / kMark;
    if (u < 0 || a.marks.empty()) return -1;
    const auto k = std::size_t(u);
    if (k >= a.marks.size()) return 0;
    // Behind its last mark the car ahead has a known place at the present moment: close gaps do not jump to zero.
    const bool last = k + 1 == a.marks.size();
    const double from = kMarksFrom + double(k) * kMark, to = last ? a.progress : from + kMark;
    const double share = to > from ? std::clamp((b.progress - from) / (to - from), 0.0, 1.0) : 1.0;
    return std::max(clock_ - lerp(a.marks[k], last ? clock_ : a.marks[k + 1], share), 0.0);
}

std::vector<ClassificationRow> Standings::classify(std::span<const RaceSession* const> sessions) const {
    using Status = ClassificationRow::Status;
    std::vector<ClassificationRow> rows;
    for (std::size_t place = 0; place < order_.size(); ++place) {
        const RaceSession& s = *sessions[order_[place]];
        ClassificationRow row;
        row.driver = order_[place];
        row.status = s.retired() ? Status::Retired : s.finished() ? Status::Finished : Status::Racing;
        row.roadPlace = place + 1;
        row.bestLap = s.bestLapThisRace();
        row.elapsed = s.elapsed();
        row.penalty = s.totalPenalty();
        row.total = s.totalTime();
        row.laps = s.lapsDone();
        rows.push_back(row);
    }
    // Finishers by elapsed time plus penalties; equal totals keep the order at the line.
    std::ranges::stable_sort(rows, [](const ClassificationRow& a, const ClassificationRow& b) {
        if (a.status != b.status) return (a.status == Status::Finished) || (a.status == Status::Racing && b.status == Status::Retired);
        return a.status == Status::Finished && a.total < b.total;
    });
    for (std::size_t i = 0; i < rows.size(); ++i) {
        rows[i].place = i + 1;
        if (rows[i].status == Status::Finished) rows[i].gap = rows[i].total - rows[0].total;
    }
    return rows;
}

}  // namespace kromka
