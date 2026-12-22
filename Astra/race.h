#pragma once

#include "physics.h"

namespace astra {
inline constexpr int gateCount = 48;

struct Race {
    enum class Fault { None, Cut, Missed, Backward };
    Fault fault=Fault::None;
    Car car;
    int lap = 1, next = 1;    // 0 is the finish line
    double countdown = 3, total{}, time{}, laps[2]{}, penalty{}, best{}, record{};
    bool finished{}, valid = true, wrongWay{};
    bool started{}, dnf{};
    int place{}, resetCount{}; // arrival order, before penalties
    float distance{}; // signed metres of validated progress from start

    void start(const Track& track);
    void reset(const Track& track); // R
    void step(const Track& track, Input input);

    // Signed gate intersection, +1 forward / -1 reverse / 0 miss.
    static int crossing(const Road& gate, Vec3 from, Vec3 to, float& fraction);
    void checkProgress(const Track& track, Vec3 from, Vec3 to);
private:
    Road gates[gateCount]{};
    float lastS{}, progress{}, safeS{}, safeProgress{};
    bool competition{};
    friend struct Competition;
    void grid(const Track&, int model, float position, float lateral);
    void respawn(const Track&, float position, float lateral);
    void advanceClock();
};

int runTests();
}

