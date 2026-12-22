#pragma once
#include "race.h"

namespace astra {
// Model and driver indices: player, blue, green, yellow. The optional test
// driver uses the player's car and exactly the same controls as the rivals.
struct LinePoint {
    float curvature{}, grade{}, bank{}, bound{}, water{}, offset{}, speed{};
};
struct Driver {
    std::vector<LinePoint> line;
    int profile{};
    float phase{}, lane{}, goal{}, target{}, rethink{}, hold{};
    float stalled{}, reverse{}, anchor{}, stuck{};
    bool recovering{};
    void plan(const Track&, const Race&, int skill, uint32_t seed);
};
struct Traffic {
    Contact road;
    float speed{}, lateralSpeed{}, intent{}, radius{};
};
struct Competition {
    Race drivers[4]{};
    Driver ai[4]{};
    int order[4]{}, rank[4]{}; // order[place - 1] = id, rank[id] = place
    bool done{}, paused{};
    double elapsed{}, remaining{30};
    int passes{}, contacts{}, resets{}, incidents{};

    void start(const Track&, uint32_t seed=42);
    void step(const Track&, Input player, bool autoDrive=false);
    bool reset(const Track&, int id=0);
    void classify();

private:
    int passSide[4][4]{};
    float cool[4][4]{};
    bool offTrack[4]{};
};

Input driving(const Track&, Driver&, const Race&, int id, const Traffic*, double elapsed);
unsigned resolveContacts(const Track&, Race (&)[4], const Vec3 (&previous)[4]);
int runRaceTests();
int runAIStudy();
}

