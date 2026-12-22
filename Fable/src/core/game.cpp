#include "game.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace hr {

void formatTime(float seconds, char* buf, size_t size) {
    if (seconds <= 0.0f || !std::isfinite(seconds)) { std::snprintf(buf, size, "-:--.---"); return; }
    int ms = static_cast<int>(std::lround(static_cast<double>(seconds) * 1000.0));
    std::snprintf(buf, size, "%d:%02d.%03d", ms / 60000, (ms / 1000) % 60, ms % 1000);
}

const char* driverName(int id) {
    static const char* k[kMaxCars] = {"YOU", "BLUE", "GREEN", "YELLOW"};
    return k[id & 3];
}

Game::Game() : car(cars[0].car), me(cars[0].st), prevPose(cars[0].prevPose), curPose(cars[0].curPose) {}

void Game::init(const std::string& recordFile, RaceMode mode, uint64_t seed) {
    recordFile_ = recordFile;
    seed_ = seed;
    race.mode = mode;
    if (track.count() == 0) track.build();
    carCount = mode == RaceMode::Race ? kMaxCars : 1;
    for (int i = 0; i < kMaxCars; ++i) {
        Driver& c = cars[i];
        c.id = i;
        c.isAi = i > 0;
        c.car.P = vehicleParams(i);
        const DriverProfile& dp = driverProfile(i);
        // standing water deeper than this under a wheel track is driven around when a dry passage exists
        // (films of up to a millimetre are driven through by everyone: there is nothing to gain by weaving)
        const float waterTol = std::max(1.0f, 1.6f / std::pow(dp.waterWeight, 1.5f));
        lines_[i].build(track, c.car.P.halfWidth, waterTol);
        profiles_[i].build(lines_[i], c.car.P, dp);
        c.ai.init(&track, &lines_[i], &profiles_[i], dp, c.car.P, seed_, i);
    }
    loadRecords();
    restart();
}

void Game::placeOnGrid() {
    // race grid: P1 yellow, P2 green, P3 blue, P4 the player (car id -> slot)
    static const int kSlotOf[kMaxCars] = {3, 2, 1, 0};
    for (int i = 0; i < carCount; ++i) {
        Driver& c = cars[i];
        float s = track.gridS(), d = track.gridD();
        c.gridSlot = 0;
        if (race.mode == RaceMode::Race) {
            c.gridSlot = kSlotOf[i];
            // nose on the painted slot line: the centre of mass sits (half length + CG offset) behind it
            float noseFromCg = c.car.P.halfLength + c.car.P.cgToFront - c.car.P.wheelbase * 0.5f;
            s = track.gridSlotS(c.gridSlot, noseFromCg);
            d = track.gridSlotD(c.gridSlot);
        }
        c.car.reset(track, s, d);
        // let the car settle on its springs on the real gradient with the brakes on, then hold it there
        DriverInput brake;
        brake.analog = true;
        brake.brakePedal = 1.0f;
        brake.handbrake = true;
        for (int k = 0; k < 96; ++k) c.car.step(track, brake, kPhysicsDt, false);
        c.car.vel = {};
        c.car.angVel = {};
        c.car.wallContacts = 0;
        c.car.carContacts = 0;
        c.st.hasSafe = true;
        c.st.safeS = s;
        c.st.safeD = d;
        c.prevPose = c.curPose = c.car.pose();
    }
}

void Game::restart() {
    const RaceMode mode = race.mode;
    race = RaceState{};
    race.mode = mode;
    events.clear();
    for (int i = 0; i < kMaxCars; ++i) {
        Driver& c = cars[i];
        uint32_t respawns = c.st.respawnCount + 1;
        c.st = DriverState{};
        c.st.respawnCount = respawns;
        c.ai.init(&track, &lines_[i], &profiles_[i], driverProfile(i), c.car.P, seed_, i);
        c.input = DriverInput{};
        for (int j = 0; j < kMaxCars; ++j) ahead_[i][j] = false;
        roadOrder_[i] = 0;
    }
    finishers_ = 0;
    contactEvents_ = 0;
    maxPenetration_ = 0.0f;
    placeOnGrid();
    accumulator_ = 0.0;
    updateRanking();
    for (int i = 0; i < carCount; ++i)
        for (int j = 0; j < carCount; ++j) ahead_[i][j] = cars[i].st.progress > cars[j].st.progress;
}

float Game::currentLapTime(int ci) const {
    const DriverState& st = cars[ci].st;
    if (race.phase == RacePhase::Countdown) return 0.0f;
    if (st.finished) return st.lapTimes[kLapsPerRace - 1];
    if (!st.lapRunning) return 0.0f;
    return static_cast<float>(race.raceTime - st.lapStart) + static_cast<float>(st.lapPenalties) * kRespawnPenalty;
}

float Game::totalTimeNow(int ci) const {
    const DriverState& st = cars[ci].st;
    if (st.finished) return st.totalTime;
    if (race.phase == RacePhase::Countdown) return 0.0f;
    return static_cast<float>(race.raceTime) + static_cast<float>(st.penaltiesTotal) * kRespawnPenalty;
}

// Reset to the track: a spot behind the last valid progress point that is clear of traffic, never
// ahead of where the car already was. Costs the standard penalty and is reported as an event.
bool Game::respawn(int ci) {
    if (race.phase == RacePhase::Countdown) return false;
    Driver& c = cars[ci];
    DriverState& st = c.st;
    float s = st.hasSafe ? st.safeS : track.gridS();
    float d = st.hasSafe ? st.safeD : track.gridD();
    if (carCount > 1) {
        bool found = false;
        float bestS = s, bestD = d, bestClear = -1.0f;
        for (int attempt = 0; attempt < 14 && !found; ++attempt) {
            float cs = track.wrapS(s - 7.0f * static_cast<float>(attempt / 2));
            const TrackSample f = track.frameAt(cs);
            float lim = f.halfWidth - 2.0f;
            float cd = (attempt & 1) ? clampf(-d, -lim, lim) : clampf(d, -lim, lim);
            if ((attempt & 1) && std::fabs(cd - d) < 1.0f) cd = clampf(d > 0.0f ? -1.9f : 1.9f, -lim, lim);
            float clear = 1e9f;
            for (int j = 0; j < carCount; ++j) {
                if (j == ci) continue;
                CarObservation o = observeCar(track, cars[j].car);
                float rel = track.deltaS(o.s, cs);           // > 0: the other car is ahead of the spot
                bool sameLane = o.dHi + 0.6f > cd - c.car.P.halfWidth && o.dLo - 0.6f < cd + c.car.P.halfWidth;
                float need = 9.0f;
                if (rel < 0.0f) need += std::max(o.vAlong, 0.0f) * 2.2f;   // a car arriving from behind needs room to react
                float margin = std::fabs(rel) - (sameLane ? need : std::min(need, 6.0f));
                clear = std::min(clear, margin);
            }
            if (clear > bestClear) { bestClear = clear; bestS = cs; bestD = cd; }
            if (clear > 0.0f) found = true;
        }
        if (!found && ci != 0) return false;      // AI: try again on a later tick; the player is never kept waiting
        s = bestS;
        d = bestD;
    }
    c.car.reset(track, s, d);
    c.prevPose = c.curPose = c.car.pose();
    c.ai.reset();
    st.respawnCount++;
    st.resets++;
    if (race.phase != RacePhase::Countdown && !st.finished && !st.dnf) {
        st.lapPenalties++;
        st.penaltiesTotal++;
        st.penaltyFlash = 2.5f;
    }
    st.missedGate = false;
    st.missedGateIndex = -1;
    st.wrongWay = false;
    st.wrongWayTimer = 0.0f;
    st.resetPending = false;
    events.push_back({RaceEvent::Reset, ci, -1, race.raceTime, s});
    return true;
}

void Game::creditLap(int ci, double crossingTime) {
    DriverState& st = cars[ci].st;
    float lap = static_cast<float>(crossingTime - st.lapStart) + static_cast<float>(st.lapPenalties) * kRespawnPenalty;
    st.lapTimes[st.lapsDone] = lap;
    st.lapsDone++;
    st.lapStart = crossingTime;
    st.lapPenalties = 0;
    if (st.bestLap <= 0.0f || lap < st.bestLap) st.bestLap = lap;
    events.push_back({RaceEvent::LapDone, ci, -1, crossingTime, lap});
    bool changed = false;
    if (ci == 0 && (records.bestLap <= 0.0f || lap < records.bestLap)) { records.bestLap = lap; race.newLapRecord = true; changed = true; }
    if (st.lapsDone >= kLapsPerRace) {
        st.finished = true;
        st.finishClock = crossingTime;
        st.totalTime = static_cast<float>(crossingTime) + static_cast<float>(st.penaltiesTotal) * kRespawnPenalty;
        roadOrder_[ci] = ++finishers_;
        events.push_back({RaceEvent::Finished, ci, -1, crossingTime, st.totalTime});
        if (ci == 0) {
            race.phase = RacePhase::Finished;
            race.graceLeft = kFinishGrace;
            if (records.bestRace <= 0.0f || st.totalTime < records.bestRace) { records.bestRace = st.totalTime; race.newRaceRecord = true; changed = true; }
        }
    }
    if (changed) saveRecords();
}

// Ordered gates: only the expected gate crossed forwards advances the lap. Crossing the last
// counted gate backwards takes that progress away again, so reversing, U-turns at the line,
// skipped gates and short cuts can never complete a lap.
void Game::processMovement(int ci, Vec3 p0, Vec3 p1) {
    DriverState& st = cars[ci].st;
    const int G = static_cast<int>(track.gates().size());
    for (int g = 0; g < G; ++g) {
        float frac = 1.0f;
        int c = track.crossGate(g, p0, p1, &frac);
        if (c == 0) continue;
        int expected = st.seq % G;
        int last = (st.seq + G - 1) % G;
        if (c > 0) {
            if (g == expected) {
                st.seq++;
                st.missedGate = false;
                st.missedGateIndex = -1;
                if (g == 0) {
                    // the crossing time is interpolated inside the physics step
                    double crossing = race.raceTime - static_cast<double>(kPhysicsDt) * (1.0 - static_cast<double>(frac));
                    if (st.seq == 1) {
                        if (!st.lapRunning) { st.lapRunning = true; st.lapStart = crossing; }   // race: lap 1 starts at the line
                    } else {
                        int laps = (st.seq - 1) / G;
                        if (laps > st.lapsDone && race.phase != RacePhase::Countdown && !st.finished && !st.dnf) creditLap(ci, crossing);
                    }
                }
            } else if (g != last) {
                st.missedGate = true;         // skipped gate(s) or a short cut through another section
                st.missedGateIndex = expected;
            }
        } else if (g == last && st.seq > 0) {
            st.seq--;                         // drove back over the gate: it has to be taken again
        }
    }
}

void Game::updateSafeSpot(int ci) {
    Driver& c = cars[ci];
    DriverState& st = c.st;
    if (st.missedGate || st.wrongWay) return;
    for (int i = 0; i < 4; ++i) {
        const WheelState& w = c.car.wheel[i];
        if (!w.contact) return;
        if (w.surface != Surface::Asphalt && w.surface != Surface::WetAsphalt && w.surface != Surface::Kerb) return;
    }
    if (c.car.up().y < 0.9f) return;
    float s, d;
    track.locate(c.car.pos, c.car.trackHint, s, d);
    const TrackSample& f = track.sample(c.car.trackHint);
    if (std::fabs(d) > f.halfWidth - 0.6f) return;
    if (dot(c.car.forward(), f.tangent) < 0.5f) return;
    if (c.car.speed() > 2.0f && dot(c.car.vel, f.tangent) < 1.0f) return;
    const int G = static_cast<int>(track.gates().size());
    const Gate& next = track.gates()[static_cast<size_t>(st.seq % G)];
    const Gate& last = track.gates()[static_cast<size_t>((st.seq + G - 1) % G)];
    if (track.deltaS(s, last.s) < 4.5f || track.deltaS(next.s, s) < 1.0f) return;
    st.safeS = track.wrapS(s - 3.0f);
    st.safeD = clampf(d, -(f.halfWidth - 2.0f), f.halfWidth - 2.0f);
    st.hasSafe = true;
}

// Continuous progress in metres: completed laps and validated gates first, then the distance
// driven past the last validated gate (so cutting or reversing never moves a car up the order).
float Game::progressOf(int ci) const {
    const Driver& c = cars[ci];
    const DriverState& st = c.st;
    const float L = track.totalLength();
    if (st.finished) return static_cast<float>(kLapsPerRace) * L + 1.0f;
    float s, d;
    track.locate(c.car.pos, c.car.trackHint, s, d);
    const int G = static_cast<int>(track.gates().size());
    if (st.seq == 0) return clampf(track.deltaS(s, 0.0f), -0.5f * L, -0.01f);     // still behind the line on the grid side
    int last = (st.seq - 1) % G, laps = (st.seq - 1) / G;
    float seg = L / static_cast<float>(G);
    float along = clampf(track.deltaS(s, track.gates()[static_cast<size_t>(last)].s), -3.0f, seg * 1.5f);
    return static_cast<float>(laps) * L + track.gates()[static_cast<size_t>(last)].s + along;
}

void Game::updateRanking() {
    for (int i = 0; i < carCount; ++i) cars[i].st.progress = progressOf(i);
    int idx[kMaxCars];
    for (int i = 0; i < carCount; ++i) idx[i] = i;
    std::sort(idx, idx + carCount, [&](int a, int b) {
        const DriverState &x = cars[a].st, &y = cars[b].st;
        if (x.finished != y.finished) return x.finished;
        if (x.finished) return x.totalTime != y.totalTime ? x.totalTime < y.totalTime : x.finishClock < y.finishClock;
        if (x.dnf != y.dnf) return !x.dnf;
        if (x.progress != y.progress) return x.progress > y.progress;
        return a < b;
    });
    for (int k = 0; k < carCount; ++k) {
        race.order[k] = idx[k];
        cars[idx[k]].st.position = k + 1;
    }
    // overtakes on the road, with a little hysteresis so that side-by-side running is not counted repeatedly
    if (race.phase == RacePhase::Racing || race.phase == RacePhase::Finished)
        for (int i = 0; i < carCount; ++i)
            for (int j = i + 1; j < carCount; ++j) {
                DriverState &x = cars[i].st, &y = cars[j].st;
                if (x.finished || y.finished || x.dnf || y.dnf) continue;
                float diff = x.progress - y.progress;
                if (ahead_[i][j] && diff < -2.0f) {
                    ahead_[i][j] = false; ahead_[j][i] = true;
                    y.passesMade++; x.passesLost++;
                    events.push_back({RaceEvent::Pass, j, i, race.raceTime, 0.0f});
                } else if (!ahead_[i][j] && diff > 2.0f) {
                    ahead_[i][j] = true; ahead_[j][i] = false;
                    x.passesMade++; y.passesLost++;
                    events.push_back({RaceEvent::Pass, i, j, race.raceTime, 0.0f});
                }
            }
}

void Game::classification(ResultRow rows[kMaxCars]) const {
    // sorted here (not taken from the live order) so that the table is right the moment a car finishes
    int idx[kMaxCars];
    for (int i = 0; i < carCount; ++i) idx[i] = i;
    std::sort(idx, idx + carCount, [&](int a, int b) {
        const DriverState &x = cars[a].st, &y = cars[b].st;
        if (x.finished != y.finished) return x.finished;
        if (x.finished) return x.totalTime != y.totalTime ? x.totalTime < y.totalTime : x.finishClock < y.finishClock;
        if (x.dnf != y.dnf) return !x.dnf;
        if (x.progress != y.progress) return x.progress > y.progress;
        return a < b;
    });
    float winner = 0.0f;
    for (int k = 0; k < carCount; ++k) {
        int ci = idx[k];
        const DriverState& st = cars[ci].st;
        ResultRow& r = rows[k];
        r = ResultRow{};
        r.car = ci;
        r.place = k + 1;
        r.finished = st.finished;
        r.dnf = st.dnf;
        r.bestLap = st.bestLap;
        r.total = st.finished ? st.totalTime : 0.0f;
        r.penalties = st.penaltiesTotal;
        r.lapsDone = st.lapsDone;
        r.roadOrder = 0;                         // order of crossing the line, from the interpolated crossing times
        if (st.finished) {
            r.roadOrder = 1;
            for (int j = 0; j < carCount; ++j)
                if (j != ci && cars[j].st.finished && (cars[j].st.finishClock < st.finishClock || (cars[j].st.finishClock == st.finishClock && roadOrder_[j] < roadOrder_[ci]))) ++r.roadOrder;
        }
        if (k == 0 && st.finished) winner = st.totalTime;
        r.gap = st.finished && winner > 0.0f ? st.totalTime - winner : 0.0f;
    }
}

float Game::gapSeconds(int ci, int other) const {
    float diff = cars[other].st.progress - cars[ci].st.progress;      // > 0: the other car is ahead
    const Vehicle& behind = diff > 0.0f ? cars[ci].car : cars[other].car;
    return diff / std::max(behind.speed(), 8.0f);
}

void Game::tick(const DriverInput& inRaw) {
    const float dt = kPhysicsDt;
    race.tick++;
    if (race.goFlash > 0.0f) race.goFlash -= dt;
    if (events.size() > 4096) events.erase(events.begin(), events.begin() + 2048);   // nobody is reading them (head-less runs)
    const bool running = race.phase != RacePhase::Countdown;

    // ---- what every driver can see, then the inputs of this tick
    CarObservation obs[kMaxCars];
    for (int i = 0; i < carCount; ++i) {
        Driver& c = cars[i];
        c.prevPose = c.curPose;
        if (c.st.penaltyFlash > 0.0f) c.st.penaltyFlash -= dt;
        if (c.st.contactCooldown > 0.0f) c.st.contactCooldown -= dt;
        obs[i] = observeCar(track, c.car);
    }
    DriverInput in[kMaxCars];
    for (int i = 0; i < carCount; ++i) {
        Driver& c = cars[i];
        const bool done = c.st.finished || c.st.dnf;
        const bool ai = c.isAi || (i == 0 && (playerAutopilot || (done && race.mode == RaceMode::Race)));
        if (c.parked) {
            in[i] = DriverInput{};
            in[i].analog = true;
            in[i].brakePedal = 1.0f;
            in[i].handbrake = true;
        } else if (ai) {
            in[i] = c.ai.update(c.car, obs, carCount, running, done, dt);
        } else {
            in[i] = inRaw;
            if (done) {     // time trial: roll to a stop after the flag
                in[i] = DriverInput{};
                float fs = c.car.forwardSpeed();
                in[i].brake = c.car.gear >= 1 && fs > 0.8f;
                in[i].gas = c.car.gear < 0 && fs < -0.8f;
                in[i].handbrake = std::fabs(fs) <= 0.8f;
            }
        }
        c.input = in[i];
    }

    // ---- physics: every car through the same step; on the grid all of them are held
    Vec3 p0[kMaxCars];
    Vehicle* ptr[kMaxCars];
    for (int i = 0; i < carCount; ++i) {
        p0[i] = cars[i].car.pos;
        ptr[i] = &cars[i].car;
        cars[i].car.step(track, in[i], dt, !running);
    }
    if (!running) {
        if (--race.countdownTicks <= 0) {
            race.phase = RacePhase::Racing;
            race.goFlash = 1.2f;
            if (race.mode == RaceMode::TimeTrial) cars[0].st.lapRunning = true;   // time trial: lap 1 runs from the start signal
        }
        for (int i = 0; i < carCount; ++i) cars[i].curPose = cars[i].car.pose();
        return;
    }
    if (carCount > 1) {
        ContactEvent ev[6];
        int n = solveCarContacts(ptr, carCount, p0, dt, ev, 6);
        for (int k = 0; k < n; ++k) {
            DriverState &a = cars[ev[k].a].st, &b = cars[ev[k].b].st;
            maxPenetration_ = std::max(maxPenetration_, ev[k].depth);
            if (ev[k].impulse > 0.0f && a.contactCooldown <= 0.0f && b.contactCooldown <= 0.0f) {   // one event per touch, not per tick
                ++contactEvents_;
                a.contacts++;
                b.contacts++;
                events.push_back({RaceEvent::Contact, ev[k].a, ev[k].b, race.raceTime, ev[k].closingSpeed});
            }
            a.contactCooldown = b.contactCooldown = 0.6f;
        }
    }

    // ---- rules
    race.raceTime += static_cast<double>(dt);
    for (int i = 0; i < carCount; ++i) {
        Driver& c = cars[i];
        DriverState& st = c.st;
        if (!st.finished && !st.dnf) processMovement(i, p0[i], c.car.pos);
        const TrackSample& f = track.sample(c.car.trackHint);
        if (dot(c.car.vel, f.tangent) < -3.0f) st.wrongWayTimer += dt;
        else st.wrongWayTimer = std::max(0.0f, st.wrongWayTimer - 2.0f * dt);
        st.wrongWay = st.wrongWayTimer > 1.0f;
        if (((race.tick + static_cast<uint32_t>(i) * 6u) % 24u) == 0u) updateSafeSpot(i);
        {   // statistics: an "off-track incident" is counted once each time all four wheels leave the asphalt and kerbs
            int off = 0;
            for (const WheelState& w : c.car.wheel)
                if (w.contact && (w.surface == Surface::Gravel || w.surface == Surface::Grass)) ++off;
            bool allOff = off == 4;
            if (allOff && !st.wasOff && !st.finished) { st.offTrack++; events.push_back({RaceEvent::OffTrack, i, -1, race.raceTime, 0.0f}); }
            if (allOff) st.wasOff = true;
            else if (off == 0) st.wasOff = false;
        }
        if (c.ai.wantsReset && (c.isAi || playerAutopilot)) st.resetPending = true;
        if (st.resetPending && !st.dnf) respawn(i);
        if (c.car.pos.y < track.bounds().lo.y - 30.0f) respawn(i);   // left the world: bring the car back
    }
    updateRanking();

    // ---- end of the race: once the player has finished the others get kFinishGrace seconds
    if (race.phase == RacePhase::Finished && !race.complete) {
        race.graceLeft -= dt;
        bool allDone = true;
        for (int i = 0; i < carCount; ++i) allDone = allDone && (cars[i].st.finished || cars[i].st.dnf);
        if (!allDone && race.graceLeft <= 0.0f) {
            for (int i = 0; i < carCount; ++i)
                if (!cars[i].st.finished && !cars[i].st.dnf) {
                    cars[i].st.dnf = true;
                    events.push_back({RaceEvent::Dnf, i, -1, race.raceTime, 0.0f});
                }
            allDone = true;
            updateRanking();
        }
        if (allDone) {
            race.complete = true;
            if (race.mode == RaceMode::Race && cars[0].st.finished) {
                int place = cars[0].st.position;
                if (records.bestPlace <= 0 || place < records.bestPlace) { records.bestPlace = place; saveRecords(); }
            }
        }
    }
    for (int i = 0; i < carCount; ++i) cars[i].curPose = cars[i].car.pose();
}

uint64_t Game::stateHash() const {
    uint64_t h = 1469598103934665603ull;
    auto mix = [&h](const void* data, size_t size) {
        const uint8_t* p = static_cast<const uint8_t*>(data);
        for (size_t i = 0; i < size; ++i) { h ^= p[i]; h *= 1099511628211ull; }
    };
    mix(&race.tick, sizeof(race.tick));
    mix(&race.raceTime, sizeof(race.raceTime));
    for (int i = 0; i < carCount; ++i) {
        const Driver& c = cars[i];
        mix(&c.car.pos, sizeof(Vec3));
        mix(&c.car.rot, sizeof(Quat));
        mix(&c.car.vel, sizeof(Vec3));
        mix(&c.car.angVel, sizeof(Vec3));
        for (const WheelState& w : c.car.wheel) { mix(&w.angVel, sizeof(float)); mix(&w.tyreWet, sizeof(float)); }
        mix(&c.st.seq, sizeof(int));
        mix(&c.st.lapsDone, sizeof(int));
        mix(&c.st.penaltiesTotal, sizeof(int));
        mix(&c.st.position, sizeof(int));
        mix(&c.st.finishClock, sizeof(double));
    }
    return h;
}

int Game::advance(double frameDt, const InputFn& input, uint32_t stopAtTick) {
    if (paused) {              // nothing moves and nothing is owed after the pause
        accumulator_ = 0.0;
        stepsLastFrame_ = 0;
        return 0;
    }
    const double dt = static_cast<double>(kPhysicsDt);
    const double maxAcc = dt * kMaxStepsPerFrame;
    if (frameDt > 0.0) accumulator_ += frameDt;
    if (accumulator_ > maxAcc) {   // the frame took too long: drop the excess and report it
        lostTime_ += accumulator_ - maxAcc;
        accumulator_ = maxAcc;
    }
    int steps = 0;
    while (accumulator_ >= dt && race.tick < stopAtTick) {
        tick(input(race.tick));
        accumulator_ -= dt;
        ++steps;
    }
    stepsLastFrame_ = steps;
    return steps;
}

bool Game::loadRecords() {
    records = Records{};
    if (recordFile_.empty()) return false;
    FILE* f = std::fopen(recordFile_.c_str(), "rb");
    if (!f) return false;
    char line[128];
    while (std::fgets(line, sizeof(line), f)) {
        float v = 0.0f;
        int place = 0;
        if (std::sscanf(line, "best_lap=%f", &v) == 1 && v > 1.0f && v < 3600.0f) records.bestLap = v;
        if (std::sscanf(line, "best_race=%f", &v) == 1 && v > 1.0f && v < 7200.0f) records.bestRace = v;
        if (std::sscanf(line, "best_place=%d", &place) == 1 && place >= 1 && place <= kMaxCars) records.bestPlace = place;
    }
    std::fclose(f);
    return true;
}

bool Game::saveRecords() const {
    if (recordFile_.empty()) return false;
    FILE* f = std::fopen(recordFile_.c_str(), "wb");
    if (!f) return false;
    if (race.mode == RaceMode::Race)
        std::fprintf(f, "# Halcyon Ridge local race results (four-car race, seconds)\nbest_lap=%.3f\nbest_race=%.3f\nbest_place=%d\n",
                     static_cast<double>(records.bestLap), static_cast<double>(records.bestRace), records.bestPlace);
    else
        std::fprintf(f, "# Halcyon Ridge local records (seconds)\nbest_lap=%.3f\nbest_race=%.3f\n", static_cast<double>(records.bestLap), static_cast<double>(records.bestRace));
    std::fclose(f);
    return true;
}

}  // namespace hr
