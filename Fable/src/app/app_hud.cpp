// HUD, pause menu, results and the F3 diagnostics panel. Everything is drawn with the HUD
// batch through Vulkan after post-processing; text uses the built-in stroke font (capitals).
#include <cstdio>
#include <cstring>

#include "app.h"

namespace hr {
namespace {

const HudColor kWhite = hudRgb(0.97f, 0.97f, 0.96f);
const HudColor kGrey = hudRgb(0.72f, 0.75f, 0.79f);
const HudColor kYellow = hudRgb(1.0f, 0.80f, 0.22f);
const HudColor kRed = hudRgb(1.0f, 0.27f, 0.20f);
const HudColor kGreen = hudRgb(0.42f, 0.95f, 0.48f);
const HudColor kDim = hudRgb(0.45f, 0.48f, 0.52f);

const char* surfaceLabel(Surface s) {
    switch (s) {
        case Surface::Asphalt: return "ASPHALT";
        case Surface::WetAsphalt: return "WET ASPHALT";
        case Surface::Kerb: return "KERB";
        case Surface::Gravel: return "GRAVEL";
        case Surface::Grass: return "GRASS";
        case Surface::Concrete: return "CONCRETE";
        default: break;
    }
    return "?";
}

void timeText(float seconds, char* buf, size_t size) {
    if (seconds <= 0.0f) std::snprintf(buf, size, "0:00.000");
    else formatTime(seconds, buf, size);
}

HudColor markerColor(int carId, float alpha = 1.0f) {
    Vec3 c = carMarkerColor(carId);
    return hudRgb(c.x, c.y, c.z, alpha);
}

const char* ordinal(int n) {
    static const char* kOrd[5] = {"-", "1ST", "2ND", "3RD", "4TH"};
    return kOrd[n >= 1 && n <= 4 ? n : 0];
}

// Splits a sentence into lines of at most 'limit' characters at spaces.
int wrapText(const std::string& text, size_t limit, std::string lines[], int maxLines) {
    int n = 0;
    size_t pos = 0;
    while (pos < text.size() && n < maxLines) {
        size_t end = std::min(text.size(), pos + limit);
        if (end < text.size()) {
            size_t sp = text.rfind(' ', end);
            if (sp != std::string::npos && sp > pos) end = sp;
        }
        lines[n++] = text.substr(pos, end - pos);
        pos = end;
        while (pos < text.size() && text[pos] == ' ') ++pos;
    }
    return n;
}

}  // namespace

void App::hudPanel(float x, float y, float w, float h, float alpha) {
    hud_.rect(x, y, w, h, hudRgb(0.015f, 0.022f, 0.035f, alpha));
    HudColor edge = hudRgb(1.0f, 1.0f, 1.0f, 0.10f);
    hud_.rect(x, y, w, 1.5f, edge);
    hud_.rect(x, y + h - 1.5f, w, 1.5f, edge);
}

// Text with digits in fixed-width cells so running timers do not jitter. ASCII only.
float App::hudMono(const char* text, float x, float y, float size, HudColor c, int align) {
    const float unit = size / font::kCap;
    const float gap = font::kLetterGap * unit;
    const float cell = 8.0f * unit + gap;
    float total = 0.0f;
    for (const char* p = text; *p; ++p) {
        if (*p >= '0' && *p <= '9') { total += cell; continue; }
        int gi = font::glyphIndex(static_cast<uint32_t>(*p));
        total += (gi >= 0 ? font::glyph(gi).width : font::spaceWidth()) * unit + gap;
    }
    total -= gap;
    if (align == 1) x -= total * 0.5f;
    else if (align == 2) x -= total;
    for (const char* p = text; *p; ++p) {
        char one[2] = {*p, 0};
        if (*p >= '0' && *p <= '9') {
            hud_.text(one, x + 4.0f * unit, y, size, c, 1);
            x += cell;
        } else {
            float w = hud_.text(one, x, y, size, c, 0);
            x += w + gap;
        }
    }
    return total;
}

void App::buildHud(float w, float h) {
    const float ui = clampf(h / 1080.0f, 0.5f, 3.0f);
    const bool race = game.race.mode == RaceMode::Race;
    if (cfg_.benchmark) {
        hudBenchmark(w, h, ui);
        if (cfg_.benchRace) {
            hudGauges(w, h, ui);
            hudMap(w, h, ui);
        }
        return;
    }
    if (race) hudRace(w, h, ui);
    else hudTimeTrial(w, h, ui);
    hudGauges(w, h, ui);
    hudMap(w, h, ui);
    if (game.race.phase == RacePhase::Finished) {
        if (race) hudResults(w, h, ui);
        else hudResultsTimeTrial(w, h, ui);
    } else {
        hudMessages(w, h, ui);
    }
    if (showDiag_) hudDiagnostics(w, h, ui);
    if (settingsFlash_ > 0.0f) {
        char buf[96];
        std::snprintf(buf, sizeof(buf), "SHADOWS: %d PX    REFLECTION PROBES: %d FACE(S) PER FRAME", renderer.settings.shadowRes, renderer.settings.cubeFacesPerFrame);
        hud_.text(buf, w * 0.5f, h - 40.0f * ui, 15.0f * ui, kYellow, 1);
    }
    if (paused_) hudPause(w, h, ui);
}

// ---------------------------------------------------------------- race: position, lap, clock, penalties, gaps
void App::hudRace(float w, float /*h*/, float ui) {
    const RaceState& r = game.race;
    const DriverState& me = game.me;
    char buf[96], t[32];
    const float x = 30.0f * ui, y = 26.0f * ui;
    const bool pen = me.penaltiesTotal > 0;
    hudPanel(x - 14.0f * ui, y - 10.0f * ui, 344.0f * ui, (pen ? 196.0f : 170.0f) * ui);
    // position
    hud_.text("POSITION", x, y + 12.0f * ui, 10.5f * ui, kGrey);
    std::snprintf(buf, sizeof(buf), "%d", me.position);
    float pw = hud_.text(buf, x, y + 66.0f * ui, 44.0f * ui, kYellow, 0, 0.55f);
    std::snprintf(buf, sizeof(buf), "/%d", game.carCount);
    hud_.text(buf, x + pw + 5.0f * ui, y + 66.0f * ui, 22.0f * ui, kWhite);
    // lap
    hud_.text("LAP", x + 316.0f * ui, y + 12.0f * ui, 10.5f * ui, kGrey, 2);
    std::snprintf(buf, sizeof(buf), "%d/%d", game.currentLap(), kLapsPerRace);
    hudMono(buf, x + 316.0f * ui, y + 52.0f * ui, 30.0f * ui, kWhite, 2);
    // race clock and lap clock
    hud_.text("RACE", x, y + 96.0f * ui, 10.5f * ui, kGrey);
    timeText(game.totalTimeNow() - static_cast<float>(me.penaltiesTotal) * (me.finished ? 0.0f : kRespawnPenalty), t, sizeof(t));
    hudMono(t, x + 316.0f * ui, y + 100.0f * ui, 24.0f * ui, kWhite, 2);
    hud_.text("LAP TIME", x, y + 130.0f * ui, 10.5f * ui, kGrey);
    timeText(game.currentLapTime(), t, sizeof(t));      // includes the penalties given during this lap, like the recorded lap time
    hudMono(t, x + 316.0f * ui, y + 132.0f * ui, 16.0f * ui, kWhite, 2);
    if (pen) {
        // penalties are added to the elapsed time when the car is classified
        std::snprintf(buf, sizeof(buf), "PENALTIES PENDING  +%d S", me.penaltiesTotal * static_cast<int>(kRespawnPenalty));
        hud_.text(buf, x, y + 162.0f * ui, 12.0f * ui, kRed);
    }

    // gaps to the cars directly ahead and behind, best lap, record
    const float gw = 360.0f * ui, gx = w - 30.0f * ui - gw;
    hudPanel(gx - 14.0f * ui, y - 10.0f * ui, gw + 28.0f * ui, 138.0f * ui);
    auto gapRow = [&](const char* label, int place, float yy) {
        hud_.text(label, gx, yy, 10.5f * ui, kGrey);
        if (place < 1 || place > game.carCount) {
            hud_.text(place < 1 ? "LEADING" : "LAST", gx + gw, yy, 12.0f * ui, kDim, 2);
            return;
        }
        const int other = r.order[place - 1];
        const DriverState& os = game.cars[other].st;
        hud_.rect(gx + 82.0f * ui, yy - 11.0f * ui, 11.0f * ui, 11.0f * ui, markerColor(game.cars[other].id));
        hud_.text(driverName(game.cars[other].id), gx + 100.0f * ui, yy, 13.0f * ui, kWhite);
        if (os.finished) {
            hud_.text("FINISHED", gx + gw, yy, 12.0f * ui, kGrey, 2);
        } else if (os.dnf) {
            hud_.text("DNF", gx + gw, yy, 12.0f * ui, kGrey, 2);
        } else {
            float g = std::fabs(game.gapSeconds(0, other));
            std::snprintf(buf, sizeof(buf), "%.2f S", static_cast<double>(std::min(g, 99.99f)));
            hudMono(buf, gx + gw, yy + 1.0f * ui, 15.0f * ui, kWhite, 2);
        }
    };
    gapRow("AHEAD", me.position - 1, y + 18.0f * ui);
    gapRow("BEHIND", me.position + 1 > game.carCount ? game.carCount + 1 : me.position + 1, y + 46.0f * ui);
    auto row = [&](const char* label, float value, float yy, HudColor c) {
        hud_.text(label, gx, yy, 10.5f * ui, kGrey);
        if (value > 0.0f) formatTime(value, t, sizeof(t));
        else std::snprintf(t, sizeof(t), "-:--.---");
        hudMono(t, gx + gw, yy + 2.0f * ui, 15.0f * ui, c, 2);
    };
    row("BEST LAP", me.bestLap, y + 78.0f * ui, kWhite);
    row("RECORD LAP", game.records.bestLap, y + 106.0f * ui, r.newLapRecord ? kYellow : kWhite);
}

// ---------------------------------------------------------------- time trial: lap / times / records
void App::hudTimeTrial(float w, float /*h*/, float ui) {
    const RaceState& r = game.race;
    const DriverState& me = game.me;
    char buf[96], t[32];
    const float x = 30.0f * ui, y = 26.0f * ui;
    hudPanel(x - 14.0f * ui, y - 10.0f * ui, 344.0f * ui, 150.0f * ui);
    std::snprintf(buf, sizeof(buf), "LAP %d/%d", game.currentLap(), kLapsPerRace);
    hud_.text(buf, x, y + 20.0f * ui, 19.0f * ui, kWhite);
    if (me.lapPenalties > 0 && r.phase == RacePhase::Racing) {
        std::snprintf(buf, sizeof(buf), "PENALTY +%d S", me.lapPenalties * static_cast<int>(kRespawnPenalty));
        hud_.text(buf, x + 316.0f * ui, y + 20.0f * ui, 14.0f * ui, kRed, 2);
    }
    hud_.text("LAP TIME", x, y + 46.0f * ui, 10.5f * ui, kGrey);
    timeText(game.currentLapTime(), t, sizeof(t));
    hudMono(t, x, y + 88.0f * ui, 31.0f * ui, kWhite, 0);
    hud_.text("TOTAL TIME", x, y + 122.0f * ui, 10.5f * ui, kGrey);
    timeText(game.totalTimeNow(), t, sizeof(t));
    hudMono(t, x + 316.0f * ui, y + 124.0f * ui, 16.0f * ui, kWhite, 2);

    // records
    const float pw = 330.0f * ui, px = w - 30.0f * ui - pw;
    hudPanel(px - 14.0f * ui, y - 10.0f * ui, pw + 28.0f * ui, 132.0f * ui);
    hud_.text("TIME TRIAL", px + pw, y + 14.0f * ui, 11.0f * ui, kYellow, 2);
    auto row = [&](const char* label, float value, float yy, HudColor c) {
        hud_.text(label, px, yy, 10.5f * ui, kGrey);
        if (value > 0.0f) formatTime(value, t, sizeof(t));
        else std::snprintf(t, sizeof(t), "-:--.---");
        hudMono(t, px + pw, yy + 2.0f * ui, 16.0f * ui, c, 2);
    };
    row("RECORD LAP", game.records.bestLap, y + 44.0f * ui, r.newLapRecord ? kYellow : kWhite);
    row("RECORD RUN", game.records.bestRace, y + 72.0f * ui, r.newRaceRecord ? kYellow : kWhite);
    row("BEST LAP OF THIS RUN", me.bestLap, y + 100.0f * ui, kWhite);
}

// ---------------------------------------------------------------- speed, gear, tachometer
void App::hudGauges(float w, float h, float ui) {
    const Vehicle& car = game.car;
    const Vec2 c{w - 186.0f * ui, h - 186.0f * ui};
    const float R = 128.0f * ui;
    // dark disc behind the dial keeps it readable on a bright road
    {
        const int seg = 40;
        HudColor bg = hudRgb(0.015f, 0.022f, 0.035f, 0.46f);
        for (int i = 0; i < seg; ++i) {
            float a0 = kTwoPi * static_cast<float>(i) / seg, a1 = kTwoPi * static_cast<float>(i + 1) / seg;
            hud_.tri(c, c + Vec2{std::cos(a0), std::sin(a0)} * (R + 30.0f * ui), c + Vec2{std::cos(a1), std::sin(a1)} * (R + 30.0f * ui), bg);
        }
    }
    const float aMin = -2.30f, aMax = 2.30f, rpmMax = 8000.0f;
    auto ang = [&](float rpm) { return aMin + (aMax - aMin) * clampf(rpm / rpmMax, 0.0f, 1.0f); };
    const float redline = car.P.redlineRpm;
    hud_.arc(c, R, 9.0f * ui, aMin, ang(redline), hudRgb(1, 1, 1, 0.22f));
    hud_.arc(c, R, 9.0f * ui, ang(redline), aMax, hudRgb(1.0f, 0.16f, 0.12f, 0.85f));          // red zone
    const bool inRed = car.rpm >= redline - 60.0f;
    hud_.arc(c, R, 9.0f * ui, aMin, ang(car.rpm), inRed ? kRed : kWhite);
    for (int k = 0; k <= 8; ++k) {
        float a = ang(static_cast<float>(k) * 1000.0f);
        Vec2 d{std::sin(a), -std::cos(a)};
        hud_.line(c + d * (R - 19.0f * ui), c + d * (R - 8.0f * ui), 2.2f * ui, static_cast<float>(k) * 1000.0f >= redline ? kRed : kWhite);
        char num[4];
        std::snprintf(num, sizeof(num), "%d", k);
        Vec2 tp = c + d * (R - 34.0f * ui);
        hud_.text(num, tp.x, tp.y + 5.5f * ui, 11.0f * ui, static_cast<float>(k) * 1000.0f >= redline ? kRed : kGrey, 1);
    }
    {   // needle
        float a = ang(car.rpm);
        Vec2 d{std::sin(a), -std::cos(a)};
        hud_.line(c + d * (R * 0.52f), c + d * (R - 6.0f * ui), 3.2f * ui, hudRgb(1.0f, 0.42f, 0.16f));
    }
    char buf[32];
    int kmh = static_cast<int>(std::lround(car.speed() * 3.6f));
    std::snprintf(buf, sizeof(buf), "%d", kmh);
    hudMono(buf, c.x, c.y + 10.0f * ui, 44.0f * ui, kWhite, 1);
    hud_.text("KM/H", c.x, c.y + 36.0f * ui, 11.0f * ui, kGrey, 1);
    // gear
    const char* gear = "N";
    char g[2] = {0, 0};
    if (car.gear < 0) gear = "R";
    else if (car.gear >= 1) { g[0] = static_cast<char>('0' + car.gear); gear = g; }
    hud_.text(gear, c.x, c.y + 92.0f * ui, 30.0f * ui, kYellow, 1);
    // driver aids / handbrake lamps
    bool abs = false;
    for (const WheelState& ws : car.wheel) abs = abs || (ws.abs < 0.97f && car.brake > 0.2f);
    const float ly = c.y + 122.0f * ui;
    hud_.text("ABS", c.x - 58.0f * ui, ly, 10.0f * ui, abs ? kYellow : kDim, 1);
    hud_.text("TC", c.x - 8.0f * ui, ly, 10.0f * ui, car.tcFactor < 0.97f ? kYellow : kDim, 1);
    hud_.text("HANDBRAKE", c.x + 60.0f * ui, ly, 10.0f * ui, car.handbrake > 0.5f ? kRed : kDim, 1);
}

// ---------------------------------------------------------------- track map with one marker per car
void App::hudMap(float /*w*/, float h, float ui) {
    const float size = 224.0f * ui, x0 = 28.0f * ui, y0 = h - 28.0f * ui - size;
    hudPanel(x0, y0, size, size, 0.36f);
    const float m = 16.0f * ui, inner = size - 2.0f * m;
    Vec2 off{(1.0f - mapSize_.x * mapScale_) * 0.5f, (1.0f - mapSize_.y * mapScale_) * 0.5f};
    auto map = [&](Vec2 p) { return Vec2{x0 + m + ((p.x - mapMin_.x) * mapScale_ + off.x) * inner, y0 + m + ((p.y - mapMin_.y) * mapScale_ + off.y) * inner}; };
    std::vector<Vec2> pts;
    pts.reserve(mapPts_.size());
    for (Vec2 p : mapPts_) pts.push_back(map(p));
    // (minimum widths in pixels: at small window sizes the outline must not break up into dots)
    hud_.polyline(pts, std::max(7.0f * ui, 4.5f), hudRgb(0.0f, 0.0f, 0.0f, 0.60f), true);
    hud_.polyline(pts, std::max(3.2f * ui, 2.2f), hudRgb(0.93f, 0.94f, 0.96f, 0.96f), true);
    {   // start / finish mark
        const TrackSample& s0 = game.track.sample(0);
        Vec2 p = map({s0.pos.x, s0.pos.z});
        Vec2 n = normalize(Vec2{s0.right.x, s0.right.z});
        hud_.line(p - n * (7.0f * ui), p + n * (7.0f * ui), 3.0f * ui, kYellow);
    }
    // the rivals: discs in their body colours (drawn first, the player's marker stays on top)
    for (int i = game.carCount - 1; i >= 1; --i) {
        Vec2 p = map({poses_[i].pos.x, poses_[i].pos.z});
        const int seg = 14;
        auto disc = [&](float rad, HudColor col) {
            for (int k = 0; k < seg; ++k) {
                float a0 = kTwoPi * static_cast<float>(k) / seg, a1 = kTwoPi * static_cast<float>(k + 1) / seg;
                hud_.tri(p, p + Vec2{std::cos(a0), std::sin(a0)} * rad, p + Vec2{std::cos(a1), std::sin(a1)} * rad, col);
            }
        };
        disc(7.2f * ui, hudRgb(0.0f, 0.0f, 0.0f, 0.85f));
        disc(5.2f * ui, markerColor(game.cars[i].id));
    }
    // the player's car: an arrow pointing where the nose points
    Vec3 f = rotate(poses_[0].rot, {1, 0, 0});
    Vec2 d = normalize(Vec2{f.x, f.z});
    Vec2 n{-d.y, d.x};
    Vec2 p = map({poses_[0].pos.x, poses_[0].pos.z});
    auto arrow = [&](float k, HudColor col) {
        hud_.tri(p + d * (10.0f * ui * k), p - d * (6.5f * ui * k) + n * (6.0f * ui * k), p - d * (6.5f * ui * k) - n * (6.0f * ui * k), col);
    };
    arrow(1.55f, hudRgb(0.0f, 0.0f, 0.0f, 0.85f));
    arrow(1.18f, hudRgb(1.0f, 1.0f, 1.0f));
    arrow(0.82f, markerColor(kCarPlayer));
}

// ---------------------------------------------------------------- countdown, notices, hints
void App::hudMessages(float w, float h, float ui) {
    const RaceState& r = game.race;
    const DriverState& me = game.me;
    char buf[160], t[32];
    const float cx = w * 0.5f;
    if (r.phase == RacePhase::Countdown) {
        int n = (r.countdownTicks + kPhysicsHz - 1) / kPhysicsHz;
        float frac = static_cast<float>(r.countdownTicks % kPhysicsHz) / static_cast<float>(kPhysicsHz);   // 1 -> 0 within each second
        if (r.countdownTicks % kPhysicsHz == 0) frac = 1.0f;
        std::snprintf(buf, sizeof(buf), "%d", std::max(1, n));
        float size = (104.0f + 40.0f * frac * frac) * ui;
        hud_.text(buf, cx, h * 0.24f + size * 0.5f, size, n <= 1 ? kYellow : kWhite, 1, 0.6f, 1.0f);
        // controls
        const float pw = 1040.0f * ui, ph = 74.0f * ui, px = cx - pw * 0.5f, py = h - 118.0f * ui;
        {   // which reflection path is running; a request for ray tracing that could not be honoured is said plainly
            const RtDecision& rd = renderer.rtDecision;
            if (rd.warn) {
                const float wh = 58.0f * ui, wy = py - wh - 10.0f * ui;
                hudPanel(px, wy, pw, wh, 0.62f);
                hud_.text("WARNING: RAY TRACING WAS REQUESTED BUT IS NOT AVAILABLE - RASTER REFLECTIONS ARE USED", cx, wy + 24.0f * ui, 13.0f * ui, kYellow, 1);
                std::snprintf(buf, sizeof(buf), "%.120s", rd.reason.c_str());
                hud_.text(buf, cx, wy + 46.0f * ui, 11.5f * ui, kWhite, 1);
            } else {
                hud_.text(renderer.rayTracing() ? "REFLECTIONS: HARDWARE RAY TRACING (RAY QUERIES)" : "REFLECTIONS: RASTER (CAR PROBES AND MIRRORED PUDDLE CAMERA)", cx, py - 14.0f * ui, 11.5f * ui, kGrey, 1);
            }
        }
        hudPanel(px, py, pw, ph);
        hud_.text("W THROTTLE    S BRAKE / REVERSE    A D STEER    SPACE HANDBRAKE    R BACK TO THE TRACK (+3 S)", cx, py + 29.0f * ui, 12.5f * ui, kWhite, 1);
        hud_.text("C CAMERA    ENTER RESTART    ESC PAUSE / MENU    F3 DIAGNOSTICS    F5 SHADOWS    F6 PROBE RATE", cx, py + 56.0f * ui, 12.5f * ui, kGrey, 1);
        return;
    }
    if (r.goFlash > 0.0f) {
        float a = saturate(r.goFlash / 0.35f);
        HudColor c = kGreen;
        c.a = static_cast<uint8_t>(255.0f * a);
        hud_.text("GO!", cx, h * 0.24f + 52.0f * ui, 104.0f * ui, c, 1, 0.6f, 1.0f);
    }
    float y = h * 0.150f;
    if (me.wrongWay) {
        hud_.text("WRONG WAY", cx, y, 30.0f * ui, kRed, 1, 0.55f);
        hud_.text("THIS LAP DOES NOT COUNT. TURN AROUND OR PRESS R TO GO BACK TO THE TRACK (+3 S)", cx, y + 30.0f * ui, 14.0f * ui, kWhite, 1);
        y += 74.0f * ui;
    } else if (me.missedGate) {
        hud_.text("CHECKPOINT MISSED", cx, y, 30.0f * ui, kRed, 1, 0.55f);
        std::snprintf(buf, sizeof(buf), "THIS LAP DOES NOT COUNT. GO BACK TO CHECKPOINT %d OR PRESS R TO GO BACK TO THE TRACK (+3 S)", me.missedGateIndex + 1);
        hud_.text(buf, cx, y + 30.0f * ui, 14.0f * ui, kWhite, 1);
        y += 74.0f * ui;
    }
    if (me.penaltyFlash > 0.0f) {
        HudColor c = kRed;
        c.a = static_cast<uint8_t>(255.0f * saturate(me.penaltyFlash / 0.4f));
        hud_.text("PENALTY +3.0 S", cx, y + 6.0f * ui, 30.0f * ui, c, 1, 0.55f);
        y += 52.0f * ui;
    }
    if (lapFlash_ > 0.0f && me.lapsDone >= 1 && me.lapsDone < kLapsPerRace) {
        HudColor c = kWhite;
        c.a = static_cast<uint8_t>(255.0f * saturate(lapFlash_ / 0.5f));
        formatTime(me.lapTimes[me.lapsDone - 1], t, sizeof(t));
        std::snprintf(buf, sizeof(buf), "LAP %d: %s", me.lapsDone, t);
        hud_.text(buf, cx, y + 6.0f * ui, 28.0f * ui, c, 1, 0.5f);
        y += 40.0f * ui;
        if (r.newLapRecord) {
            HudColor cy = kYellow;
            cy.a = c.a;
            hud_.text("NEW LAP RECORD!", cx, y, 17.0f * ui, cy, 1);
            y += 30.0f * ui;
        }
    }
    // why the position changed (passes, cars put back on the track): small lines that fade after a few seconds
    for (const Notice& n : notices_) {
        if (n.left <= 0.0f) continue;
        HudColor c = n.color;
        c.a = static_cast<uint8_t>(255.0f * saturate(n.left / 0.6f));
        hud_.text(n.text, cx, y + 4.0f * ui, 15.0f * ui, c, 1, 0.5f);
        y += 26.0f * ui;
    }
}

// ---------------------------------------------------------------- race: live classification after the player's finish
void App::hudResults(float w, float h, float ui) {
    const RaceState& r = game.race;
    char buf[160], t[32];
    ResultRow rows[kMaxCars];
    game.classification(rows);
    int myPlace = 1;
    for (int i = 0; i < game.carCount; ++i)
        if (rows[i].car == 0) myPlace = rows[i].place;
    // notes: where the classification differs from the order on the road, say why
    std::string notes[3];
    int noteCount = 0;
    for (int i = 0; i < game.carCount && noteCount < 3; ++i) {
        const ResultRow& row = rows[i];
        if (row.finished && row.roadOrder > 0 && row.roadOrder != row.place) {
            std::snprintf(buf, sizeof(buf), "%s CROSSED THE LINE %s, CLASSIFIED %s: ELAPSED TIME PLUS PENALTIES DECIDES", driverName(game.cars[row.car].id), ordinal(row.roadOrder),
                          ordinal(row.place));
            notes[noteCount++] = buf;
        }
    }
    const float rowH = 40.0f * ui;
    const float pw = 940.0f * ui, ph = (248.0f + 34.0f * static_cast<float>(noteCount > 0 ? noteCount : 0)) * ui + rowH * static_cast<float>(game.carCount);
    const float px = (w - pw) * 0.5f, py = h * 0.115f;
    hudPanel(px, py, pw, ph, 0.70f);
    const float cx = w * 0.5f;
    std::snprintf(buf, sizeof(buf), "FINISH - YOU ARE %s OF %d", ordinal(myPlace), game.carCount);
    hud_.text(buf, cx, py + 50.0f * ui, 30.0f * ui, kYellow, 1, 0.55f);
    hud_.text(r.complete ? "FINAL CLASSIFICATION: ELAPSED TIME PLUS PENALTIES" : "LIVE CLASSIFICATION: ELAPSED TIME PLUS PENALTIES", cx, py + 80.0f * ui, 11.5f * ui, kGrey, 1);
    // columns
    const float cPos = px + 44.0f * ui, cName = px + 104.0f * ui, cBest = px + 430.0f * ui, cTotal = px + 610.0f * ui, cPen = px + 720.0f * ui, cGap = px + pw - 40.0f * ui;
    float y = py + 122.0f * ui;
    hud_.text("POS", cPos, y, 10.5f * ui, kGrey);
    hud_.text("DRIVER", cName, y, 10.5f * ui, kGrey);
    hud_.text("BEST LAP", cBest, y, 10.5f * ui, kGrey, 2);
    hud_.text("TOTAL", cTotal, y, 10.5f * ui, kGrey, 2);
    hud_.text("PENALTY", cPen, y, 10.5f * ui, kGrey, 2);
    hud_.text("GAP", cGap, y, 10.5f * ui, kGrey, 2);
    hud_.rect(px + 30.0f * ui, y + 9.0f * ui, pw - 60.0f * ui, 1.5f, hudRgb(1.0f, 1.0f, 1.0f, 0.25f));
    y += rowH;
    for (int i = 0; i < game.carCount; ++i) {
        const ResultRow& row = rows[i];
        const int id = game.cars[row.car].id;
        const bool me = row.car == 0;
        if (me) hud_.rect(px + 30.0f * ui, y - 27.0f * ui, pw - 60.0f * ui, 36.0f * ui, hudRgb(1.0f, 0.80f, 0.22f, 0.13f));
        const HudColor c = me ? kYellow : kWhite;
        if (row.finished) std::snprintf(buf, sizeof(buf), "%d", row.place);
        else std::snprintf(buf, sizeof(buf), "-");
        hudMono(buf, cPos + 8.0f * ui, y, 19.0f * ui, c, 0);
        hud_.rect(cName, y - 15.0f * ui, 15.0f * ui, 15.0f * ui, markerColor(id));
        hud_.text(driverName(id), cName + 26.0f * ui, y, 18.0f * ui, c);
        hud_.text(carModelName(id), cName + 138.0f * ui, y, 11.0f * ui, kGrey);
        if (row.bestLap > 0.0f) {
            formatTime(row.bestLap, t, sizeof(t));
            hudMono(t, cBest, y, 16.0f * ui, kWhite, 2);
        } else {
            hud_.text("-", cBest, y, 16.0f * ui, kDim, 2);
        }
        if (row.finished) {
            formatTime(row.total, t, sizeof(t));
            hudMono(t, cTotal, y, 18.0f * ui, c, 2);
        } else if (row.dnf) {
            hud_.text("DNF", cTotal, y, 17.0f * ui, kRed, 2);
        } else {
            std::snprintf(buf, sizeof(buf), "ON LAP %d/%d", std::min(row.lapsDone + 1, kLapsPerRace), kLapsPerRace);
            hud_.text(buf, cTotal, y, 13.0f * ui, kGrey, 2);
        }
        if (row.penalties > 0) {
            std::snprintf(buf, sizeof(buf), "+%d S", row.penalties * static_cast<int>(kRespawnPenalty));
            hudMono(buf, cPen, y, 15.0f * ui, kRed, 2);
        } else {
            hud_.text("-", cPen, y, 15.0f * ui, kDim, 2);
        }
        if (row.finished && row.place == 1) {
            hud_.text("WINNER", cGap, y, 12.0f * ui, kGreen, 2);
        } else if (row.finished) {
            std::snprintf(buf, sizeof(buf), "+%.3f", static_cast<double>(row.gap));
            hudMono(buf, cGap, y, 15.0f * ui, kWhite, 2);
        } else {
            hud_.text(row.dnf ? "NOT CLASSIFIED" : "RACING", cGap, y, 11.5f * ui, kDim, 2);
        }
        y += rowH;
    }
    y += 4.0f * ui;
    for (int i = 0; i < noteCount; ++i) {
        hud_.text(notes[i].c_str(), cx, y, 11.5f * ui, kWhite, 1);
        y += 30.0f * ui;
    }
    if (!r.complete) {
        std::snprintf(buf, sizeof(buf), "CARS STILL RACING HAVE %d S LEFT, THEN THEY ARE CLASSIFIED DNF. YOU DO NOT HAVE TO WAIT.", static_cast<int>(std::ceil(std::max(r.graceLeft, 0.0f))));
        hud_.text(buf, cx, y, 11.5f * ui, kGrey, 1);
    } else if (r.newLapRecord) {
        hud_.text("NEW LAP RECORD!", cx, y, 15.0f * ui, kYellow, 1);
    } else if (game.records.bestPlace > 0) {
        std::snprintf(buf, sizeof(buf), "BEST RACE RESULT SO FAR: %s", ordinal(game.records.bestPlace));
        hud_.text(buf, cx, y, 11.5f * ui, kGrey, 1);
    }
    hud_.text("ENTER - RESTART THE RACE        ESC - MENU / QUIT", cx, py + ph - 22.0f * ui, 14.0f * ui, kWhite, 1);
}

// ---------------------------------------------------------------- time trial: finish screen
void App::hudResultsTimeTrial(float w, float h, float ui) {
    const RaceState& r = game.race;
    const DriverState& me = game.me;
    char buf[96], t[32];
    const float pw = 600.0f * ui, ph = 372.0f * ui, px = (w - pw) * 0.5f, py = h * 0.17f;
    hudPanel(px, py, pw, ph, 0.62f);
    const float cx = w * 0.5f;
    hud_.text("FINISH", cx, py + 56.0f * ui, 38.0f * ui, kYellow, 1, 0.55f);
    hud_.text("TOTAL TIME", cx, py + 92.0f * ui, 11.0f * ui, kGrey, 1);
    formatTime(me.totalTime, t, sizeof(t));
    hudMono(t, cx, py + 146.0f * ui, 42.0f * ui, kWhite, 1);
    for (int i = 0; i < kLapsPerRace; ++i) {
        float yy = py + (186.0f + 34.0f * static_cast<float>(i)) * ui;
        std::snprintf(buf, sizeof(buf), "LAP %d", i + 1);
        hud_.text(buf, px + 120.0f * ui, yy, 17.0f * ui, kGrey);
        formatTime(me.lapTimes[i], t, sizeof(t));
        bool best = me.lapTimes[i] <= me.bestLap + 1e-4f;
        hudMono(t, px + pw - 190.0f * ui, yy, 19.0f * ui, best ? kGreen : kWhite, 2);
        if (best) hud_.text("BEST", px + pw - 176.0f * ui, yy, 11.0f * ui, kGreen);
    }
    float yy = py + 262.0f * ui;
    if (me.penaltiesTotal > 0) {
        std::snprintf(buf, sizeof(buf), "RESET PENALTIES: %d X %d S (INCLUDED IN THE TIMES)", me.penaltiesTotal, static_cast<int>(kRespawnPenalty));
        hud_.text(buf, cx, yy, 12.0f * ui, kRed, 1);
        yy += 26.0f * ui;
    }
    if (r.newRaceRecord) hud_.text("NEW RUN RECORD!", cx, yy + 4.0f * ui, 17.0f * ui, kYellow, 1);
    else if (r.newLapRecord) hud_.text("NEW LAP RECORD!", cx, yy + 4.0f * ui, 17.0f * ui, kYellow, 1);
    else {
        formatTime(game.records.bestRace, t, sizeof(t));
        std::snprintf(buf, sizeof(buf), "RECORD RUN %s", t);
        hud_.text(buf, cx, yy + 2.0f * ui, 14.0f * ui, kGrey, 1);
    }
    hud_.text("ENTER - NEW RUN        ESC - MENU / QUIT", cx, py + ph - 26.0f * ui, 14.0f * ui, kWhite, 1);
}

// ---------------------------------------------------------------- pause menu with the graphics option
void App::hudPause(float w, float h, float ui) {
    hud_.rect(0.0f, 0.0f, w, h, hudRgb(0.0f, 0.01f, 0.03f, 0.55f));
    const float pw = 860.0f * ui, ph = 640.0f * ui, px = (w - pw) * 0.5f, py = (h - ph) * 0.5f;
    hudPanel(px, py, pw, ph, 0.78f);
    const float cx = w * 0.5f;
    char buf[200];
    hud_.text("PAUSED", cx, py + 62.0f * ui, 38.0f * ui, kWhite, 1, 0.55f);
    const bool race = game.race.mode == RaceMode::Race;
    const RtDecision& rd = renderer.rtDecision;
    const char* reqName = rd.requested == RtRequest::Auto ? "AUTO" : (rd.requested == RtRequest::On ? "ON" : "OFF");
    std::snprintf(buf, sizeof(buf), "RAY-TRACED REFLECTIONS: %s", reqName);
    const char* items[4] = {"RESUME", race ? "RESTART THE RACE" : "RESTART THE RUN", buf, "QUIT"};
    for (int i = 0; i < 4; ++i) {
        float yy = py + (126.0f + 46.0f * static_cast<float>(i)) * ui;
        bool sel = i == menuIndex_;
        if (sel) {
            hud_.rect(px + 150.0f * ui, yy - 30.0f * ui, pw - 300.0f * ui, 42.0f * ui, hudRgb(1.0f, 0.80f, 0.22f, 0.16f));
            const float ax = px + 172.0f * ui, ay = yy - 9.0f * ui;
            hud_.tri({ax, ay - 9.0f * ui}, {ax + 13.0f * ui, ay}, {ax, ay + 9.0f * ui}, kYellow);
        }
        hud_.text(items[i], cx, yy, 21.0f * ui, sel ? kYellow : kWhite, 1);
    }
    // graphics: what was asked for, what is running, and why
    float y = py + 312.0f * ui;
    hud_.rect(px + 40.0f * ui, y - 22.0f * ui, pw - 80.0f * ui, 1.5f, hudRgb(1.0f, 1.0f, 1.0f, 0.18f));
    std::snprintf(buf, sizeof(buf), "REQUESTED: %s        ACTIVE: %s", reqName, renderer.rayTracing() ? "RAY TRACING (RAY QUERIES)" : "RASTER (PROBES + MIRRORED CAMERA)");
    hud_.text(buf, cx, y, 13.0f * ui, rd.warn ? kYellow : kGreen, 1);
    y += 24.0f * ui;
    std::string lines[3];
    std::string reason = rd.warn ? "WARNING: " + rd.reason : rd.reason;
    int n = wrapText(reason, 86, lines, 3);
    for (int i = 0; i < n; ++i) {
        hud_.text(lines[i].c_str(), cx, y, 11.0f * ui, rd.warn ? kYellow : kGrey, 1);
        y += 20.0f * ui;
    }
    if (!menuError_.empty()) {
        hud_.text(menuError_.c_str(), cx, y, 11.0f * ui, kRed, 1);
        y += 20.0f * ui;
    }
    hud_.text("W / S - SELECT     ENTER - CONFIRM     A / D - CHANGE THE REFLECTION MODE     ESC - RESUME", cx, py + 422.0f * ui, 11.5f * ui, kGrey, 1);
    hud_.rect(px + 40.0f * ui, py + 440.0f * ui, pw - 80.0f * ui, 1.5f, hudRgb(1.0f, 1.0f, 1.0f, 0.18f));
    static const char* help[] = {
        "W - THROTTLE          S - BRAKE, THEN REVERSE ONCE THE CAR HAS STOPPED",
        "A / D - STEERING      SPACE - HANDBRAKE (REAR AXLE)",
        "R - BACK TO THE TRACK BEHIND YOUR LAST VALID POSITION, PENALTY +3 S",
        "ENTER - RESTART       C - CAMERA: CHASE / HOOD       F3 - DIAGNOSTICS",
        "F5 - SHADOW QUALITY   F6 - PROBE REFRESH RATE   F11 - FULL SCREEN",
        "THE ARROW KEYS WORK LIKE W A S D",
    };
    for (int i = 0; i < 6; ++i) hud_.text(help[i], cx, py + (470.0f + 27.0f * static_cast<float>(i)) * ui, 12.0f * ui, i < 4 ? kWhite : kGrey, 1);
}

// ---------------------------------------------------------------- F3 diagnostics
void App::hudDiagnostics(float w, float h, float ui) {
    (void)h;
    const Vehicle& car = game.car;
    const RaceState& r = game.race;
    const DriverState& me = game.me;
    const RenderStats& rs = renderer.stats;
    const float size = 11.5f * ui, lh = 21.0f * ui;
    const float pw = 900.0f * ui, x = (w - pw) * 0.5f, y0 = 206.0f * ui;
    const int lines = 19;
    hudPanel(x - 14.0f * ui, y0 - 8.0f * ui, pw + 28.0f * ui, lh * static_cast<float>(lines) + 22.0f * ui, 0.70f);
    float y = y0 + lh;
    char buf[240];
    auto line = [&](HudColor c = kWhite) {
        hud_.text(buf, x, y, size, c);
        y += lh;
    };
    if (fps_ > 0.0f) std::snprintf(buf, sizeof(buf), "FPS %.1f    FRAME %.2f MS (MAX %.2f MS IN 0.5 S)", static_cast<double>(fps_), static_cast<double>(frameMs_), static_cast<double>(frameMsMax_));
    else std::snprintf(buf, sizeof(buf), "FPS N/A (FIRST MEASUREMENT RUNNING)");
    line(kYellow);
    std::snprintf(buf, sizeof(buf), "PHYSICS: STEP 1/%d S, STEPS THIS FRAME %d, LOST STEPS %u, TICK %u", kPhysicsHz, game.stepsLastFrame(), game.lostSteps(), r.tick);
    line();
    std::snprintf(buf, sizeof(buf), "SPEED %.1f KM/H    RPM %.0f    GEAR %s%d    STEERING %+.1f DEG", static_cast<double>(car.speed() * 3.6f), static_cast<double>(car.rpm),
                  car.gear < 0 ? "R" : "", car.gear < 0 ? 0 : car.gear, static_cast<double>(car.steer * kRad2Deg));
    line();
    // per-wheel table: the water depth comes from the shared field, sampled under each contact patch
    const float cSurf = x + 62.0f * ui, cLoad = x + 300.0f * ui, cSlip = x + 372.0f * ui, cAng = x + 452.0f * ui, cTravel = x + 548.0f * ui, cWater = x + 652.0f * ui,
                cTyre = x + 742.0f * ui, cGrip = x + 822.0f * ui, cHydro = x + pw;
    hud_.text("WHEEL", x, y, size, kGrey);
    hud_.text("SURFACE", cSurf, y, size, kGrey);
    hud_.text("LOAD N", cLoad, y, size, kGrey, 2);
    hud_.text("SLIP", cSlip, y, size, kGrey, 2);
    hud_.text("ANGLE", cAng, y, size, kGrey, 2);
    hud_.text("TRAVEL MM", cTravel, y, size, kGrey, 2);
    hud_.text("WATER MM", cWater, y, size, kGrey, 2);
    hud_.text("TYRE WET", cTyre, y, size, kGrey, 2);
    hud_.text("GRIP", cGrip, y, size, kGrey, 2);
    hud_.text("AQUAPL.", cHydro, y, size, kGrey, 2);
    y += lh;
    static const char* names[4] = {"FL", "FR", "RL", "RR"};
    for (int i = 0; i < 4; ++i) {
        const WheelState& ws = car.wheel[i];
        float travel = (car.P.staticLength - ws.suspLen) * 1000.0f;
        hud_.text(names[i], x, y, size, kWhite);
        if (ws.contact) {
            hud_.text(surfaceLabel(ws.surface), cSurf, y, size, kWhite);
            std::snprintf(buf, sizeof(buf), "%.0f", static_cast<double>(ws.load));
            hudMono(buf, cLoad, y, size, kWhite, 2);
            std::snprintf(buf, sizeof(buf), "%.2f", static_cast<double>(ws.slipNorm));
            hudMono(buf, cSlip, y, size, ws.slipNorm > 1.0f ? kRed : kWhite, 2);
            std::snprintf(buf, sizeof(buf), "%+.1f", static_cast<double>(ws.slipAngle * kRad2Deg));
            hudMono(buf, cAng, y, size, kWhite, 2);
            std::snprintf(buf, sizeof(buf), "%.1f", static_cast<double>(ws.waterMm));
            hudMono(buf, cWater, y, size, ws.waterMm > 0.05f ? kYellow : kWhite, 2);
            std::snprintf(buf, sizeof(buf), "%.2f", static_cast<double>(ws.gripFactor));
            hudMono(buf, cGrip, y, size, ws.gripFactor < 0.95f ? kYellow : kWhite, 2);
            std::snprintf(buf, sizeof(buf), "%.0f%%", static_cast<double>(ws.hydro * 100.0f));
            hudMono(buf, cHydro, y, size, ws.hydro > 0.05f ? kRed : kWhite, 2);
        } else {
            hud_.text("IN THE AIR: NO LOAD, NO SPRAY", cSurf, y, size, kYellow);
        }
        std::snprintf(buf, sizeof(buf), "%+.0f", static_cast<double>(travel));
        hudMono(buf, cTravel, y, size, kWhite, 2);
        std::snprintf(buf, sizeof(buf), "%.2f", static_cast<double>(ws.tyreWet));
        hudMono(buf, cTyre, y, size, ws.tyreWet > 0.05f ? kYellow : kWhite, 2);
        y += lh;
    }
    std::snprintf(buf, sizeof(buf), "TYRE MARKS %u / %u QUADS (DAMP TRACKS %llu)    PARTICLES %zu / %zu (SPRAY %zu, MIST %zu, RINGS %zu)", skids_.quadCount(), SkidMarks::kCapacity,
                  static_cast<unsigned long long>(skids_.wetQuads), particles_.list.size(), Particles::kMax, particles_.count(4), particles_.count(6), particles_.count(5));
    line();
    const int gates = static_cast<int>(game.track.gates().size());
    const char* status = r.phase == RacePhase::Countdown ? "WAITING FOR THE START" : me.finished ? "FINISHED" : me.wrongWay ? "NOT COUNTING: WRONG WAY" : me.missedGate ? "NOT COUNTING: CHECKPOINT MISSED" : "VALID";
    std::snprintf(buf, sizeof(buf), "NEXT CHECKPOINT %d / %d    LAP %d/%d: %s    POSITION %d/%d    PROGRESS %.0f M", game.expectedGate() + 1, gates, game.currentLap(), kLapsPerRace, status, me.position,
                  game.carCount, static_cast<double>(me.progress));
    line();
    if (game.carCount > 1) {
        int n = std::snprintf(buf, sizeof(buf), "RIVALS:");
        for (int i = 1; i < game.carCount && n > 0 && n < static_cast<int>(sizeof(buf)); ++i)
            n += std::snprintf(buf + n, sizeof(buf) - static_cast<size_t>(n), "  %s %s %.0f KM/H P%d", driverName(game.cars[i].id), aiModeName(game.cars[i].ai.mode),
                               static_cast<double>(game.cars[i].car.speed() * 3.6f), game.cars[i].st.position);
        line(kGrey);
    } else {
        std::snprintf(buf, sizeof(buf), "RIVALS: NONE (TIME TRIAL)");
        line(kGrey);
    }
    const RtDecision& rd = renderer.rtDecision;
    std::snprintf(buf, sizeof(buf), "REFLECTIONS: REQUESTED %s, ACTIVE %s", rd.requested == RtRequest::Auto ? "AUTO" : (rd.requested == RtRequest::On ? "ON" : "OFF"),
                  renderer.rayTracing() ? "RAY TRACING (RAY QUERIES)" : "RASTER");
    line(rd.warn ? kYellow : kGreen);
    std::snprintf(buf, sizeof(buf), "%.110s", rd.reason.c_str());
    line(kGrey);
    if (renderer.rayTracing()) {
        if (rs.gpuAsMs >= 0.0f)
            std::snprintf(buf, sizeof(buf), "RT: %u INSTANCES, %u BOTTOM-LEVEL STRUCTURES, %.1f MB, TOP-LEVEL REBUILD %.2f MS, MAIN PASS WITH RAYS %.2f MS", rs.rtInstances, rs.rtBlas,
                          static_cast<double>(rs.rtMemoryBytes) / (1024.0 * 1024.0), static_cast<double>(rs.gpuAsMs), static_cast<double>(rs.gpuMainMs));
        else
            std::snprintf(buf, sizeof(buf), "RT: %u INSTANCES, %u BOTTOM-LEVEL STRUCTURES, %.1f MB, GPU TIMES N/A (NO TIMESTAMP QUERIES)", rs.rtInstances, rs.rtBlas,
                          static_cast<double>(rs.rtMemoryBytes) / (1024.0 * 1024.0));
    } else {
        if (rs.gpuReflectionMs >= 0.0f)
            std::snprintf(buf, sizeof(buf), "RASTER REFLECTIONS: %u PROBE FACE(S) THIS FRAME, PUDDLE MIRROR %s, REFLECTION PASSES %.2f MS", rs.cubeFaces, rs.planarActive ? "ON" : "OFF",
                          static_cast<double>(rs.gpuReflectionMs));
        else
            std::snprintf(buf, sizeof(buf), "RASTER REFLECTIONS: %u PROBE FACE(S) THIS FRAME, PUDDLE MIRROR %s, GPU TIMES N/A", rs.cubeFaces, rs.planarActive ? "ON" : "OFF");
    }
    line();
    if (rs.gpuFrameMs >= 0.0f)
        std::snprintf(buf, sizeof(buf), "DRAW: %u CALLS, %.2f M TRIANGLES    GPU FRAME %.2f MS    REFLECTION RESOLUTION %uX%u", rs.drawCalls, static_cast<double>(rs.triangles) * 1e-6,
                      static_cast<double>(rs.gpuFrameMs), renderer.reflectionWidth(), renderer.reflectionHeight());
    else
        std::snprintf(buf, sizeof(buf), "DRAW: %u CALLS, %.2f M TRIANGLES    GPU FRAME N/A    REFLECTION RESOLUTION %uX%u", rs.drawCalls, static_cast<double>(rs.triangles) * 1e-6,
                      renderer.reflectionWidth(), renderer.reflectionHeight());
    line();
    std::snprintf(buf, sizeof(buf), "SHADOWS 4 X %d PX    PROBES %d X %d PX    %.60s", renderer.settings.shadowRes, game.carCount, renderer.settings.cubeSize, gpu_->gpuName.c_str());
    line(kGrey);
    std::snprintf(buf, sizeof(buf), "%uX%u    %s    VALIDATION LAYERS: %s (%u MESSAGES)", renderer.width(), renderer.height(),
                  renderer.offscreen() ? "OFF-SCREEN" : Gpu::presentModeName(gpu_->swap.presentMode), gpu_->validationActive ? "ON" : "OFF", gpu_->validationMessages);
    line(kGrey);
}

// ---------------------------------------------------------------- benchmark overlay
void App::hudBenchmark(float w, float h, float ui) {
    (void)h;
    char buf[200];
    const float pw = 620.0f * ui, x = (w - pw) * 0.5f, y = 22.0f * ui;
    hudPanel(x - 14.0f * ui, y - 10.0f * ui, pw + 28.0f * ui, 112.0f * ui);
    hud_.text(cfg_.benchRace ? "BENCHMARK: FOUR-CAR RACE" : "BENCHMARK: SOLO FLY-BY", x, y + 22.0f * ui, 18.0f * ui, kYellow);
    if (benchStarted_) std::snprintf(buf, sizeof(buf), "MEASURING %.1f / %.0f S    FRAMES %zu", benchMeasured_, static_cast<double>(cfg_.benchSeconds), benchFrames_.size());
    else std::snprintf(buf, sizeof(buf), "WARM-UP %.1f / %.0f S (NOT COUNTED)", benchClock_, static_cast<double>(cfg_.benchWarmup));
    hud_.text(buf, x, y + 52.0f * ui, 13.0f * ui, kWhite);
    std::snprintf(buf, sizeof(buf), "FPS %.1f    %uX%u    %s    REFLECTIONS: %s", static_cast<double>(fps_), renderer.width(), renderer.height(),
                  renderer.offscreen() ? "OFF-SCREEN" : Gpu::presentModeName(gpu_->swap.presentMode), renderer.rayTracing() ? "RAY TRACING" : "RASTER");
    hud_.text(buf, x, y + 80.0f * ui, 13.0f * ui, kGrey);
}

}  // namespace hr
