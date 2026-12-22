#include "render/HudBuilder.h"
#include <sstream>
#include <iomanip>
#include <cmath>
#include <algorithm>

namespace sc {

namespace {

std::string formatTime(double seconds) {
    if (seconds < 0.0) seconds = 0.0;
    int mins = static_cast<int>(seconds / 60.0);
    double rem = seconds - mins * 60.0;
    int secs = static_cast<int>(rem);
    int cs = static_cast<int>((rem - secs) * 100.0);
    std::ostringstream oss;
    oss << std::setfill('0') << std::setw(2) << mins << ":"
        << std::setw(2) << secs << "." << std::setw(2) << cs;
    return oss.str();
}

std::string fmtF(float v, int prec = 1) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(prec) << v;
    return oss.str();
}

std::string toUpperAscii(std::string s) {
    for (char& c : s) {
        if (c >= 'a' && c <= 'z') c = static_cast<char>(c - 'a' + 'A');
    }
    return s;
}

Vec4 archetypeHudColor(CarArchetype a) {
    switch (a) {
        case CarArchetype::PlayerRed:         return {0.95f, 0.20f, 0.22f, 1.0f};
        case CarArchetype::BlueExpert:        return {0.28f, 0.62f, 1.00f, 1.0f};
        case CarArchetype::GreenIntermediate: return {0.24f, 0.88f, 0.44f, 1.0f};
        case CarArchetype::YellowRookie:      return {0.98f, 0.82f, 0.16f, 1.0f};
        default:                              return {0.95f, 0.95f, 0.95f, 1.0f};
    }
}

} // namespace

void HudBuilder::init(const FontAtlas& font, const Track& track) {
    font_ = &font;
    minimapPts_.clear();
    const auto& samps = track.samples();
    if (samps.empty()) return;

    mapMin_ = { 1e9f,  1e9f};
    mapMax_ = {-1e9f, -1e9f};
    for (const auto& s : samps) {
        mapMin_.x = std::min(mapMin_.x, s.pos.x);
        mapMin_.y = std::min(mapMin_.y, s.pos.z);
        mapMax_.x = std::max(mapMax_.x, s.pos.x);
        mapMax_.y = std::max(mapMax_.y, s.pos.z);
    }
    float span = std::max(mapMax_.x - mapMin_.x, mapMax_.y - mapMin_.y);
    mapScale_ = (span > 1.0f) ? (1.0f / span) : 1.0f;

    int step = std::max(1, static_cast<int>(samps.size()) / 140);
    for (size_t i = 0; i < samps.size(); i += static_cast<size_t>(step)) {
        float nx = (samps[i].pos.x - mapMin_.x) * mapScale_;
        float ny = 1.0f - (samps[i].pos.z - mapMin_.y) * mapScale_;
        minimapPts_.push_back({nx, ny});
    }
}

void HudBuilder::pushRect(std::vector<HudVertex>& out, float x, float y, float w, float h, const Vec4& col) const {
    HudVertex v0{x,     y,     0, 0, col.x, col.y, col.z, col.w, 0.0f};
    HudVertex v1{x + w, y,     0, 0, col.x, col.y, col.z, col.w, 0.0f};
    HudVertex v2{x + w, y + h, 0, 0, col.x, col.y, col.z, col.w, 0.0f};
    HudVertex v3{x,     y + h, 0, 0, col.x, col.y, col.z, col.w, 0.0f};
    out.push_back(v0); out.push_back(v1); out.push_back(v2);
    out.push_back(v0); out.push_back(v2); out.push_back(v3);
}

void HudBuilder::pushLine(std::vector<HudVertex>& out, Vec2 a, Vec2 b, float thickness, const Vec4& col) const {
    Vec2 d = b - a;
    float l = length(d);
    if (l < 1e-4f) return;
    Vec2 n = Vec2(-d.y, d.x) * (thickness * 0.5f / l);
    Vec2 p0 = a - n, p1 = a + n, p2 = b + n, p3 = b - n;
    HudVertex v0{p0.x, p0.y, 0, 0, col.x, col.y, col.z, col.w, 0.0f};
    HudVertex v1{p1.x, p1.y, 0, 0, col.x, col.y, col.z, col.w, 0.0f};
    HudVertex v2{p2.x, p2.y, 0, 0, col.x, col.y, col.z, col.w, 0.0f};
    HudVertex v3{p3.x, p3.y, 0, 0, col.x, col.y, col.z, col.w, 0.0f};
    out.push_back(v0); out.push_back(v1); out.push_back(v2);
    out.push_back(v0); out.push_back(v2); out.push_back(v3);
}

void HudBuilder::pushCircleArc(std::vector<HudVertex>& out, Vec2 center, float rInner, float rOuter,
                               float startAng, float endAng, int segs, const Vec4& col) const {
    for (int i = 0; i < segs; ++i) {
        float a0 = lerpf(startAng, endAng, static_cast<float>(i) / segs);
        float a1 = lerpf(startAng, endAng, static_cast<float>(i + 1) / segs);
        Vec2 d0{std::cos(a0), std::sin(a0)};
        Vec2 d1{std::cos(a1), std::sin(a1)};
        Vec2 p0 = center + d0 * rInner;
        Vec2 p1 = center + d0 * rOuter;
        Vec2 p2 = center + d1 * rOuter;
        Vec2 p3 = center + d1 * rInner;
        HudVertex v0{p0.x, p0.y, 0, 0, col.x, col.y, col.z, col.w, 0.0f};
        HudVertex v1{p1.x, p1.y, 0, 0, col.x, col.y, col.z, col.w, 0.0f};
        HudVertex v2{p2.x, p2.y, 0, 0, col.x, col.y, col.z, col.w, 0.0f};
        HudVertex v3{p3.x, p3.y, 0, 0, col.x, col.y, col.z, col.w, 0.0f};
        out.push_back(v0); out.push_back(v1); out.push_back(v2);
        out.push_back(v0); out.push_back(v2); out.push_back(v3);
    }
}

float HudBuilder::measureText(float fontSize, const std::string& utf8Text) const {
    if (!font_) return 0.0f;
    float w = 0.0f;
    size_t idx = 0;
    while (idx < utf8Text.size()) {
        uint32_t cp = nextUtf8Codepoint(utf8Text, idx);
        GlyphInfo g = font_->lookup(cp);
        w += g.advance * fontSize;
    }
    return w;
}

void HudBuilder::pushText(std::vector<HudVertex>& out, float x, float y, float fontSize,
                          const std::string& utf8Text, const Vec4& col, float alignFrac) const {
    if (!font_ || utf8Text.empty()) return;
    if (alignFrac > 0.0f) {
        x -= measureText(fontSize, utf8Text) * alignFrac;
    }
    float cellW = fontSize * 0.80f;
    float cellH = fontSize;
    size_t idx = 0;
    float cx = x;
    while (idx < utf8Text.size()) {
        uint32_t cp = nextUtf8Codepoint(utf8Text, idx);
        GlyphInfo g = font_->lookup(cp);
        if (cp != ' ') {
            HudVertex v0{cx,         y,         g.u0, g.v0, col.x, col.y, col.z, col.w, 1.0f};
            HudVertex v1{cx + cellW, y,         g.u1, g.v0, col.x, col.y, col.z, col.w, 1.0f};
            HudVertex v2{cx + cellW, y + cellH, g.u1, g.v1, col.x, col.y, col.z, col.w, 1.0f};
            HudVertex v3{cx,         y + cellH, g.u0, g.v1, col.x, col.y, col.z, col.w, 1.0f};
            out.push_back(v0); out.push_back(v1); out.push_back(v2);
            out.push_back(v0); out.push_back(v2); out.push_back(v3);
        }
        cx += g.advance * fontSize;
    }
}

void HudBuilder::build(const HudBuildContext& ctx,
                       const Track& track,
                       const VehiclePhysics& car,
                       const RaceManager& race,
                       const EffectsSystem& fx,
                       std::vector<HudVertex>& out) const {
    out.clear();
    const float W = ctx.screenW;
    const float H = ctx.screenH;
    const float sc = clampf(H / 1080.0f, 0.55f, 1.5f);

    const Vec4 glassDark(0.05f, 0.07f, 0.11f, 0.78f);
    const Vec4 glassBorder(0.92f, 0.94f, 0.98f, 0.18f);
    const Vec4 accentRed(0.92f, 0.16f, 0.20f, 1.0f);
    const Vec4 accentGold(0.98f, 0.76f, 0.22f, 1.0f);
    const Vec4 accentCyan(0.36f, 0.86f, 1.00f, 1.0f);
    const Vec4 accentGreen(0.36f, 0.94f, 0.52f, 1.0f);
    const Vec4 white(0.96f, 0.97f, 0.99f, 1.0f);
    const Vec4 muted(0.72f, 0.76f, 0.82f, 0.92f);

    const bool isRaceMode = (race.gameMode() == GameMode::Race && race.activeCarCount() > 1);

    // ========================================================================
    // 1. TOP-LEFT: Track Minimap with All 4 Color-Coded Markers & Player Arrow
    // ========================================================================
    const float mapBox = 188.0f * sc;
    const float pad = 22.0f * sc;
    pushRect(out, pad, pad, mapBox, mapBox, glassDark);
    pushRect(out, pad, pad, mapBox, 2.5f * sc, accentRed);

    if (minimapPts_.size() > 2) {
        float innerPad = 20.0f * sc;
        float drawSz = mapBox - innerPad * 2.0f;
        Vec2 mapOrig(pad + innerPad, pad + innerPad);

        for (size_t i = 0; i < minimapPts_.size(); ++i) {
            Vec2 a = mapOrig + minimapPts_[i] * drawSz;
            Vec2 b = mapOrig + minimapPts_[(i + 1) % minimapPts_.size()] * drawSz;
            pushLine(out, a, b, 6.2f * sc, {0.02f, 0.03f, 0.05f, 0.85f});
        }
        for (size_t i = 0; i < minimapPts_.size(); ++i) {
            Vec2 a = mapOrig + minimapPts_[i] * drawSz;
            Vec2 b = mapOrig + minimapPts_[(i + 1) % minimapPts_.size()] * drawSz;
            pushLine(out, a, b, 3.2f * sc, {0.82f, 0.86f, 0.92f, 0.90f});
        }

        Vec2 sf = mapOrig + minimapPts_[0] * drawSz;
        pushRect(out, sf.x - 5.0f * sc, sf.y - 2.0f * sc, 10.0f * sc, 4.0f * sc, accentGold);

        // Draw AI rival dots FIRST so Player arrow always reads cleanly on top!
        for (int ci = race.activeCarCount() - 1; ci >= 1; --ci) {
            const auto& rCar = race.car(ci);
            Vec3 rp = rCar.position();
            Vec2 pt = mapOrig + Vec2((rp.x - mapMin_.x) * mapScale_, 1.0f - (rp.z - mapMin_.y) * mapScale_) * drawSz;
            Vec4 col = archetypeHudColor(race.racer(ci).archetype);
            float rOut = 5.5f * sc;
            float rIn  = 3.8f * sc;
            pushRect(out, pt.x - rOut, pt.y - rOut, rOut * 2.0f, rOut * 2.0f, {0.03f, 0.04f, 0.06f, 0.95f});
            pushRect(out, pt.x - rIn,  pt.y - rIn,  rIn * 2.0f,  rIn * 2.0f,  col);
        }

        // Player Heading Triangle (crisp crimson arrow with white border)
        Vec3 cp = car.position();
        Vec3 cf = car.orientation().forward();
        Vec2 carPt = mapOrig + Vec2((cp.x - mapMin_.x) * mapScale_, 1.0f - (cp.z - mapMin_.y) * mapScale_) * drawSz;
        Vec2 dir2 = normalize(Vec2(cf.x, -cf.z));
        Vec2 rgt2(-dir2.y, dir2.x);
        Vec2 tip = carPt + dir2 * (9.5f * sc);
        Vec2 bl  = carPt - dir2 * (6.0f * sc) - rgt2 * (5.5f * sc);
        Vec2 br  = carPt - dir2 * (6.0f * sc) + rgt2 * (5.5f * sc);

        out.push_back({tip.x, tip.y, 0, 0, 1, 1, 1, 1, 0});
        out.push_back({bl.x,  bl.y,  0, 0, 1, 1, 1, 1, 0});
        out.push_back({br.x,  br.y,  0, 0, 1, 1, 1, 1, 0});
        Vec2 tipIn = carPt + dir2 * (7.2f * sc);
        Vec2 blIn  = carPt - dir2 * (4.2f * sc) - rgt2 * (3.8f * sc);
        Vec2 brIn  = carPt - dir2 * (4.2f * sc) + rgt2 * (3.8f * sc);
        out.push_back({tipIn.x, tipIn.y, 0, 0, accentRed.x, accentRed.y, accentRed.z, 1, 0});
        out.push_back({blIn.x,  blIn.y,  0, 0, accentRed.x, accentRed.y, accentRed.z, 1, 0});
        out.push_back({brIn.x,  brIn.y,  0, 0, accentRed.x, accentRed.y, accentRed.z, 1, 0});
    }
    pushText(out, pad + 10.0f * sc, pad + mapBox - 20.0f * sc, 13.0f * sc, "COSTA SOLARE", muted);

    // ========================================================================
    // 2. TOP-RIGHT: Live Position (4-Car Race), Lap, Timers, Gaps & Penalty
    // ========================================================================
    const float timeW = 356.0f * sc;
    const float baseH = isRaceMode ? 228.0f : 136.0f;
    const float timeH = (baseH + (race.totalPenalty() > 0.01 ? 24.0f : 0.0f)) * sc;
    const float tx = W - pad - timeW;
    const float ty = pad;

    pushRect(out, tx, ty, timeW, timeH, glassDark);
    pushRect(out, tx, ty, timeW, 2.5f * sc, accentGold);

    float rowY = ty + 11.0f * sc;
    if (isRaceMode) {
        std::string posStr = "P" + std::to_string(race.playerRank()) + "/" + std::to_string(race.activeCarCount());
        pushText(out, tx + 14.0f * sc, rowY - 2.0f * sc, 28.0f * sc, posStr, accentGold);
        std::string lapStr = "LAP " + std::to_string(race.currentLap()) + "/" + std::to_string(RaceManager::TOTAL_LAPS);
        pushText(out, tx + 114.0f * sc, rowY + 4.0f * sc, 18.0f * sc, lapStr, white);
        pushText(out, tx + timeW - 14.0f * sc, rowY, 23.0f * sc, formatTime(race.totalRaceTime()), white, 1.0f);
        rowY += 35.0f * sc;
    } else {
        std::string lapStr = "LAP " + std::to_string(race.currentLap()) + "/" + std::to_string(RaceManager::TOTAL_LAPS);
        pushText(out, tx + 14.0f * sc, rowY + 2.0f * sc, 19.0f * sc, lapStr, accentGold);
        pushText(out, tx + timeW - 14.0f * sc, rowY - 1.0f * sc, 23.0f * sc, formatTime(race.totalRaceTime()), white, 1.0f);
        rowY += 33.0f * sc;
    }

    pushRect(out, tx + 12.0f * sc, rowY, timeW - 24.0f * sc, 1.5f * sc, glassBorder);
    rowY += 7.0f * sc;

    pushText(out, tx + 14.0f * sc, rowY, 15.0f * sc, "CURRENT LAP", muted);
    pushText(out, tx + timeW - 14.0f * sc, rowY, 17.0f * sc, formatTime(race.currentLapTime()), white, 1.0f);
    rowY += 24.0f * sc;

    std::string bestLapTxt = race.hasBestValidLapThisRace() ? formatTime(race.bestValidLapThisRace()) : "--:--.--";
    pushText(out, tx + 14.0f * sc, rowY, 15.0f * sc, "BEST LAP", muted);
    pushText(out, tx + timeW - 14.0f * sc, rowY, 17.0f * sc, bestLapTxt, accentGreen, 1.0f);
    rowY += 24.0f * sc;

    std::string recTxt = race.record().hasBestRace ? formatTime(race.record().bestRaceTime) : "--:--.--";
    pushText(out, tx + 14.0f * sc, rowY, 15.0f * sc, isRaceMode ? "RACE RECORD" : "TT RECORD", muted);
    pushText(out, tx + timeW - 14.0f * sc, rowY, 17.0f * sc, recTxt, accentGold, 1.0f);
    rowY += 24.0f * sc;

    if (race.totalPenalty() > 0.01) {
        std::string penTxt = "+" + fmtF(static_cast<float>(race.totalPenalty()), 1) + "S";
        pushText(out, tx + 14.0f * sc, rowY, 15.0f * sc, "PENALTY", {1.0f, 0.45f, 0.20f, 1.0f});
        pushText(out, tx + timeW - 14.0f * sc, rowY, 17.0f * sc, penTxt, {1.0f, 0.50f, 0.22f, 1.0f}, 1.0f);
        rowY += 24.0f * sc;
    }

    // Live 4-Car Standing Order & Gaps
    if (isRaceMode) {
        pushRect(out, tx + 12.0f * sc, rowY, timeW - 24.0f * sc, 1.5f * sc, glassBorder);
        rowY += 6.0f * sc;
        const auto& order = race.standingsOrder();
        for (size_t i = 0; i < order.size() && i < 4; ++i) {
            int ci = order[i];
            const auto& r = race.racer(ci);
            Vec4 cCol = archetypeHudColor(r.archetype);
            if (r.isPlayer) {
                pushRect(out, tx + 10.0f * sc, rowY - 2.0f * sc, timeW - 20.0f * sc, 20.0f * sc, {0.92f, 0.16f, 0.20f, 0.22f});
            }
            pushRect(out, tx + 14.0f * sc, rowY + 3.0f * sc, 7.0f * sc, 11.0f * sc, cCol);
            std::string tag = "P" + std::to_string(i + 1) + " " + driverShortTag(r.archetype);
            pushText(out, tx + 28.0f * sc, rowY, 15.0f * sc, tag, r.isPlayer ? white : muted);

            std::string gapStr = (i == 0) ? "LEADER" : ("+" + fmtF(r.gapToLeaderSec, 1) + "S");
            if (r.totalPenalty > 0.01) gapStr += " [+" + fmtF(static_cast<float>(r.totalPenalty), 0) + "S]";
            pushText(out, tx + timeW - 14.0f * sc, rowY, 14.0f * sc, gapStr, i == 0 ? accentGold : muted, 1.0f);
            rowY += 21.0f * sc;
        }
    }

    // ========================================================================
    // 3. BOTTOM-RIGHT: Tachometer Arc, Large Speed (KM/H), Gear & Pedal Bars
    // ========================================================================
    const float clW = 280.0f * sc;
    const float clH = 178.0f * sc;
    const float cx = W - pad - clW;
    const float cy = H - pad - clH;

    pushRect(out, cx, cy, clW, clH, glassDark);
    pushRect(out, cx, cy + clH - 3.0f * sc, clW, 3.0f * sc, accentRed);

    Vec2 arcCenter(cx + 128.0f * sc, cy + 124.0f * sc);
    float rIn = 74.0f * sc;
    float rOut = 96.0f * sc;
    float startA = 195.0f * DEG2RAD;
    float endA   = 355.0f * DEG2RAD;
    float rpmFrac = saturate((car.engineRpm() - 600.0f) / (car.params().redlineRpm - 600.0f));
    float redlineFrac = (7000.0f - 600.0f) / (car.params().redlineRpm - 600.0f);

    pushCircleArc(out, arcCenter, rIn, rOut, startA, endA, 32, {0.16f, 0.19f, 0.25f, 0.85f});
    pushCircleArc(out, arcCenter, rIn, rOut, lerpf(startA, endA, redlineFrac), endA, 8, {0.55f, 0.08f, 0.10f, 0.65f});
    if (rpmFrac > 0.01f) {
        int segs = 28;
        for (int i = 0; i < segs; ++i) {
            float f0 = static_cast<float>(i) / segs;
            float f1 = static_cast<float>(i + 1) / segs;
            if (f0 >= rpmFrac) break;
            float clippedF1 = std::min(f1, rpmFrac);
            Vec4 segCol = white;
            if (f0 >= redlineFrac) segCol = accentRed;
            else if (f0 >= 0.72f) segCol = accentGold;
            pushCircleArc(out, arcCenter, rIn + 1.5f * sc, rOut - 1.5f * sc,
                          lerpf(startA, endA, f0), lerpf(startA, endA, clippedF1), 1, segCol);
        }
    }

    int kmh = static_cast<int>(std::round(car.speedKmh()));
    pushText(out, cx + 128.0f * sc, cy + 68.0f * sc, 54.0f * sc, std::to_string(kmh), white, 0.5f);
    pushText(out, cx + 128.0f * sc, cy + 124.0f * sc, 15.0f * sc, "KM/H", muted, 0.5f);

    std::string gearStr = (car.gear() == 0) ? "R" : std::to_string(car.gear());
    Vec4 gearCol = (car.gear() == 0) ? Vec4(0.95f, 0.85f, 0.25f, 1.0f) : (rpmFrac > redlineFrac ? accentRed : accentGold);
    pushRect(out, cx + 216.0f * sc, cy + 20.0f * sc, 48.0f * sc, 58.0f * sc, {0.10f, 0.13f, 0.18f, 0.92f});
    pushText(out, cx + 240.0f * sc, cy + 26.0f * sc, 42.0f * sc, gearStr, gearCol, 0.5f);

    float barBaseY = cy + 154.0f * sc;
    float barMaxH  = 58.0f * sc;
    float barW = 11.0f * sc;
    auto drawBar = [&](float bx, float val, const Vec4& c) {
        pushRect(out, bx, barBaseY - barMaxH, barW, barMaxH, {0.14f, 0.16f, 0.22f, 0.8f});
        float h = barMaxH * saturate(val);
        if (h > 1.0f) pushRect(out, bx, barBaseY - h, barW, h, c);
    };
    drawBar(cx + 216.0f * sc, car.throttleActual(), {0.22f, 0.88f, 0.42f, 1.0f});
    drawBar(cx + 232.0f * sc, car.brakeActual(),    {0.94f, 0.20f, 0.22f, 1.0f});
    drawBar(cx + 248.0f * sc, car.handbrakeActive() ? 1.0f : 0.0f, accentGold);

    pushText(out, cx + 14.0f * sc, cy + 150.0f * sc, 14.0f * sc,
             std::to_string(static_cast<int>(car.engineRpm())) + " RPM", muted);

    // ========================================================================
    // 4. CENTER-TOP: Countdown, Wrong-Way/Invalid Notice, Benchmark Banner
    // ========================================================================
    if (ctx.benchmarkMode) {
        float bw = 540.0f * sc, bh = 62.0f * sc;
        pushRect(out, (W - bw) * 0.5f, pad, bw, bh, glassDark);
        pushRect(out, (W - bw) * 0.5f, pad, bw * saturate(ctx.benchmarkProgress), 4.0f * sc, accentGold);
        std::string modeTag = (ctx.gfxSettings.rtEffective == RtEffectiveMode::HardwareRT) ? "HARDWARE RT" : "RASTER";
        pushText(out, W * 0.5f, pad + 11.0f * sc, 19.0f * sc,
                 "RACE BENCHMARK [" + modeTag + "]  " + fmtF(ctx.fps, 1) + " FPS (" + fmtF(ctx.frameMs, 2) + " MS)", white, 0.5f);
        pushText(out, W * 0.5f, pad + 37.0f * sc, 13.0f * sc,
                 toUpperAscii(ctx.gpuName) + " | " + toUpperAscii(ctx.presentMode), muted, 0.5f);
    } else if (race.state() == RaceState::Countdown) {
        int num = static_cast<int>(std::ceil(race.countdownTimer()));
        std::string cdText = (num >= 1 && num <= 3) ? std::to_string(num) : "3";
        Vec4 cdCol = (num == 1) ? accentGold : accentRed;
        float box = 112.0f * sc;
        pushRect(out, (W - box) * 0.5f, H * 0.27f, box, box, glassDark);
        pushRect(out, (W - box) * 0.5f, H * 0.27f + box - 4.0f * sc, box, 4.0f * sc, cdCol);
        pushText(out, W * 0.5f, H * 0.27f + 18.0f * sc, 74.0f * sc, cdText, cdCol, 0.5f);
    } else if (race.goBannerTimer() > 0.0f) {
        float bw = 200.0f * sc, bh = 86.0f * sc;
        pushRect(out, (W - bw) * 0.5f, H * 0.27f, bw, bh, {0.06f, 0.18f, 0.10f, 0.82f});
        pushText(out, W * 0.5f, H * 0.27f + 12.0f * sc, 62.0f * sc, "GO!", accentGreen, 0.5f);
    }

    if (!ctx.benchmarkMode && race.noticeReason() != LapInvalidReason::None && race.state() == RaceState::Racing) {
        float nw = 680.0f * sc, nh = 74.0f * sc;
        float nx = (W - nw) * 0.5f, ny = H * 0.11f;
        pushRect(out, nx, ny, nw, nh, {0.22f, 0.04f, 0.05f, 0.88f});
        pushRect(out, nx, ny, nw, 3.0f * sc, accentRed);
        pushText(out, W * 0.5f, ny + 12.0f * sc, 20.0f * sc, toUpperAscii(race.noticeText()), {1.0f, 0.90f, 0.88f, 1.0f}, 0.5f);
        pushText(out, W * 0.5f, ny + 44.0f * sc, 15.0f * sc, toUpperAscii(race.noticeHint()), accentGold, 0.5f);
    }

    // ========================================================================
    // 5. CONTROLS HINT (Visible during Countdown & Pause — never blocks road!)
    // ========================================================================
    if (!ctx.benchmarkMode && (race.state() == RaceState::Countdown || race.state() == RaceState::Paused)) {
        float hw = 820.0f * sc, hh = 56.0f * sc;
        float hx = pad, hy = H - pad - hh;
        pushRect(out, hx, hy, hw, hh, glassDark);
        pushText(out, hx + 14.0f * sc, hy + 8.0f * sc, 14.5f * sc,
                 "W THROTTLE   S BRAKE/REVERSE   A/D STEER   SPACE HANDBRAKE   R RESET (+3.0S)", white);
        pushText(out, hx + 14.0f * sc, hy + 32.0f * sc, 13.5f * sc,
                 "C CAMERA   F3 DIAGNOSTICS   ENTER RESTART   ESC PAUSE/GRAPHICS   F5 SHADOWS   F6 REFL", muted);
    }

    // ========================================================================
    // 6. FINISH RESULTS TABLE (4-Car Race Table or Solo Time Trial Summary)
    // ========================================================================
    if (!ctx.benchmarkMode && race.state() == RaceState::Finished) {
        if (isRaceMode) {
            float fw = 940.0f * sc, fh = 390.0f * sc;
            float fx0 = (W - fw) * 0.5f, fy0 = (H - fh) * 0.44f;
            pushRect(out, fx0, fy0, fw, fh, {0.04f, 0.06f, 0.10f, 0.90f});
            pushRect(out, fx0, fy0, fw, 4.0f * sc, accentGold);

            std::string title = "RACE FINISHED - P" + std::to_string(race.playerRank()) + " / " + std::to_string(race.activeCarCount());
            pushText(out, W * 0.5f, fy0 + 20.0f * sc, 32.0f * sc, title, accentGold, 0.5f);
            if (race.isNewRaceRecord()) {
                pushText(out, W * 0.5f, fy0 + 58.0f * sc, 16.0f * sc, "NEW PERSONAL RACE RECORD!", accentGreen, 0.5f);
            } else if (!race.allCarsSettled()) {
                int rem = std::max(0, static_cast<int>(std::ceil(RaceManager::FINISH_WAIT_WINDOW - race.postFinishTimer())));
                pushText(out, W * 0.5f, fy0 + 58.0f * sc, 15.0f * sc,
                         "LIVE CLASSIFICATION - WAITING FOR REMAINING CARS (" + std::to_string(rem) + "S)", accentCyan, 0.5f);
            } else {
                pushText(out, W * 0.5f, fy0 + 58.0f * sc, 15.0f * sc, "FINAL OFFICIAL CLASSIFICATION", muted, 0.5f);
            }

            // Table columns
            float hy = fy0 + 92.0f * sc;
            float cPos = fx0 + 24.0f * sc;
            float cDrv = fx0 + 82.0f * sc;
            float cCar = fx0 + 300.0f * sc;
            float cBes = fx0 + 495.0f * sc;
            float cTot = fx0 + 640.0f * sc;
            float cPen = fx0 + 775.0f * sc;
            float cGap = fx0 + fw - 24.0f * sc;

            pushText(out, cPos, hy, 14.0f * sc, "POS", muted);
            pushText(out, cDrv, hy, 14.0f * sc, "DRIVER", muted);
            pushText(out, cCar, hy, 14.0f * sc, "VEHICLE", muted);
            pushText(out, cBes, hy, 14.0f * sc, "BEST LAP", muted);
            pushText(out, cTot, hy, 14.0f * sc, "TOTAL", muted);
            pushText(out, cPen, hy, 14.0f * sc, "PEN", muted);
            pushText(out, cGap, hy, 14.0f * sc, "GAP", muted, 1.0f);
            pushRect(out, fx0 + 20.0f * sc, hy + 22.0f * sc, fw - 40.0f * sc, 1.5f * sc, glassBorder);

            float ry = hy + 34.0f * sc;
            const auto& order = race.standingsOrder();
            double leaderTotal = 0.0;
            bool hasLeaderFinish = false;
            if (!order.empty() && race.racer(order[0]).finished) {
                leaderTotal = race.racer(order[0]).classifiedTotalTime;
                hasLeaderFinish = true;
            }

            bool anyPenaltyShift = false;
            for (size_t i = 0; i < order.size(); ++i) {
                const auto& r = race.racer(order[i]);
                if (r.penaltyChangedRank) anyPenaltyShift = true;
                Vec4 cCol = archetypeHudColor(r.archetype);
                if (r.isPlayer) {
                    pushRect(out, fx0 + 18.0f * sc, ry - 5.0f * sc, fw - 36.0f * sc, 34.0f * sc, {0.92f, 0.16f, 0.20f, 0.24f});
                }
                pushRect(out, fx0 + 18.0f * sc, ry, 5.0f * sc, 24.0f * sc, cCol);

                pushText(out, cPos + 8.0f * sc, ry + 3.0f * sc, 17.0f * sc, "P" + std::to_string(i + 1), i == 0 ? accentGold : white);
                pushText(out, cDrv, ry + 3.0f * sc, 16.0f * sc, driverDisplayName(r.archetype), r.isPlayer ? white : muted);
                pushText(out, cCar, ry + 3.0f * sc, 15.0f * sc, toUpperAscii(carModelName(r.archetype)), muted);
                pushText(out, cBes, ry + 3.0f * sc, 16.0f * sc,
                         r.hasBestValidLap ? formatTime(r.bestValidLap) : "--:--.--", accentGreen);

                std::string totStr = r.finished ? formatTime(r.classifiedTotalTime)
                                                : (r.dnf ? "DNF" : "RACING");
                pushText(out, cTot, ry + 3.0f * sc, 16.0f * sc, totStr, r.dnf ? accentRed : white);

                std::string penStr = (r.totalPenalty > 0.01)
                    ? ("+" + fmtF(static_cast<float>(r.totalPenalty), 1) + "S")
                    : "0.0S";
                pushText(out, cPen, ry + 3.0f * sc, 15.0f * sc, penStr,
                         r.totalPenalty > 0.01 ? Vec4(1.0f, 0.50f, 0.22f, 1.0f) : muted);

                std::string gapStr;
                if (r.dnf) gapStr = "DNF";
                else if (!r.finished) gapStr = "ON TRACK";
                else if (i == 0) gapStr = "WINNER";
                else if (hasLeaderFinish) gapStr = "+" + fmtF(static_cast<float>(r.classifiedTotalTime - leaderTotal), 2) + "S";
                else gapStr = "--";
                pushText(out, cGap, ry + 3.0f * sc, 16.0f * sc, gapStr, i == 0 ? accentGold : muted, 1.0f);

                ry += 44.0f * sc;
            }

            if (anyPenaltyShift) {
                pushText(out, W * 0.5f, fy0 + fh - 84.0f * sc, 14.5f * sc,
                         "NOTE: TIME PENALTIES AFFECTED FINAL CLASSIFICATION ORDER", {1.0f, 0.58f, 0.24f, 1.0f}, 0.5f);
            }

            pushRect(out, fx0 + 28.0f * sc, fy0 + fh - 56.0f * sc, fw - 56.0f * sc, 2.0f * sc, glassBorder);
            pushText(out, W * 0.5f, fy0 + fh - 40.0f * sc, 17.0f * sc,
                     "PRESS ENTER TO RACE AGAIN      ESC FOR PAUSE MENU", accentGold, 0.5f);
        } else {
            float fw = 540.0f * sc, fh = 330.0f * sc;
            float fx0 = (W - fw) * 0.5f, fy0 = (H - fh) * 0.44f;
            pushRect(out, fx0, fy0, fw, fh, {0.04f, 0.06f, 0.10f, 0.90f});
            pushRect(out, fx0, fy0, fw, 4.0f * sc, accentGold);

            pushText(out, W * 0.5f, fy0 + 22.0f * sc, 34.0f * sc, "TIME TRIAL FINISHED", accentGold, 0.5f);
            if (race.isNewRaceRecord()) {
                pushText(out, W * 0.5f, fy0 + 62.0f * sc, 17.0f * sc, "NEW TIME TRIAL RECORD!", accentGreen, 0.5f);
            }

            float ry = fy0 + 102.0f * sc;
            auto row = [&](const std::string& label, const std::string& val, const Vec4& vc) {
                pushText(out, fx0 + 36.0f * sc, ry, 19.0f * sc, label, muted);
                pushText(out, fx0 + fw - 36.0f * sc, ry, 21.0f * sc, val, vc, 1.0f);
                ry += 34.0f * sc;
            };
            row("TOTAL TIME", formatTime(race.playerDisplayTotalTime()), white);
            row("LAP 1", formatTime(race.lapTimes()[0]), white);
            row("LAP 2", formatTime(race.lapTimes()[1]), white);
            row("BEST VALID LAP",
                race.hasBestValidLapThisRace() ? formatTime(race.bestValidLapThisRace()) : "NONE (INVALID)",
                accentGreen);
            row("TRACK RECORD",
                race.record().hasBestRace ? formatTime(race.record().bestRaceTime) : "--:--.--",
                accentGold);

            pushRect(out, fx0 + 28.0f * sc, fy0 + fh - 56.0f * sc, fw - 56.0f * sc, 2.0f * sc, glassBorder);
            pushText(out, W * 0.5f, fy0 + fh - 40.0f * sc, 17.0f * sc,
                     "ENTER - TRY AGAIN      ESC - PAUSE MENU", accentGold, 0.5f);
        }
    }

    // ========================================================================
    // 7. PAUSE MENU & GRAPHICS / RT STATUS OVERLAY (ESC)
    // ========================================================================
    if (!ctx.benchmarkMode && race.state() == RaceState::Paused) {
        pushRect(out, 0, 0, W, H, {0.02f, 0.03f, 0.05f, 0.50f});
        if (!ctx.pauseGraphicsSubmenu) {
            float pw = 460.0f * sc, ph = 330.0f * sc;
            float px = (W - pw) * 0.5f, py = (H - ph) * 0.45f;
            pushRect(out, px, py, pw, ph, {0.05f, 0.07f, 0.12f, 0.94f});
            pushRect(out, px, py, pw, 4.0f * sc, accentRed);

            pushText(out, W * 0.5f, py + 22.0f * sc, 32.0f * sc, "PAUSED", white, 0.5f);

            const char* items[4] = {
                "RESUME RACE  [ESC]",
                "RESTART RACE  [ENTER]",
                "GRAPHICS / RT STATUS",
                "QUIT TO DESKTOP"
            };
            for (int i = 0; i < 4; ++i) {
                float iy = py + 82.0f * sc + i * 50.0f * sc;
                bool sel = (ctx.pauseSelection == i);
                pushRect(out, px + 32.0f * sc, iy, pw - 64.0f * sc, 40.0f * sc,
                         sel ? Vec4(0.82f, 0.14f, 0.18f, 0.94f) : Vec4(0.12f, 0.15f, 0.22f, 0.84f));
                pushText(out, W * 0.5f, iy + 10.0f * sc, 18.0f * sc, items[i], white, 0.5f);
            }
            pushText(out, W * 0.5f, py + ph - 26.0f * sc, 13.0f * sc,
                     "UP/DOWN OR W/S + ENTER TO SELECT", muted, 0.5f);
        } else {
            float pw = 860.0f * sc, ph = 390.0f * sc;
            float px = (W - pw) * 0.5f, py = (H - ph) * 0.45f;
            pushRect(out, px, py, pw, ph, {0.05f, 0.07f, 0.12f, 0.94f});
            pushRect(out, px, py, pw, 4.0f * sc, accentCyan);

            pushText(out, W * 0.5f, py + 20.0f * sc, 28.0f * sc, "GRAPHICS / RAY TRACING STATUS", white, 0.5f);

            float gy = py + 72.0f * sc;
            auto gRow = [&](const std::string& k, const std::string& v, const Vec4& vc) {
                pushText(out, px + 32.0f * sc, gy, 15.5f * sc, k, muted);
                pushText(out, px + pw - 32.0f * sc, gy, 15.5f * sc, v, vc, 1.0f);
                gy += 30.0f * sc;
            };

            const bool rtOn = (ctx.gfxSettings.rtEffective == RtEffectiveMode::HardwareRT);
            const char* shName = (ctx.gfxSettings.shadowQuality == ShadowQuality::High) ? "HIGH (2048)"
                               : (ctx.gfxSettings.shadowQuality == ShadowQuality::Medium ? "MEDIUM (1536)" : "LOW (1024)");

            gRow("GPU DEVICE", toUpperAscii(ctx.gpuName), white);
            gRow("RT REQUESTED (--rt)", rtRequestName(ctx.gfxSettings.rtRequested), accentGold);
            gRow("RT EFFECTIVE MODE", rtEffectiveName(ctx.gfxSettings.rtEffective), rtOn ? accentGreen : accentCyan);
            gRow("RT STATUS", toUpperAscii(ctx.gfxSettings.rtStatusReason), white);
            if (rtOn) {
                gRow("RT INTERNAL RESOLUTION",
                     std::to_string(ctx.rtDiag.internalWidth) + "X" + std::to_string(ctx.rtDiag.internalHeight) + " (HALF-RES)", accentCyan);
                gRow("RT TLAS INSTANCES",
                     std::to_string(ctx.rtDiag.totalInstanceCount) + " (" + std::to_string(ctx.rtDiag.dynamicInstanceCount) + " DYNAMIC)", white);
            } else {
                gRow("RASTER REFL BUDGET [F6]", std::to_string(ctx.gfxSettings.reflectionFacesPerFrame) + " FACES/FRAME + PLANAR WET", accentCyan);
            }
            gRow("SHADOW MAP QUALITY [F5]", shName, white);
            gRow("GAME MODE", isRaceMode ? "4-CAR RACE (2 LAPS)" : "SOLO TIME TRIAL (--TIME-TRIAL)", white);

            pushRect(out, px + 30.0f * sc, py + ph - 58.0f * sc, pw - 60.0f * sc, 2.0f * sc, glassBorder);
            pushText(out, W * 0.5f, py + ph - 40.0f * sc, 15.0f * sc,
                     "F5 CYCLE SHADOWS    F6 CYCLE RASTER BUDGET    ESC/ENTER BACK", accentGold, 0.5f);
        }
    }

    // ========================================================================
    // 8. F3 TELEMETRY & DIAGNOSTICS OVERLAY (RT + Per-Wheel Water Depth mm!)
    // ========================================================================
    if (ctx.showDiagnostics) {
        float dw = 640.0f * sc;
        float dh = 415.0f * sc;
        float dx = pad;
        float dy = pad + mapBox + 12.0f * sc;
        pushRect(out, dx, dy, dw, dh, {0.03f, 0.05f, 0.08f, 0.86f});
        pushRect(out, dx, dy, dw, 2.0f * sc, accentCyan);

        float ly = dy + 10.0f * sc;
        float lh = 19.0f * sc;
        float fs = 13.8f * sc;
        auto line = [&](const std::string& s, const Vec4& col = Vec4(0.96f, 0.97f, 0.99f, 1.0f)) {
            pushText(out, dx + 10.0f * sc, ly, fs, s, col);
            ly += lh;
        };

        const bool rtOn = (ctx.gfxSettings.rtEffective == RtEffectiveMode::HardwareRT);
        const char* shName = (ctx.gfxSettings.shadowQuality == ShadowQuality::High) ? "HIGH 2048"
                           : (ctx.gfxSettings.shadowQuality == ShadowQuality::Medium ? "MED 1536" : "LOW 1024");

        line("FPS: " + fmtF(ctx.fps, 1) + "  (" + fmtF(ctx.frameMs, 2) + " MS)  " +
             std::to_string(static_cast<int>(W)) + "X" + std::to_string(static_cast<int>(H)), accentCyan);
        line("GPU: " + toUpperAscii(ctx.gpuName) + " | " + toUpperAscii(ctx.presentMode), muted);
        line("RT REQ: " + std::string(rtRequestName(ctx.gfxSettings.rtRequested)) +
             "  EFF: " + std::string(rtEffectiveName(ctx.gfxSettings.rtEffective)),
             rtOn ? accentGreen : accentGold);
        line("RT INFO: " + toUpperAscii(ctx.gfxSettings.rtStatusReason), muted);
        if (rtOn) {
            line("RT RES: " + std::to_string(ctx.rtDiag.internalWidth) + "X" + std::to_string(ctx.rtDiag.internalHeight) +
                 "  TLAS INST: " + std::to_string(ctx.rtDiag.totalInstanceCount) +
                 "  AS: " + fmtF(ctx.rtDiag.asUpdateGpuMs, 2) + "MS  RT: " + fmtF(ctx.rtDiag.rtReflectGpuMs, 2) + "MS", accentCyan);
        } else {
            line("RASTER REFL: CUBE " + std::to_string(ctx.gfxSettings.reflectionFacesPerFrame) +
                 " FACES/F + PLANAR WET   SHADOWS [F5]: " + std::string(shName), accentGold);
        }

        line("PHYS STEPS/F: " + std::to_string(race.telemetry().physicsStepsLastFrame) +
             "  DROPPED: " + std::to_string(race.telemetry().droppedStepsTotal) +
             "  CONTACTS: " + std::to_string(race.telemetry().totalCarContacts));
        line("SPEED: " + fmtF(car.speedKmh(), 1) + " KM/H  RPM: " + std::to_string(static_cast<int>(car.engineRpm())) +
             "  GEAR: " + gearStr + "  POS: P" + std::to_string(race.playerRank()) + "/" + std::to_string(race.activeCarCount()));
        line("GATE: " + std::to_string(race.nextGateIndex()) + "/" + std::to_string(race.totalGates()) +
             "  LAP: " + std::string(race.isCurrentLapValid() ? "VALID" : "INVALID (CUT)") +
             "  SKIDS: " + std::to_string(fx.activeSkidQuads()) +
             "  FX: " + std::to_string(fx.activeParticles()) + " (SPRAY " + std::to_string(fx.telemetry().activeSprayParticles) + ")",
             race.isCurrentLapValid() ? accentGreen : accentRed);
        ly += 4.0f * sc;

        const char* wNames[4] = {"FL", "FR", "RL", "RR"};
        for (int i = 0; i < 4; ++i) {
            const auto& w = car.wheels()[static_cast<size_t>(i)];
            std::string surf = w.grounded ? toUpperAscii(surfaceName(w.surface)) : "AIR";
            std::string row = std::string(wNames[i]) + " " + surf +
                              "  W:" + fmtF(w.waterDepthMm, 1) + "MM" +
                              "  FZ:" + fmtF(w.normalLoad, 0) + "N" +
                              "  SLIP:" + fmtF(w.combinedSlip, 2) +
                              "  SUSP:" + fmtF(w.compression, 3) + "M";
            Vec4 wCol = !w.grounded ? accentGold : (w.waterDepthMm > 0.5f ? accentCyan : white);
            line(row, wCol);
        }

        TrackProjection pr = track.projectPoint(car.position());
        float centerW = track.evalWaterAt(pr.s, pr.lateral).depthMm;
        line("TRACK S: " + fmtF(pr.s, 1) + "M  LAT: " + fmtF(pr.lateral, 2) + "M  ROAD WATER: " +
             fmtF(centerW, 1) + "MM  GALLERY: " + (pr.sample.isGallery ? "YES" : "NO"), muted);
    }
}

} // namespace sc
