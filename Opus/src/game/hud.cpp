#include "game/hud.hpp"

#include <format>
#include <ranges>

#include "world/font.hpp"

namespace kromka {
namespace {

constexpr Vec4 kWhite{0.97f, 0.97f, 0.95f, 1};
constexpr Vec4 kDim{0.80f, 0.82f, 0.84f, 0.88f};
constexpr Vec4 kAccent{1.0f, 0.62f, 0.22f, 1};   // warm amber of the sunset
constexpr Vec4 kDanger{1.0f, 0.27f, 0.20f, 1};
constexpr Vec4 kGood{0.45f, 0.92f, 0.62f, 1};
constexpr Vec4 kPanel{0.02f, 0.03f, 0.045f, 0.52f};

constexpr Vec4 fade(Vec4 c, float a) { return {c.x, c.y, c.z, c.w * a}; }

// Interface colours of the drivers, brighter than the paint: the panels are dark.
constexpr std::array<Vec4, kCarCount> kDriverColors{{{1.0f, 0.27f, 0.20f, 1}, {0.28f, 0.58f, 1.0f, 1}, {0.22f, 0.86f, 0.46f, 1}, {1.0f, 0.84f, 0.14f, 1}}};

// Rounds before printing, so that a tiny negative value does not appear as "-0.0".
double tidy(double value, double step) {
    const double rounded = std::round(value / step) * step;
    return rounded == 0 ? 0.0 : rounded;
}

std::string ordinal(std::size_t place) { return std::format("{}{}", place, place == 1 ? "ST" : place == 2 ? "ND" : place == 3 ? "RD" : "TH"); }

constexpr std::array<std::string_view, kSurfaceCount> kSurfaceNames{"ASPHALT", "KERB", "GRAVEL", "GRASS", "CONCRETE"};

}  // namespace

std::string formatTime(double seconds) {
    const auto ms = std::int64_t(std::max(seconds, 0.0) * 1000 + 0.5);
    return std::format("{}:{:02}.{:03}", ms / 60000, ms / 1000 % 60, ms % 1000);
}

std::vector<std::string> wrapText(std::string_view text, std::size_t columns) {
    std::vector<std::string> lines;
    for (const auto part : std::views::split(text, ' ')) {
        std::string word(part.begin(), part.end());
        for (char& c : word)
            if (c >= 'a' && c <= 'z') c = char(c - 'a' + 'A');
        if (lines.empty() || lines.back().size() + 1 + word.size() > columns) lines.push_back(std::move(word));
        else lines.back() += " " + word;
    }
    return lines;
}

Hud::Hud(const Track& track) : track_(track) {
    Vec2 lo{1e9f, 1e9f}, hi{-1e9f, -1e9f};
    for (double s = 0; s < track.length(); s += 14) {
        const DVec3 p = track.frame(s).position;
        map_.push_back({float(p.x), float(p.z)});
        lo = {std::min(lo.x, map_.back().x), std::min(lo.y, map_.back().y)};
        hi = {std::max(hi.x, map_.back().x), std::max(hi.y, map_.back().y)};
    }
    mapOrigin_ = (lo + hi) * 0.5f;
    mapSize_ = hi - lo;
}

void Hud::enterSector(double s, float time) {
    const std::string_view name = track_.sectorName(s);
    if (name == sector_) return;
    sector_ = name;
    sectorTime_ = time;
}

// ---------------------------------------------------------------- primitives

void Hud::text(std::string_view string, Vec2 position, float size, Vec4 color, Align align, float weight, float outline) {
    const Font& font = Font::instance();
    const float scale = size / Font::kCapHeight;
    // A thicker stroke eats the gap between letters: tracking restores it. The distance field is normalised to twice the cell margin.
    const float tracking = 0.35f + 4 * Font::kMargin * weight;
    float glyphs = 0, x0 = position.x;
    font.layout(string, [&](const Glyph&, float) { ++glyphs; });
    if (align != Align::Left) x0 -= (font.measure(string) + tracking * std::max(glyphs - 1, 0.0f)) * scale * (align == Align::Center ? 0.5f : 1.0f);
    float index = 0;
    font.layout(string, [&](const Glyph& g, float x) {
        const Vec2 lo{x0 + (x + tracking * index++ - Font::kMargin) * scale, position.y - (13.0f + Font::kMargin) * scale};
        items_.push_back({{lo.x, lo.y, lo.x + g.cellWidth * scale, lo.y + g.cellHeight * scale}, {g.uvMin.x, g.uvMin.y, g.uvMax.x, g.uvMax.y}, color, {1, weight, outline, 0}});
    });
}

void Hud::rect(Vec2 lo, Vec2 hi, Vec4 color, float radius, float border) {
    items_.push_back({{lo.x - 1, lo.y - 1, hi.x + 1, hi.y + 1}, {radius * u_, 0, 0, 0}, color, {0, border * u_, 0, 0}});
}

void Hud::line(Vec2 a, Vec2 b, float thickness, Vec4 color) {
    const float r = thickness * 0.5f + 1.5f;
    items_.push_back({{std::min(a.x, b.x) - r, std::min(a.y, b.y) - r, std::max(a.x, b.x) + r, std::max(a.y, b.y) + r}, {a.x, a.y, b.x, b.y}, color, {2, thickness, 0, 0}});
}

void Hud::arc(Vec2 c, float radius, float thickness, float from, float to, Vec4 color) {
    const float r = radius + thickness + 2;
    items_.push_back({{c.x - r, c.y - r, c.x + r, c.y + r}, {c.x, c.y, radius, thickness}, color, {3, 0, from, to}});
}

void Hud::pointer(Vec2 c, float size, float angle, Vec4 color) {
    const float r = size * 1.6f + 2;
    items_.push_back({{c.x - r, c.y - r, c.x + r, c.y + r}, {c.x, c.y, size, angle}, color, {4, 0, 0, 0}});
}

void Hud::diamond(Vec2 c, float size, Vec4 color) {
    const float r = size + 2;
    items_.push_back({{c.x - r, c.y - r, c.x + r, c.y + r}, {c.x, c.y, size, 0}, color, {5, 0, 0, 0}});
}

void Hud::marker(std::size_t driver, Vec2 c, float size, float opacity) {
    const Vec4 color = fade(kDriverColors[driver], opacity), shade{0, 0, 0, 0.8f * opacity};
    const auto square = [&](float half, float radius, Vec4 fill) { rect(c - Vec2{half, half}, c + Vec2{half, half}, fill, radius); };
    switch (CarId(driver)) {
        case CarId::Merrow: pointer(c, size * 1.7f, 0, shade), pointer(c, size * 1.35f, 0, color); break;
        case CarId::Volna: square(size + 2 * u_, 100, shade), square(size, 100, color); break;  // disc
        case CarId::Sosna: square(size + 1 * u_, 1.5f, shade), square(size - 1 * u_, 1, color); break;
        case CarId::Iskra: diamond(c, size * 1.45f + 2.5f * u_, shade), diamond(c, size * 1.45f, color); break;
    }
}

// ---------------------------------------------------------------- layout

std::span<const gfx::HudItem> Hud::build(const HudState& state, std::uint32_t width, std::uint32_t height) {
    items_.clear();
    w_ = float(width);
    h_ = float(height);
    u_ = std::min(h_ / 1080.0f, w_ / 1500.0f);
    if (state.benchmark) {
        rect({24 * u_, 24 * u_}, {860 * u_, 78 * u_}, kPanel);
        text(state.benchmarkText, {44 * u_, 61 * u_}, 19 * u_, kWhite);
        if (state.diagnostics) drawDiagnostics(state);
        return items_;
    }
    const Simulation& sim = *state.simulation;
    if (sim.racing()) drawRaceStatus(sim);
    else drawTiming(sim);
    drawInstruments(sim);
    drawMap(sim);
    // Messages use the middle of the screen, or of the free space while the diagnostics panel is open.
    messageX_ = state.diagnostics ? (386 * u_ + w_ - 784 * u_) / 2 : w_ / 2;
    messageY_ = 20 * u_;
    if (!state.paused) {
        if (state.warn && !state.diagnostics) drawWarning(state.fallback);
        drawCountdown(sim);
        drawNotice(sim);
        drawSector(state.time);
        if (sim.race().phase() == RacePhase::Finished) sim.racing() ? drawResults(sim) : drawFinish(sim);
    }
    if (state.diagnostics) drawDiagnostics(state);
    if (state.paused) drawPause(state);
    return items_;
}

void Hud::drawTiming(const Simulation& sim) {
    const RaceSession& race = sim.race();
    const float x = 40 * u_;
    rect({x - 16 * u_, 28 * u_}, {x + 330 * u_, 208 * u_}, fade(kPanel, 0.75f), 10);
    text(std::format("LAP {}/{}", race.currentLap() + 1, RaceSession::kLapCount), {x, 66 * u_}, 21 * u_, kAccent, Align::Left, 0.02f);
    if (race.lapPenalty() > 0) text(std::format("PENALTY +{:.0f} S", race.lapPenalty()), {x + 300 * u_, 66 * u_}, 18 * u_, kDanger, Align::Right, 0.02f);
    text(formatTime(race.lapTime()), {x, 124 * u_}, 40 * u_, kWhite, Align::Left, 0.02f);
    const auto best = race.records().bestLap;
    text("RECORD", {x, 158 * u_}, 15 * u_, kDim);
    text(best ? formatTime(*best) : "—", {x + 300 * u_, 158 * u_}, 17 * u_, kWhite, Align::Right);
    const auto& laps = race.laps();
    text(laps.empty() ? "TOTAL" : "LAST LAP", {x, 188 * u_}, 15 * u_, kDim);
    text(laps.empty() ? formatTime(race.phase() == RacePhase::Countdown ? 0 : race.totalTime()) : formatTime(laps.back().time), {x + 300 * u_, 188 * u_}, 17 * u_, kWhite, Align::Right);
}

void Hud::drawRaceStatus(const Simulation& sim) {
    const RaceSession& race = sim.race();
    const Standings& standings = sim.standings();
    // At the finish the penalties are settled: the place is the one of the table, and the neighbours stand there as well.
    const bool finished = race.phase() == RacePhase::Finished;
    const std::size_t me = Simulation::kPlayer, count = sim.racers().size();
    std::size_t position = standings.positionOf(me);
    if (finished)
        for (const ClassificationRow& row : sim.classify())
            if (row.driver == me) position = row.place;
    const float x = 40 * u_, right = x + 306 * u_;
    rect({x - 16 * u_, 28 * u_}, {right + 16 * u_, (finished ? 192 : 278) * u_}, fade(kPanel, 0.85f), 10);

    text(std::to_string(position), {x, 94 * u_}, 46 * u_, kWhite, Align::Left, 0.05f);
    text(std::format("/{}", count), {x + 44 * u_, 94 * u_}, 26 * u_, kDim, Align::Left, 0.02f);
    text(std::format("LAP {}/{}", race.currentLap() + 1, RaceSession::kLapCount), {right, 68 * u_}, 20 * u_, kAccent, Align::Right, 0.02f);
    if (race.totalPenalty() > 0) text(std::format("PENALTY +{:.0f} S", race.totalPenalty()), {right, 95 * u_}, 16 * u_, kDanger, Align::Right, 0.02f);

    text(formatTime(race.holdOnGrid() ? 0 : race.elapsed()), {x, 146 * u_}, 32 * u_, kWhite, Align::Left, 0.02f);
    const auto best = race.bestLapThisRace();
    text("BEST LAP", {x, 176 * u_}, 13 * u_, kDim);
    text(best ? formatTime(*best) : "—", {right, 176 * u_}, 15 * u_, kWhite, Align::Right);

    if (finished) return;
    // Neighbours on the road with the time between them and the player.
    line({x, 192 * u_}, {right, 192 * u_}, 1.2f * u_, {1, 1, 1, 0.18f});
    const auto neighbour = [&](std::string_view label, std::size_t place, float y) {
        text(label, {x, y}, 13 * u_, kDim);
        if (place < 1 || place > count) {
            text("—", {right, y}, 15 * u_, kDim, Align::Right);
            return;
        }
        const std::size_t other = standings.order()[place - 1];
        const double gap = place < position ? standings.gap(other, me) : standings.gap(me, other);
        marker(other, {x + 96 * u_, y - 6 * u_}, 7 * u_);
        text(kCars[other].driver, {x + 116 * u_, y}, 15 * u_, kDriverColors[other], Align::Left, 0.02f);
        text(gap >= 0 && !race.holdOnGrid() ? std::format("{:.2f} S", gap) : "—", {right, y}, 15 * u_, kWhite, Align::Right);
    };
    neighbour("AHEAD", position - 1, 224 * u_);
    neighbour("BEHIND", position + 1, 256 * u_);
}

void Hud::drawInstruments(const Simulation& sim) {
    const Vehicle& car = sim.vehicle();
    const Vec2 c{w_ - 205 * u_, h_ - 178 * u_};
    const float r = 132 * u_, from = -radians(128.0f), sweep = radians(230.0f), top = 8000;
    shownRpm_ = lerp(shownRpm_, float(car.engineRpm()), 0.45f);
    const auto angleAt = [&](float rpm) { return from + sweep * saturate(rpm / top); };
    const auto redline = float(car.config().engine.redlineRpm);

    items_.push_back({{c.x - r * 1.25f, c.y - r * 1.25f, c.x + r * 1.25f, c.y + r * 1.25f}, {r * 1.25f, 0, 0, 0}, fade(kPanel, 0.85f), {0, 0, 0, 0}});
    arc(c, r, 11 * u_, from, angleAt(redline), {1, 1, 1, 0.16f});
    arc(c, r, 11 * u_, angleAt(redline), from + sweep, fade(kDanger, 0.45f));
    const bool hot = shownRpm_ > redline;
    arc(c, r, 11 * u_, from, angleAt(std::min(shownRpm_, redline)), kWhite);
    if (hot) arc(c, r, 11 * u_, angleAt(redline), angleAt(shownRpm_), kDanger);
    for (int k = 0; k <= 8; ++k) {
        const float a = angleAt(float(k) * 1000);
        const Vec2 d{std::sin(a), -std::cos(a)};
        line(c + d * (r - 13 * u_), c + d * (r - 21 * u_), 2.2f * u_, k >= 7 ? kDanger : kDim);
        text(std::to_string(k), c + d * (r - 36 * u_) + Vec2{0, 6 * u_}, 12 * u_, k >= 7 ? kDanger : kDim, Align::Center);
    }
    const int gear = car.state().gear;
    text(gear < 0 ? "R" : std::to_string(gear), {c.x, c.y - 37 * u_}, 32 * u_, hot ? kDanger : kAccent, Align::Center, 0.03f);
    const int kmh = int(std::abs(car.forwardSpeed()) * 3.6 + 0.5);
    text(std::to_string(kmh), {c.x, c.y + 42 * u_}, 56 * u_, kWhite, Align::Center, 0.03f);
    text("KM/H", {c.x, c.y + 70 * u_}, 14 * u_, kDim, Align::Center);
    if (car.state().handbrake > 0.3 && !sim.race().holdOnGrid()) text("HANDBRAKE", {c.x, c.y + 100 * u_}, 15 * u_, kDanger, Align::Center, 0.02f);
}

void Hud::drawMap(const Simulation& sim) {
    const float size = 218 * u_;
    const Vec2 c{38 * u_ + size * 0.5f, h_ - 48 * u_ - size * 0.5f};
    const float scale = size * 0.90f / std::max(mapSize_.x, mapSize_.y);
    const auto place = [&](const DVec3& p) { return Vec2{c.x + (float(p.x) - mapOrigin_.x) * scale, c.y + (float(p.z) - mapOrigin_.y) * scale}; };
    rect({c.x - size * 0.56f, c.y - size * 0.56f}, {c.x + size * 0.56f, c.y + size * 0.56f}, fade(kPanel, 0.62f), 12);
    for (const bool under : {true, false})
        for (std::size_t i = 0; i < map_.size(); ++i) {
            const Vec2 a = map_[i], b = map_[(i + 1) % map_.size()];
            line({c.x + (a.x - mapOrigin_.x) * scale, c.y + (a.y - mapOrigin_.y) * scale}, {c.x + (b.x - mapOrigin_.x) * scale, c.y + (b.y - mapOrigin_.y) * scale}, (under ? 8.0f : 3.8f) * u_,
                 under ? Vec4{0, 0, 0, 0.55f} : Vec4{0.92f, 0.93f, 0.94f, 0.95f});
        }
    const TrackFrame start = track_.frame(0);
    line(place(start.position - start.right * 26.0), place(start.position + start.right * 26.0), 3 * u_, kAccent);
    if (sim.race().phase() == RacePhase::Running) {
        const Gate& gate = track_.gates()[sim.race().nextGate()];
        const Vec2 g = place(gate.center);
        rect(g - Vec2{4 * u_, 4 * u_}, g + Vec2{4 * u_, 4 * u_}, sim.race().gateMissed() ? kDanger : fade(kAccent, 0.9f), 4);
    }
    const DVec3 forward = sim.vehicle().forward();
    const Vec2 car = place(sim.vehicle().state().position);
    const float angle = std::atan2(float(forward.x), float(-forward.z));
    pointer(car, 15.0f * u_, angle, sim.racing() ? kWhite : Vec4{0, 0, 0, 0.8f});
    pointer(car, 10.5f * u_, angle, kDanger);
    // Rivals lie above the large arrow. In a tight group every rival steps aside into its own lane next to the road, so all four markers stay visible.
    constexpr std::array<float, kCarCount> lanes{0, -1, 1, 2};  // positive: to the right of the driving direction, the inside of the circuit
    for (std::size_t i = sim.racers().size(); i-- > 1;) {
        const Racer& rival = sim.racers()[i];
        const Vec2 spot = place(rival.vehicle.state().position);
        float nearest = 1e9f;
        for (std::size_t k = 0; k < sim.racers().size(); ++k)
            if (k != i) nearest = std::min(nearest, length(place(sim.racers()[k].vehicle.state().position) - spot));
        const DVec3 right = track_.frame(rival.coord.s).right;
        const Vec2 aside = Vec2{float(right.x), float(right.z)} * (lanes[i] * 15 * u_ * (1 - smoothstep(9 * u_, 26 * u_, nearest)));
        const float opacity = rival.session.retired() ? 0.4f : 1.0f;
        if (length(aside) > 4 * u_) line(spot, spot + aside, 1.6f * u_, fade(kDriverColors[i], 0.8f * opacity));
        marker(i, spot + aside, 6.5f * u_, opacity);
    }
}

void Hud::drawNotice(const Simulation& sim) {
    const Notice& n = sim.race().notice();
    std::string title, hint;
    Vec4 color = kDanger;
    switch (n.kind) {
        case NoticeKind::None: return;
        case NoticeKind::MissedGate:
            title = std::format("GATE {} MISSED", n.gate + 1);
            hint = "THIS LAP WILL NOT COUNT. GO BACK TO IT OR PRESS R (+3 S)";
            break;
        case NoticeKind::LapRejected:
            title = "LAP NOT COUNTED";
            hint = std::format("NEXT GATE: {} OF {}. PASS ALL GATES IN ORDER OR PRESS R", n.gate + 1, Track::kGateCount);
            break;
        case NoticeKind::WrongWay:
            title = "WRONG WAY";
            hint = "TURN AROUND OR PRESS R (+3 S)";
            break;
        case NoticeKind::PenaltyReset:
            title = std::format("BACK ON TRACK: +{:.0f} S", n.value);
            color = kAccent;
            break;
        case NoticeKind::LapFinished:
            title = std::format("LAP {}", formatTime(n.value));
            color = kWhite;
            break;
        case NoticeKind::NewRecord:
            title = std::format("NEW RECORD {}", formatTime(n.value));
            color = kGood;
            break;
    }
    const float a = smoothstep(0.0f, 0.35f, float(n.timeLeft));
    const float width = std::max(Font::instance().measure(title) * 2.8f, Font::instance().measure(hint) * 1.6f) * u_ + 60 * u_;
    const float y = std::max(messageY_, 96 * u_);
    rect({messageX_ - width / 2, y}, {messageX_ + width / 2, y + (hint.empty() ? 66 : 98) * u_}, fade(kPanel, 1.25f * a), 10);
    text(title, {messageX_, y + 46 * u_}, 28 * u_, fade(color, a), Align::Center, 0.03f);
    if (!hint.empty()) text(hint, {messageX_, y + 80 * u_}, 16 * u_, fade(kWhite, a), Align::Center);
}

void Hud::drawCountdown(const Simulation& sim) {
    const RaceSession& race = sim.race();
    // Above the start arch: the first corner and the cars on the grid stay in view.
    const float middle = messageY_ + 98 * u_;
    if (race.phase() == RacePhase::Countdown) {
        const double left = race.countdownLeft();
        if (left <= RaceSession::kCountdown) {
            const int digit = std::clamp(int(std::ceil(left - 1e-6)), 1, 3);
            const float t = float(digit - left);  // 0..1 within a second
            const float size = lerp(150.0f, 124.0f, smoothstep(0.0f, 0.35f, t)) * u_;
            text(std::to_string(digit), {messageX_, middle + size * 0.36f}, size, fade(kWhite, 1 - smoothstep(0.80f, 1.0f, t)), Align::Center, 0.07f, 0.09f);
            messageY_ = middle + 90 * u_;
        }
        drawControls(h_ - 92 * u_, 1);
    } else if (race.phase() == RacePhase::Running && race.sinceStart() < 1.1) {
        const auto t = float(race.sinceStart());
        const float size = (128 + 24 * t) * u_;
        text("GO", {messageX_, middle + size * 0.36f}, size, fade(kGood, 1 - smoothstep(0.6f, 1.1f, t)), Align::Center, 0.08f, 0.09f);
        messageY_ = middle + 90 * u_;
        drawControls(h_ - 92 * u_, 1 - smoothstep(0.3f, 1.0f, t));
    }
}

void Hud::drawControls(float y, float opacity) {
    if (opacity <= 0) return;
    struct Hint {
        std::string_view key, action;
    };
    constexpr std::array<Hint, 8> hints{{{"W", "THROTTLE"}, {"S", "BRAKE / REVERSE"}, {"A D", "STEER"}, {"SPACE", "HANDBRAKE"}, {"R", "RECOVER"}, {"C", "CAMERA"}, {"ENTER", "RESTART"}, {"ESC", "PAUSE"}}};
    const Font& font = Font::instance();
    const float key = 1.45f * u_, label = 1.35f * u_, step = 44 * u_;
    const auto measure = [&](std::span<const Hint> row) {
        float width = 0;
        for (const Hint& h : row) width += font.measure(h.key) * key + 24 * u_ + font.measure(h.action) * label + 34 * u_;
        return width;
    };
    // In a narrow window one row would run into the map and the gauges: the hints use two rows.
    const std::span<const Hint> all = hints;
    const std::size_t rows = measure(all) > w_ - 680 * u_ ? 2 : 1, perRow = hints.size() / rows;
    float widest = 0;
    for (std::size_t r = 0; r < rows; ++r) widest = std::max(widest, measure(all.subspan(r * perRow, perRow)));
    y -= float(rows - 1) * step;
    rect({(w_ - widest) / 2 - 14 * u_, y - 30 * u_}, {(w_ + widest) / 2 + 12 * u_, y + float(rows - 1) * step + 22 * u_}, fade(kPanel, opacity), 10);
    for (std::size_t r = 0; r < rows; ++r, y += step) {
        const std::span<const Hint> row = all.subspan(r * perRow, perRow);
        float x = (w_ - measure(row)) / 2 + 10 * u_;
        for (const Hint& h : row) {
            const float width = font.measure(h.key) * key + 16 * u_;
            rect({x, y - 18 * u_}, {x + width, y + 10 * u_}, fade({0.95f, 0.95f, 0.93f, 0.16f}, opacity), 5);
            text(h.key, {x + width / 2, y + 3 * u_}, 14.5f * u_, fade(kAccent, opacity), Align::Center, 0.02f);
            x += width + 8 * u_;
            text(h.action, {x, y + 3 * u_}, 13.5f * u_, fade(kWhite, opacity));
            x += font.measure(h.action) * label + 34 * u_;
        }
    }
}

void Hud::drawSector(float time) {
    const float t = time - sectorTime_;
    if (t < 0 || t > 3.2f || sector_.empty()) return;
    const float a = smoothstep(0.0f, 0.4f, t) * (1 - smoothstep(2.4f, 3.2f, t));
    text(sector_, {w_ / 2, h_ - 132 * u_}, 22 * u_, fade(kWhite, a * 0.92f), Align::Center, 0.01f);
    line({w_ / 2 - 46 * u_ * a, h_ - 116 * u_}, {w_ / 2 + 46 * u_ * a, h_ - 116 * u_}, 2.5f * u_, fade(kAccent, a));
}

void Hud::drawWarning(std::span<const std::string> lines) {
    if (lines.empty()) return;
    const float size = 13 * u_, step = 22 * u_, height = 20 * u_ + step * float(lines.size());
    float width = 0;
    for (const std::string& line : lines) width = std::max(width, Font::instance().measure(line) * size / Font::kCapHeight * 1.08f);
    rect({messageX_ - width / 2 - 20 * u_, messageY_}, {messageX_ + width / 2 + 20 * u_, messageY_ + height}, fade(kPanel, 1.25f), 8);
    float y = messageY_ + 26 * u_;
    for (const std::string& line : lines) {
        text(line, {messageX_, y}, size, kAccent, Align::Center);
        y += step;
    }
    messageY_ += height + 12 * u_;
}

void Hud::drawFinish(const Simulation& sim) {
    const RaceSession& race = sim.race();
    const float a = smoothstep(0.0f, 0.5f, float(race.sinceStart() + race.totalPenalty() - race.totalTime()));
    const Vec2 lo{w_ / 2 - 300 * u_, h_ * 0.24f}, hi{w_ / 2 + 300 * u_, h_ * 0.24f + 372 * u_};
    rect(lo, hi, fade(kPanel, 1.5f * a), 16);
    float y = lo.y + 58 * u_;
    text("FINISH", {w_ / 2, y}, 26 * u_, fade(kAccent, a), Align::Center, 0.04f);
    y += 74 * u_;
    text(formatTime(race.totalTime()), {w_ / 2, y}, 54 * u_, fade(kWhite, a), Align::Center, 0.03f);
    if (race.raceRecord()) text("BEST RUN", {w_ / 2, y + 36 * u_}, 16 * u_, fade(kGood, a), Align::Center, 0.02f);
    y += 78 * u_;
    for (std::size_t i = 0; i < race.laps().size(); ++i) {
        const LapResult& lap = race.laps()[i];
        const bool best = lap.time == *race.bestLapThisRace();
        text(std::format("LAP {}", i + 1), {lo.x + 60 * u_, y}, 18 * u_, fade(kDim, a));
        text(formatTime(lap.time), {hi.x - 60 * u_, y}, 20 * u_, fade(best ? kGood : kWhite, a), Align::Right);
        if (lap.penalty > 0) text(std::format("+{:.0f} S PENALTY", lap.penalty), {w_ / 2 + 20 * u_, y}, 15 * u_, fade(kDanger, a), Align::Center);
        y += 36 * u_;
    }
    if (race.records().bestLap) {
        text("LAP RECORD", {lo.x + 60 * u_, y}, 18 * u_, fade(kDim, a));
        text(formatTime(*race.records().bestLap), {hi.x - 60 * u_, y}, 20 * u_, fade(kAccent, a), Align::Right);
    }
    text("ENTER: RUN AGAIN", {w_ / 2, hi.y - 26 * u_}, 18 * u_, fade(kWhite, a), Align::Center, 0.02f);
}

// Live classification: finishers by total time, the others in road order until they finish or run out of time.
void Hud::drawResults(const Simulation& sim) {
    using Status = ClassificationRow::Status;
    const std::vector<ClassificationRow> rows = sim.classify();
    const RaceSession& race = sim.race();
    const float a = smoothstep(0.0f, 0.5f, float(race.sinceStart() - race.elapsed()));
    std::vector<std::string> remarks;
    for (const ClassificationRow& r : rows)
        if (r.status == Status::Finished && r.place > r.roadPlace)
            remarks.push_back(std::format("{} CROSSED THE LINE {}, THE +{:.0f} S PENALTY MAKES IT {}", kCars[r.driver].driver, ordinal(r.roadPlace), r.penalty, ordinal(r.place)));
    const bool retired = std::ranges::any_of(rows, [](const ClassificationRow& r) { return r.status == Status::Retired; });
    if (retired) remarks.push_back(std::format("DNF: NOT AT THE FINISH WITHIN {:.0f} S AFTER THE PLAYER", Standings::kGraceTime));

    const float width = 1080 * u_, rowStep = 54 * u_, top = h_ * 0.17f;
    const float height = 184 * u_ + rowStep * float(rows.size()) + 28 * u_ * float(remarks.size()) + 44 * u_;
    const Vec2 lo{(w_ - width) / 2, top}, hi{(w_ + width) / 2, top + height};
    rect(lo, hi, fade({0.02f, 0.03f, 0.045f, 0.80f}, a), 16);
    const auto me = std::ranges::find(rows, Simulation::kPlayer, &ClassificationRow::driver);
    text(std::format("FINISH: {}", ordinal(me->place)), {lo.x + 48 * u_, lo.y + 62 * u_}, 30 * u_, fade(kAccent, a), Align::Left, 0.04f);
    const auto left = sim.graceLeft();
    const bool waiting = !sim.raceOver() && left && *left > 0;
    text(waiting ? std::format("OTHERS HAVE {:.0f} S LEFT", std::ceil(*left)) : "FINAL RESULT", {hi.x - 48 * u_, lo.y + 58 * u_}, 17 * u_, fade(kDim, a), Align::Right);

    const float cDriver = lo.x + 138 * u_, cBest = lo.x + 524 * u_, cTotal = lo.x + 706 * u_, cPenalty = lo.x + 858 * u_, cGap = hi.x - 48 * u_;
    float y = lo.y + 116 * u_;
    for (const auto& [label, x, align] : {std::tuple{"PLACE", lo.x + 48 * u_, Align::Left}, std::tuple{"DRIVER", cDriver, Align::Left}, std::tuple{"BEST LAP", cBest, Align::Right},
                                          std::tuple{"TOTAL", cTotal, Align::Right}, std::tuple{"PENALTY", cPenalty, Align::Right}, std::tuple{"GAP", cGap, Align::Right}})
        text(label, {x, y}, 13 * u_, fade(kDim, a), align);
    y += 14 * u_;
    for (const ClassificationRow& r : rows) {
        const bool own = r.driver == Simulation::kPlayer, finished = r.status == Status::Finished;
        if (own) rect({lo.x + 24 * u_, y}, {hi.x - 24 * u_, y + rowStep - 6 * u_}, fade({1.0f, 0.62f, 0.22f, 0.20f}, a), 8);
        const float base = y + 33 * u_;
        const Vec4 ink = fade(finished ? kWhite : kDim, a);
        text(r.status == Status::Retired ? "DNF" : std::to_string(r.place), {lo.x + 48 * u_, base}, r.status == Status::Retired ? 17 * u_ : 24 * u_, ink, Align::Left, 0.03f);
        marker(r.driver, {cDriver - 26 * u_, base - 8 * u_}, 8 * u_, a);
        text(kCars[r.driver].driver, {cDriver, base}, 19 * u_, fade(kDriverColors[r.driver], a), Align::Left, 0.02f);
        text(kCars[r.driver].name, {cDriver + 128 * u_, base}, 12.5f * u_, fade(kDim, a));
        text(r.bestLap ? formatTime(*r.bestLap) : "—", {cBest, base}, 18 * u_, ink, Align::Right);
        if (finished) {
            text(formatTime(r.total), {cTotal, base}, 18 * u_, ink, Align::Right, 0.02f);
            text(r.place == 1 ? "—" : std::format("+{:.3f}", r.gap), {cGap, base}, 18 * u_, ink, Align::Right);
        } else {
            text(r.status == Status::Retired ? "—" : std::format("ON LAP {}", std::min(r.laps + 1, RaceSession::kLapCount)), {cTotal, base}, 15 * u_, ink, Align::Right);
            text("—", {cGap, base}, 18 * u_, ink, Align::Right);
        }
        text(r.penalty > 0 ? std::format("+{:.0f} S", r.penalty) : "—", {cPenalty, base}, 18 * u_, r.penalty > 0 ? fade(kDanger, a) : ink, Align::Right);
        y += rowStep;
    }
    y += 26 * u_;
    for (const std::string& remark : remarks) {
        text(remark, {w_ / 2, y}, 14 * u_, fade(kAccent, a), Align::Center);
        y += 28 * u_;
    }
    text("ENTER: RACE AGAIN     ESC: MENU", {w_ / 2, hi.y - 22 * u_}, 16 * u_, fade(kWhite, a), Align::Center, 0.02f);
}

void Hud::drawPause(const HudState& state) {
    rect({-10, -10}, {w_ + 10, h_ + 10}, {0.01f, 0.015f, 0.03f, 0.50f}, 0);
    const float height = 150 * u_ + float(state.menu.size()) * 46 * u_ + float(state.fallback.size()) * 24 * u_;
    const Vec2 lo{w_ / 2 - 395 * u_, (h_ - height) / 2 - 30 * u_}, hi{w_ / 2 + 395 * u_, (h_ + height) / 2 - 30 * u_};
    rect(lo, hi, {0.02f, 0.03f, 0.045f, 0.82f}, 16);
    text("PAUSE", {w_ / 2, lo.y + 64 * u_}, 32 * u_, kAccent, Align::Center, 0.04f);
    float y = lo.y + 130 * u_;
    for (std::size_t i = 0; i < state.menu.size(); ++i) {
        const MenuItem& item = state.menu[i];
        const bool selected = int(i) == state.menuSelection;
        if (selected) rect({lo.x + 34 * u_, y - 28 * u_}, {hi.x - 34 * u_, y + 12 * u_}, {1.0f, 0.62f, 0.22f, 0.20f}, 8);
        if (item.value.empty()) text(item.label, {w_ / 2, y}, 20 * u_, selected ? kWhite : kDim, Align::Center, selected ? 0.03f : 0.0f);
        else {
            text(item.label, {lo.x + 60 * u_, y}, 18 * u_, selected ? kWhite : kDim);
            text(selected ? std::format("← {} →", item.value) : item.value, {hi.x - 60 * u_, y}, 18 * u_, selected ? kAccent : kDim, Align::Right);
        }
        y += 46 * u_;
    }
    y -= 8 * u_;
    for (const std::string& note : state.fallback) {
        text(note, {w_ / 2, y}, 12.5f * u_, kAccent, Align::Center);
        y += 24 * u_;
    }
    drawControls(h_ - 70 * u_, 1);
}

void Hud::drawDiagnostics(const HudState& state) {
    struct Row {
        std::vector<std::string> cells;  // a single cell is plain text, several cells belong to the table of the wheels
        Vec4 color;
    };
    const DiagnosticsInfo& d = state.info;
    std::vector<Row> rows;
    const auto add = [&](std::string s, Vec4 c = kWhite) { rows.push_back({{std::move(s)}, c}); };
    const bool timed = !state.capture;
    add(timed ? std::format("FPS {:.0f}   FRAME {:.2f} MS   CPU {:.2f} MS", d.fps, d.frameMs, d.cpuMs) : "CAPTURE IN FIXED STEPS OF 1/60 S, NO TIMES", kAccent);
    if (timed && d.frame.gpuTimesValid) {
        using gfx::GpuPass;
        const auto ms = [&](GpuPass pass) { return d.frame.pass(pass); };
        add(std::format("GPU {:.2f} MS: SHADOWS {:.2f}  DEPTH {:.2f}  REFL {:.2f}  SCENE {:.2f}  POST {:.2f}", d.frame.gpuMs, ms(GpuPass::Shadows), ms(GpuPass::Depth), ms(GpuPass::Reflections),
                        ms(GpuPass::Scene), ms(GpuPass::Post)));
    } else if (timed) {
        add("GPU: TIMING UNAVAILABLE");
    }
    add(std::format("{}   {}×{}   {}", d.gpu, d.frame.width, d.frame.height, d.presentMode), kDim);
    add(d.reflections, kAccent);
    for (const std::string& line : state.fallback) add(line, kAccent);
    if (d.frame.rayTraced) add(std::format("TRACED AT {}×{}   {} INSTANCES{}", d.frame.tracedWidth, d.frame.tracedHeight, d.frame.instances, timed ? std::format("   STRUCTURE UPDATE {:.2f} MS", d.frame.pass(gfx::GpuPass::Structures)) : ""));
    else add(std::format("CUBE MAP FACES {}   POOL MIRROR {}", d.frame.probeFaces, d.frame.mirror ? "ON" : "OFF"), kDim);
    add(std::format("DRAWS {}   TRIANGLES {:.2f} M", d.frame.draws, double(d.frame.triangles) * 1e-6), kDim);
    add(std::format("PHYSICS STEPS PER FRAME {}   LOST {}", d.physicsSteps, d.lostSteps));
    if (state.simulation && !state.benchmark) {
        const Simulation& sim = *state.simulation;
        const Vehicle& v = sim.vehicle();
        const std::string gear = v.state().gear < 0 ? "R" : std::to_string(v.state().gear);
        const double drift = v.forwardSpeed() < 0 ? wrapAngle(v.slipAngle() + kPi<double>) : v.slipAngle();  // in reverse the angle is measured from the tail
        add(std::format("V {:.1f} KM/H   {:.0f} RPM   GEAR {}   SLIDE {:.1f}°", v.forwardSpeed() * 3.6, v.engineRpm(), gear, tidy(degrees(drift), 0.1)));
        rows.push_back({{"WHEEL", "SURFACE", "LOAD N", "SLIP", "ANGLE", "TRAVEL MM", "WATER MM", "GRIP LOST"}, kDim});
        constexpr std::array names{"FL", "FR", "RL", "RR"};
        for (std::size_t i = 0; i < kWheelCount; ++i) {
            const WheelState& w = v.state().wheels[i];
            const std::string travel = std::format("{:+.0f}", tidy(w.compression * 1000, 1));
            if (w.contact)
                rows.push_back({{names[i], std::string(kSurfaceNames[std::size_t(w.surface)]), std::format("{:.0f}", w.load), std::format("{:+.2f}", tidy(w.slipLong, 0.01)),
                                 std::format("{:+.1f}°", tidy(degrees(std::atan(w.slipLat)), 0.1)), travel, std::format("{:.1f}", w.waterDepth * 1000), std::format("{:.0f} %", tidy(w.hydroplaning * 100, 1))},
                                w.slipIntensity > 1.2 ? kDanger : w.waterDepth > 0.0005 ? kDriverColors[1] : kWhite});
            else rows.push_back({{names[i], "AIRBORNE", "0", "—", "—", travel, "—", "—"}, kAccent});
        }
        add(std::format("S {:.0f} M   GATE {}/{}   {}", sim.coord().s, sim.race().nextGate() + 1, Track::kGateCount,
                        sim.race().phase() == RacePhase::Countdown ? "COUNTDOWN" : sim.race().phase() == RacePhase::Finished ? "FINISH" : sim.race().gateMissed() ? "GATE MISSED" : "LAP RUNNING"));
    }
    if (state.simulation && state.simulation->racing()) {
        constexpr std::array modes{"LINE", "FOLLOW", "PASS", "REVERSE", "REJOIN", "COOLDOWN"};
        const Simulation& sim = *state.simulation;
        for (std::size_t i = 1; i < sim.racers().size(); ++i) {
            const Racer& r = sim.racers()[i];
            const std::string_view mode = r.session.holdOnGrid() ? "GRID" : r.driver ? modes[std::size_t(r.driver->mode())] : "";
            add(std::format("{} ({}): {}   {:.0f} KM/H   S {:.0f} M   {:+.1f} M ACROSS", kCars[i].driver, r.driver ? r.driver->profile().name : "", mode, r.vehicle.forwardSpeed() * 3.6, r.coord.s, r.coord.lateral),
                kDriverColors[i]);
        }
    }
    add(std::format("MARKS {} / {}   PARTICLES {}", d.skids, gfx::kSkidCapacity, d.particles), kDim);

    constexpr std::array<float, 8> columns{0, 72, 250, 328, 416, 536, 646, 752};  // the first two are left edges, the others right edges
    const float size = 13 * u_, step = 22 * u_, margin = 18 * u_;
    float width = columns.back() * u_;
    for (const Row& row : rows)
        if (row.cells.size() == 1) width = std::max(width, Font::instance().measure(row.cells.front()) * size / Font::kCapHeight * 1.06f);
    const Vec2 lo{w_ - width - 2 * margin - 24 * u_, 24 * u_};
    rect(lo, {w_ - 24 * u_, lo.y + 24 * u_ + step * float(rows.size())}, {0.01f, 0.015f, 0.025f, 0.72f}, 8);
    float y = lo.y + 28 * u_;
    for (const Row& row : rows) {
        for (std::size_t i = 0; i < row.cells.size(); ++i) text(row.cells[i], {lo.x + margin + columns[i] * u_, y}, size, row.color, i < 2 ? Align::Left : Align::Right, 0.0f, 0);
        y += step;
    }
}

}  // namespace kromka
