// Interface: race status, gauges, minimap, messages, results, pause menu and diagnostics.
#pragma once

#include <string>
#include <vector>

#include "gfx/renderer.hpp"
#include "sim/simulation.hpp"

namespace kromka {

enum class Align : std::uint8_t { Left, Center, Right };

struct MenuItem {
    std::string label;
    std::string value;  // empty means an ordinary command
};

struct DiagnosticsInfo {
    float fps{}, frameMs{}, cpuMs{};
    int physicsSteps{};
    std::uint64_t lostSteps{};
    std::uint32_t skids{}, particles{};
    std::string gpu, presentMode, reflections;
    gfx::FrameStats frame;
};

struct HudState {
    const Simulation* simulation{};
    float time{};
    bool paused{};
    int menuSelection{};
    std::span<const MenuItem> menu;
    std::span<const std::string> fallback;  // why ray tracing is not active: below the menu and in the diagnostics
    bool warn{};                            // for the first seconds the reason is shown in the race as well
    bool diagnostics{};
    DiagnosticsInfo info;
    bool capture{};  // captures run in fixed steps on an idle graphics card: times would say nothing about the game
    bool benchmark{};
    std::string benchmarkText;
};

class Hud {
public:
    explicit Hud(const Track& track);
    std::span<const gfx::HudItem> build(const HudState& state, std::uint32_t width, std::uint32_t height);
    void enterSector(double s, float time);  // flash of the sector name

private:
    void text(std::string_view text, Vec2 position, float size, Vec4 color, Align align = Align::Left, float weight = 0, float outline = 0.06f);
    void rect(Vec2 lo, Vec2 hi, Vec4 color, float radius = 6, float border = 0);
    void line(Vec2 a, Vec2 b, float thickness, Vec4 color);
    void arc(Vec2 center, float radius, float thickness, float from, float to, Vec4 color);
    void pointer(Vec2 center, float size, float angle, Vec4 color);
    void diamond(Vec2 center, float size, Vec4 color);
    // Marker of a rival: every car has its own shape, so the colours are not needed to tell them apart.
    void marker(std::size_t driver, Vec2 center, float size, float opacity = 1);

    void drawTiming(const Simulation& sim);
    void drawRaceStatus(const Simulation& sim);
    void drawInstruments(const Simulation& sim);
    void drawMap(const Simulation& sim);
    void drawNotice(const Simulation& sim);
    void drawCountdown(const Simulation& sim);
    void drawControls(float y, float opacity);
    void drawFinish(const Simulation& sim);
    void drawResults(const Simulation& sim);
    void drawPause(const HudState& state);
    void drawDiagnostics(const HudState& state);
    void drawSector(float time);
    void drawWarning(std::span<const std::string> lines);

    const Track& track_;
    std::vector<gfx::HudItem> items_;
    std::vector<Vec2> map_;      // normalised track points
    Vec2 mapOrigin_, mapSize_;
    float w_{}, h_{}, u_{1};     // screen size and the scale relative to 1080 rows
    float messageX_{}, messageY_{};  // centre and first free row for messages: they stack instead of covering each other
    std::string_view sector_;
    float sectorTime_{-100};
    float shownRpm_{};
};

std::string formatTime(double seconds);
std::vector<std::string> wrapText(std::string_view text, std::size_t columns);  // upper-case lines for the interface

}  // namespace kromka
