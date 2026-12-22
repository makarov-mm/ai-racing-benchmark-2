// Plays a capture script: advances the deterministic simulation to given moments and saves pictures from given cameras.
// The same script in another reflection mode shows the same ticks, which the state fingerprints next to the pictures prove.
#pragma once

#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "game/session.hpp"

namespace kromka {

class Tour {
public:
    // script.txt in the output directory replaces the built-in list.
    // The last leadIn seconds before a picture are drawn frame by frame, so its exposure is that of the running game.
    // The picture itself is drawn settleFrames times, so that staggered reflections come to rest.
    Tour(std::filesystem::path directory, bool race, int settleFrames = 24, double leadIn = 1.5);

    // Runs commands until a frame has to be drawn. Returns false at the end of the script.
    bool next(GameSession& session, gfx::Renderer& renderer);
    bool hud() const { return hud_; }
    bool diagnostics() const { return diagnostics_; }

private:
    using Words = std::vector<std::string>;
    bool execute(const Words& words, GameSession& session);  // true when a picture was requested
    void travel(GameSession& session, double seconds);
    static void advance(GameSession& session, double seconds, const Controls& controls = {});
    static void perform(GameSession& session, std::string_view action);
    void describeState(const GameSession& session, const gfx::Renderer& renderer);

    std::vector<Words> script_;
    std::filesystem::path directory_;
    std::ofstream states_;
    std::string name_;  // of the current picture
    std::size_t line_{};
    double leadIn_{};
    int settleFrames_{}, settle_{};
    int lead_{};            // frames left on the way to the next picture
    int film_{}, frame_{};  // frames left and drawn of the current film
    bool hud_{}, diagnostics_{};
};

}  // namespace kromka
