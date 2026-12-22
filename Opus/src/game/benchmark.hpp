// Graphics benchmark: a minute of driving with an automatic camera, every frame time goes to a CSV file.
// The time trial keeps the orbiting camera of the first version; the race shows four cars through the chase camera.
#pragma once

#include <filesystem>
#include <vector>

#include "game/session.hpp"
#include "platform/platform.hpp"
#include "sim/autopilot.hpp"

namespace kromka {

class Benchmark {
public:
    static constexpr double kWarmUp = 6.0;     // grid countdown and pipeline warm-up, s
    static constexpr double kDuration = 60.0;
    static constexpr double kQuiet = 5.0;      // share of other programs that still counts as undisturbed, per cent; the desktop needs 1 to 2

    Benchmark(const Track& track, bool race, std::uint64_t graphicsCard) : pilot_(track, 0.90), track_(track), race_(race), others_(graphicsCard) {}

    TickInput drive(const Simulation& simulation) const;
    // In the time trial the camera circles the car; the arch, hairpin and gallery have views of their own.
    std::optional<gfx::Camera> camera(const GameSession& session, double elapsed) const;
    void ticked(const Simulation& simulation);  // after every physics step
    void record(double frameMs, const Simulation& simulation, const gfx::FrameStats& stats);
    bool measuring(double elapsed) const { return elapsed >= kWarmUp; }
    bool finished(double elapsed) const { return elapsed >= kWarmUp + kDuration; }
    std::string caption(double elapsed) const;
    // Writes the frame list and the summary; returns the summary text.
    struct Conditions {
        std::string configuration;
        std::uint64_t lostSteps{};
        std::size_t errors{}, warnings{};  // in the log, validation messages included
        bool validation{};
    };
    std::string report(const std::filesystem::path& directory, const gfx::Device& device, const gfx::Renderer& renderer, const Simulation& simulation, const Conditions& conditions) const;

private:
    struct Sample {
        double ms{}, s{};
        float gpuMs{}, reflectionMs{}, structureMs{};
        std::uint32_t draws{}, triangles{}, instances{};
        std::uint8_t cars{};   // within 60 m of the player
        bool wet{};            // some wheel of some car stands in water
    };
    static constexpr std::uint64_t kProofTick = std::uint64_t((kWarmUp + kDuration - 1) / kPhysicsStep);

    Autopilot pilot_;
    const Track& track_;
    bool race_{};
    std::vector<Sample> samples_;
    platform::OtherGpuLoad others_;
    std::uint64_t proof_{};  // state fingerprint at a fixed tick
};

}  // namespace kromka
