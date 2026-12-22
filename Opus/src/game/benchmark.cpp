#include "game/benchmark.hpp"

#include <format>
#include <fstream>

#include "core/log.hpp"

namespace kromka {

TickInput Benchmark::drive(const Simulation& simulation) const {
    if (race_) return {};  // the test driver of the simulation is at the wheel
    return {pilot_.drive(simulation.vehicle(), simulation.coord().s), false};
}

void Benchmark::ticked(const Simulation& simulation) {
    if (simulation.tickCount() == kProofTick) proof_ = simulation.stateHash();
}

std::optional<gfx::Camera> Benchmark::camera(const GameSession& session, double elapsed) const {
    if (race_) return std::nullopt;  // the camera of the player
    const Vec3 car = toFloat(session.pose().position);
    const Vec3 forward = toFloat(rotate(session.pose().orientation, DVec3{0, 0, -1}));
    const double s = session.simulation().coord().s, length = track_.length();
    const auto near = [&](double center, double range) { return float(std::exp(-sq(wrapDelta(s, center, length) / range))); };
    const auto t = float(elapsed);
    // A smooth sway around the rear three-quarter views; in the gallery the camera is lower and closer to the road axis.
    const float gallery = near((Track::kGalleryFrom + Track::kGalleryTo) / 2, 85), hairpin = near(track_.hairpinApex(), 60), arch = near(Track::kArchS, 25);
    const float swing = (0.62f * std::sin(t * 0.21f) + 0.25f * std::sin(t * 0.083f)) * (1 - 0.7f * gallery) + 0.35f * hairpin;
    const float distance = 6.0f + 0.9f * std::sin(t * 0.13f) - 0.6f * arch;
    const float height = lerp(1.55f + 0.45f * std::sin(t * 0.17f + 1.0f), 1.15f, gallery);
    const float yaw = std::atan2(forward.x, -forward.z) + swing;
    const Vec3 back{-std::sin(yaw), 0, std::cos(yaw)};
    gfx::Camera camera;
    camera.position = car + back * distance + Vec3{0, height, 0};
    // The camera does not leave the barriers.
    const TrackCoord c = track_.project(DVec3{double(camera.position.x), 0, double(camera.position.z)}, s);
    const TrackFrame frame = track_.frame(c.s);
    const double left = frame.halfWidth + track_.sideProfile(Side::Left, c.s).barrierOffset - 0.7, right = frame.halfWidth + track_.sideProfile(Side::Right, c.s).barrierOffset - 0.7;
    const double inside = std::clamp(c.lateral, -left, right);
    camera.position += toFloat(frame.right * (inside - c.lateral));
    camera.position.y = std::max(camera.position.y, float(track_.surfacePoint(c.s, inside).y) + 0.9f);
    camera.forward = normalize(car + forward * 1.4f + Vec3{0, 0.45f, 0} - camera.position);
    camera.fovY = radians(56.0f);
    return camera;
}

void Benchmark::record(double frameMs, const Simulation& simulation, const gfx::FrameStats& stats) {
    if (samples_.empty()) others_.restart();
    Sample f;
    f.ms = frameMs;
    f.s = simulation.coord().s;
    if (stats.gpuTimesValid) f.gpuMs = stats.gpuMs, f.reflectionMs = stats.pass(gfx::GpuPass::Reflections), f.structureMs = stats.pass(gfx::GpuPass::Structures);
    f.draws = stats.draws;
    f.triangles = stats.triangles;
    f.instances = stats.instances;
    for (const Racer& r : simulation.racers()) {
        if (length(r.vehicle.state().position - simulation.vehicle().state().position) < 60) ++f.cars;
        f.wet |= std::ranges::any_of(r.vehicle.state().wheels, [](const WheelState& w) { return w.contact && w.waterDepth > 0.0005; });
    }
    samples_.push_back(f);
}

std::string Benchmark::caption(double elapsed) const {
    if (!measuring(elapsed)) return std::format("BENCHMARK: WARM-UP {:.0f} S", kWarmUp - elapsed);
    return std::format("BENCHMARK {:.0f} / {:.0f} S   FRAMES {}", elapsed - kWarmUp, kDuration, samples_.size());
}

std::string Benchmark::report(const std::filesystem::path& directory, const gfx::Device& device, const gfx::Renderer& renderer, const Simulation& simulation, const Conditions& conditions) const {
    std::error_code error;
    std::filesystem::create_directories(directory, error);
    // The file name follows the mode that was really active, so a fallback never looks like a ray tracing result.
    const std::string name = std::format("{}_{}", race_ ? "race" : "trial", renderer.rayTraced() ? "raytraced" : "raster");
    std::vector<double> sorted;
    double total = 0, gpu = 0, reflections = 0, structures = 0;
    std::size_t together = 0, wet = 0;
    {
        std::ofstream csv(directory / (name + ".csv"));
        csv << "frame,time_s,frame_ms,gpu_ms,reflections_ms,structures_ms,track_s_m,cars_within_60_m,wet,draw_calls,triangles,rt_instances\n";
        for (std::size_t i = 0; i < samples_.size(); ++i) {
            const Sample& f = samples_[i];
            total += f.ms;
            gpu += double(f.gpuMs);
            reflections += double(f.reflectionMs);
            structures += double(f.structureMs);
            together += f.cars == kCarCount ? 1 : 0;
            wet += f.wet ? 1 : 0;
            sorted.push_back(f.ms);
            csv << std::format("{},{:.4f},{:.4f},{:.4f},{:.4f},{:.4f},{:.1f},{},{},{},{},{}\n", i, total * 1e-3, f.ms, f.gpuMs, f.reflectionMs, f.structureMs, f.s, int(f.cars), f.wet ? 1 : 0, f.draws, f.triangles,
                               f.instances);
        }
        if (!csv) log::error("Could not write {}", (directory / (name + ".csv")).string());
    }
    if (sorted.empty()) return "The benchmark contains no frames";
    std::ranges::sort(sorted);
    const auto percentile = [&](double p) { return sorted[std::min(std::size_t(std::ceil(p * double(sorted.size()))) - 1, sorted.size() - 1)]; };
    const gfx::RenderSettings& settings = renderer.settings();
    const gfx::FrameStats& stats = renderer.stats();
    const auto frames = double(samples_.size());
    std::string text;
    const auto line = [&](std::string s) { text += s + "\n"; };
    line(std::format("Kromka benchmark: {}", race_ ? "four-car race, chase camera" : "time trial, orbiting camera"));
    line(std::format("Configuration: {}, validation {}", conditions.configuration, conditions.validation ? "on" : "off"));
    line(std::format("Graphics card: {}", device.properties().deviceName));
    line(std::format("Driver: {}", device.driverText()));
    line(std::format("Resolution: {}x{}, 4x MSAA", renderer.extent().width, renderer.extent().height));
    line(std::format("Present mode: {}, no frame limiter", renderer.swapchain().presentModeName()));
    line(std::format("Reflections requested: {}, active: {}{}", gfx::name(settings.rayTracing), renderer.rayTraced() ? "hardware ray tracing" : "raster",
                     renderer.rayTracingNote().empty() ? "" : " (" + renderer.rayTracingNote() + ")"));
    if (renderer.rayTraced()) line(std::format("Traced reflections: {}x{} internally, {} instances", stats.tracedWidth, stats.tracedHeight, stats.instances));
    else line(std::format("Raster reflections: {} cube map faces per frame, mirrored view for the nearest pool", settings.reflectionFaces));
    line(std::format("Shadow maps: {}", 1024 << settings.shadowQuality));
    line(std::format("Warm-up excluded: {:.0f} s; measured: {:.2f} s, frames: {}", kWarmUp, total * 1e-3, samples_.size()));
    line(std::format("Average FPS: {:.1f}", frames / (total * 1e-3)));
    line(std::format("Frame time, ms: mean {:.3f}, median {:.3f}, 95th {:.3f}, 99th {:.3f}, worst {:.3f}", total / frames, percentile(0.5), percentile(0.95), percentile(0.99), sorted.back()));
    const auto hitches = std::ranges::count_if(sorted, [limit = 4 * percentile(0.5)](double ms) { return ms > limit; });
    line(std::format("Frames longer than four times the median: {}", hitches));
    if (const auto others = others_.share())
        line(std::format("Other programs on this graphics card: {:.1f} % on average, {:.1f} % at most{}", others->mean, others->highest, others->mean > kQuiet ? " - DISTURBED, repeat on an idle computer" : ""));
    else line("Other programs on this graphics card: unknown, Windows did not deliver the counter");
    if (gpu > 0) line(std::format("GPU time per frame, ms: {:.3f}, of which reflections {:.3f}, acceleration structure update {:.3f}", gpu / frames, reflections / frames, structures / frames));
    line(std::format("Video memory allocated by the game: {} MB", device.memoryInUse() >> 20));
    line(std::format("Track covered by the player: {:.0f} m to {:.0f} m", samples_.front().s, samples_.back().s));
    if (race_) {
        const auto count = [&](RaceEvent::Kind kind) { return std::ranges::count(simulation.events(), kind, &RaceEvent::kind); };
        line(std::format("Race: seed {}, {} passes, {} contacts; all four cars within 60 m in {:.0f} % of the frames, water under some tyre in {:.0f} %", simulation.setup().seed, count(RaceEvent::Kind::Pass),
                         count(RaceEvent::Kind::Contact), 100.0 * double(together) / frames, 100.0 * double(wet) / frames));
        line(std::format("Simulation fingerprint at tick {}: {}", kProofTick, proof_ != 0 ? std::format("{:016x}", proof_) : "not reached, physics steps were lost"));
    }
    line(std::format("Physics steps lost to long frames: {}; log errors: {}, warnings: {}", conditions.lostSteps, conditions.errors, conditions.warnings));
    std::ofstream(directory / (name + ".txt")) << text;
    return text;
}

}  // namespace kromka
