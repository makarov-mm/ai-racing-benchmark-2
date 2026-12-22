#include "game/storage.hpp"

#include <fstream>
#include <map>

#include "core/log.hpp"

namespace kromka {
namespace {

std::map<std::string, double> readPairs(const std::filesystem::path& path) {
    std::map<std::string, double> out;
    std::ifstream file(path);
    std::string key;
    double value = 0;
    while (file >> key >> value) out[key] = value;
    return out;
}

// Writing through a temporary file: a power failure does not damage the previous record.
void writePairs(const std::filesystem::path& path, const std::map<std::string, double>& values) {
    const std::filesystem::path temporary = path.string() + ".tmp";
    {
        std::ofstream file(temporary);
        file.precision(12);
        for (const auto& [key, value] : values) file << key << ' ' << value << '\n';
        if (!file) {
            log::warning("Could not write {}", temporary.string());
            return;
        }
    }
    std::error_code error;
    std::filesystem::rename(temporary, path, error);
    if (error) log::warning("Could not save {}: {}", path.string(), error.message());
}

}  // namespace

RecordFile::RecordFile(const std::filesystem::path& directory, const Track& track, RaceMode mode) : path_(directory / (mode == RaceMode::Race ? "race_records.txt" : "records.txt")) {
    std::uint64_t stamp = 1469598103934665603ull;
    for (std::size_t i = 0; i < track.sampleCount(); i += 7) {
        const TrackFrame& f = track.sample(i);
        for (const double v : {f.position.x, f.position.y, f.position.z, f.halfWidth}) stamp = (stamp ^ std::uint64_t(std::llround(v * 100))) * 1099511628211ull;
    }
    trackStamp_ = stamp & 0xFFFFFFFFFFull;  // fits into a double without loss
}

RecordTable RecordFile::load() const {
    const auto values = readPairs(path_);
    RecordTable records;
    const auto get = [&](const char* key) { return values.contains(key) ? std::optional(values.at(key)) : std::nullopt; };
    if (get("track") != double(trackStamp_)) return records;
    const auto plausible = [](std::optional<double> v) { return v && *v > 20 && *v < 36000 ? v : std::nullopt; };
    records.bestLap = plausible(get("lap"));
    records.bestRace = plausible(get("race"));
    return records;
}

void RecordFile::save(const RecordTable& records) const {
    std::map<std::string, double> values{{"track", double(trackStamp_)}};
    if (records.bestLap) values["lap"] = *records.bestLap;
    if (records.bestRace) values["race"] = *records.bestRace;
    writePairs(path_, values);
}

void loadSettings(const std::filesystem::path& directory, gfx::RenderSettings& settings) {
    const auto values = readPairs(directory / "settings.txt");
    const auto get = [&](const char* key, int fallback, int lo, int hi) { return values.contains(key) ? std::clamp(int(values.at(key)), lo, hi) : fallback; };
    settings.shadowQuality = get("shadows", settings.shadowQuality, 0, 2);
    settings.reflectionFaces = get("reflections", settings.reflectionFaces, 1, 6);
    settings.vsync = get("vsync", settings.vsync ? 1 : 0, 0, 1) == 1;
    settings.rayTracing = gfx::RayTracingRequest(get("raytracing", int(settings.rayTracing), 0, 2));
    settings.traceQuality = get("tracequality", settings.traceQuality, 0, 2);
}

void saveSettings(const std::filesystem::path& directory, const gfx::RenderSettings& settings) {
    writePairs(directory / "settings.txt", {{"shadows", settings.shadowQuality}, {"reflections", settings.reflectionFaces}, {"vsync", settings.vsync ? 1 : 0},
                                           {"raytracing", double(settings.rayTracing)}, {"tracequality", settings.traceQuality}});
}

}  // namespace kromka
