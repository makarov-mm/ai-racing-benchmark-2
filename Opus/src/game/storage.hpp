// Records and settings in the user profile.
#pragma once

#include <filesystem>

#include "gfx/renderer.hpp"
#include "sim/simulation.hpp"

namespace kromka {

// Settings are read before the graphics device exists: ray tracing has to be chosen by then.
void loadSettings(const std::filesystem::path& directory, gfx::RenderSettings& settings);
void saveSettings(const std::filesystem::path& directory, const gfx::RenderSettings& settings);

class RecordFile {
public:
    // The time trial keeps the file of the first version; results of the four-car race have a file of their own.
    RecordFile(const std::filesystem::path& directory, const Track& track, RaceMode mode);

    RecordTable load() const;
    void save(const RecordTable& records) const;

private:
    std::filesystem::path path_;
    std::uint64_t trackStamp_{};  // a record is valid only for this track geometry
};

}  // namespace kromka
