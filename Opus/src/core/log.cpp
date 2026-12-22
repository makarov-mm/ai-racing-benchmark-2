#include "core/log.hpp"

#include <chrono>
#include <fstream>
#include <mutex>

namespace kromka::log {
namespace {

std::ofstream file;
std::mutex mutex;
std::size_t errors = 0, warnings = 0;
const auto start = std::chrono::steady_clock::now();

}  // namespace

void open(const std::filesystem::path& path) { file.open(path, std::ios::binary | std::ios::trunc); }

void write(Level level, std::string_view text) {
    const std::scoped_lock lock(mutex);
    if (level == Level::Error) ++errors;
    if (level == Level::Warning) ++warnings;
    if (!file.is_open()) return;
    const std::chrono::duration<double> t = std::chrono::steady_clock::now() - start;
    constexpr std::string_view names[] = {"     ", "WARN ", "ERROR"};
    file << std::format("{:8.3f} {}{}\n", t.count(), names[std::size_t(level)], text) << std::flush;
}

std::size_t errorCount() { return errors; }
std::size_t warningCount() { return warnings; }

}  // namespace kromka::log
