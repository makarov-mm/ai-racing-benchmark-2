// Log: a file next to the user data, the debugger and the last error message.
#pragma once

#include <filesystem>
#include <format>
#include <string>
#include <string_view>

namespace kromka::log {

enum class Level { Info, Warning, Error };

void open(const std::filesystem::path& file);
void write(Level level, std::string_view text);
std::size_t errorCount();
std::size_t warningCount();

template <class... Args>
void info(std::format_string<Args...> format, Args&&... args) { write(Level::Info, std::format(format, std::forward<Args>(args)...)); }
template <class... Args>
void warning(std::format_string<Args...> format, Args&&... args) { write(Level::Warning, std::format(format, std::forward<Args>(args)...)); }
template <class... Args>
void error(std::format_string<Args...> format, Args&&... args) { write(Level::Error, std::format(format, std::forward<Args>(args)...)); }

}  // namespace kromka::log
