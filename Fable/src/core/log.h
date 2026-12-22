// Minimal logging: one text file next to the executable plus the debugger / stderr.
#pragma once
#include <string>

namespace hr {
void logOpen(const std::string& path);
void logf(const char* fmt, ...);
void logClose();
}  // namespace hr
