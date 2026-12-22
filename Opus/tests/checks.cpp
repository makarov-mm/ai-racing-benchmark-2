#include "checks.hpp"

#include <cstdio>
#include <fstream>

namespace kromka::testing {
namespace {

int failures = 0;
int checks = 0;
std::ofstream logFile;

}  // namespace

void openLog(const char* path) { logFile.open(path, std::ios::binary); }
int checkCount() { return checks; }
int failureCount() { return failures; }

// Duplicates the output into a log when its path is the first argument.
void print(const std::string& text) {
    std::fputs(text.c_str(), stdout);
    if (logFile.is_open()) logFile << text;
}

void section(std::string_view name) { print(std::format("\n[{}]\n", name)); }

void check(bool ok, const std::string& text) {
    ++checks;
    if (!ok) ++failures;
    print(std::format("  {}  {}\n", ok ? "OK  " : "FAIL", text));
}

void checkRange(double value, double lo, double hi, std::string_view name, std::string_view unit) {
    check(value >= lo && value <= hi, std::format("{}: {:.3f} {} (tolerance {:g}..{:g})", name, value, unit, lo, hi));
}

}  // namespace kromka::testing
