#include "log.h"

#include <cstdarg>
#include <cstdio>
#include <mutex>

namespace hr {
namespace {
FILE* g_log = nullptr;
std::mutex g_mutex;
}  // namespace

void logOpen(const std::string& path) {
    std::lock_guard<std::mutex> lock(g_mutex);
    if (g_log) std::fclose(g_log);
    g_log = std::fopen(path.c_str(), "wb");
}

void logf(const char* fmt, ...) {
    char buf[2048];
    va_list ap;
    va_start(ap, fmt);
    std::vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    std::lock_guard<std::mutex> lock(g_mutex);
    std::fprintf(stderr, "%s\n", buf);
    if (g_log) {
        std::fprintf(g_log, "%s\n", buf);
        std::fflush(g_log);
    }
}

void logClose() {
    std::lock_guard<std::mutex> lock(g_mutex);
    if (g_log) std::fclose(g_log);
    g_log = nullptr;
}
}  // namespace hr
