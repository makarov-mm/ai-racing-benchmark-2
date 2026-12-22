#include "core/PathUtil.h"
#include <fstream>
#include <sstream>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <Windows.h>
#endif

namespace sc {

std::string getExecutableDir() {
#ifdef _WIN32
    wchar_t wbuf[MAX_PATH * 4]{};
    DWORD len = GetModuleFileNameW(nullptr, wbuf, static_cast<DWORD>(std::size(wbuf)));
    if (len == 0 || len >= std::size(wbuf)) {
        return ".\\";
    }
    std::wstring ws(wbuf, len);
    size_t pos = ws.find_last_of(L"\\/");
    if (pos != std::wstring::npos) {
        ws.resize(pos + 1);
    } else {
        ws = L".\\";
    }
    int utf8Len = WideCharToMultiByte(CP_UTF8, 0, ws.c_str(), static_cast<int>(ws.size()), nullptr, 0, nullptr, nullptr);
    std::string out(static_cast<size_t>(utf8Len), '\0');
    WideCharToMultiByte(CP_UTF8, 0, ws.c_str(), static_cast<int>(ws.size()), out.data(), utf8Len, nullptr, nullptr);
    return out;
#else
    return "./";
#endif
}

std::string resolveAssetPath(const std::string& relativePath) {
    return getExecutableDir() + relativePath;
}

#ifdef _WIN32
static std::wstring utf8ToWide(const std::string& s) {
    if (s.empty()) return {};
    int n = MultiByteToWideChar(CP_UTF8, 0, s.c_str(), static_cast<int>(s.size()), nullptr, 0);
    std::wstring w(static_cast<size_t>(n), L'\0');
    MultiByteToWideChar(CP_UTF8, 0, s.c_str(), static_cast<int>(s.size()), w.data(), n);
    return w;
}
#endif

bool readBinaryFile(const std::string& path, std::vector<uint8_t>& outData) {
#ifdef _WIN32
    std::ifstream file(utf8ToWide(path), std::ios::binary | std::ios::ate);
#else
    std::ifstream file(path, std::ios::binary | std::ios::ate);
#endif
    if (!file.is_open()) return false;
    std::streamsize sz = file.tellg();
    if (sz < 0) return false;
    outData.resize(static_cast<size_t>(sz));
    file.seekg(0, std::ios::beg);
    if (sz > 0 && !file.read(reinterpret_cast<char*>(outData.data()), sz)) return false;
    return true;
}

bool writeTextFile(const std::string& path, const std::string& content) {
#ifdef _WIN32
    std::ofstream file(utf8ToWide(path), std::ios::binary | std::ios::trunc);
#else
    std::ofstream file(path, std::ios::binary | std::ios::trunc);
#endif
    if (!file.is_open()) return false;
    file.write(content.data(), static_cast<std::streamsize>(content.size()));
    return file.good();
}

bool readTextFile(const std::string& path, std::string& outContent) {
#ifdef _WIN32
    std::ifstream file(utf8ToWide(path), std::ios::binary);
#else
    std::ifstream file(path, std::ios::binary);
#endif
    if (!file.is_open()) return false;
    std::ostringstream ss;
    ss << file.rdbuf();
    outContent = ss.str();
    return true;
}

} // namespace sc
