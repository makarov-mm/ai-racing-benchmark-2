#pragma once
#include <string>
#include <vector>
#include <cstdint>

namespace sc {

// Returns the directory containing the running executable (with trailing backslash)
std::string getExecutableDir();

// Joins executable directory with a relative path (e.g. "shaders/pbr.vert.spv")
std::string resolveAssetPath(const std::string& relativePath);

// Reads binary file into vector; returns false on failure
bool readBinaryFile(const std::string& path, std::vector<uint8_t>& outData);

// Writes text file; returns false on failure
bool writeTextFile(const std::string& path, const std::string& content);

// Reads text file; returns false on failure
bool readTextFile(const std::string& path, std::string& outContent);

} // namespace sc
