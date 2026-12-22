// Procedural material textures generated on the CPU from a fixed seed (no image files).
#pragma once
#include <cstdint>
#include <vector>

namespace hr {

struct TextureSet {
    int size = 0, layers = 0, mips = 0;
    // one buffer per mip level, all layers back to back, RGBA8
    std::vector<std::vector<uint8_t>> albedo;   // sRGB colour, A = roughness (linear)
    std::vector<std::vector<uint8_t>> normal;   // RG = tangent-space normal xy, B = height, A = cavity/AO
    int noiseSize = 0, noiseMips = 0;
    std::vector<std::vector<uint8_t>> noise;    // tileable: R,G = fbm (two seeds), B = cellular, A = fine grain
};

// size must be a power of two. Deterministic for a given (size, seed).
void generateTextures(TextureSet& out, int size, uint32_t seed);

}  // namespace hr
