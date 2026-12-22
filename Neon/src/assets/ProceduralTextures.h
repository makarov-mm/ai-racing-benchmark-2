#pragma once
#include "core/Math.h"
#include <vector>
#include <cstdint>
#include <unordered_map>
#include <string>

namespace sc {

struct ImageData {
    int width = 0;
    int height = 0;
    int channels = 4; // 4 = RGBA8, 1 = R8
    bool srgb = false;
    std::vector<uint8_t> pixels;
};

struct MaterialTextureSet {
    ImageData albedo; // sRGB RGBA8
    ImageData normal; // Linear RGBA8 (tangent space)
    ImageData orm;    // Linear RGBA8 (R=AO, G=Roughness, B=Metallic, A=Extra)
};

struct GlyphInfo {
    float u0 = 0.0f, v0 = 0.0f, u1 = 0.0f, v1 = 0.0f;
    float advance = 0.65f;
};

struct FontAtlas {
    ImageData sdfImage; // Single-channel R8_UNORM SDF atlas
    std::unordered_map<uint32_t, GlyphInfo> glyphs;

    GlyphInfo lookup(uint32_t codepoint) const {
        auto it = glyphs.find(codepoint);
        if (it != glyphs.end()) return it->second;
        auto q = glyphs.find('?');
        return q != glyphs.end() ? q->second : GlyphInfo{};
    }
};

struct ProceduralAssetTextures {
    MaterialTextureSet asphalt;
    MaterialTextureSet curb;
    MaterialTextureSet terrainGrass;
    MaterialTextureSet cliffRock;
    MaterialTextureSet guardrail;
    MaterialTextureSet concrete;
    MaterialTextureSet bark;
    MaterialTextureSet pineFoliage;
    MaterialTextureSet signAtlas;
    MaterialTextureSet tireTread;
    MaterialTextureSet brakeRotor;
    ImageData particleAtlas;  // 2x2 atlas: wispy smoke/mist, spray droplets, water wake ring, spark/pebble
    ImageData contactShadow;  // Soft elliptical undercarriage contact shadow
    FontAtlas font;
};

// Deterministically generates all procedural PBR textures and the English SDF font atlas
ProceduralAssetTextures generateAllProceduralTextures(uint64_t seed = 0x501A215ULL);

// Decode next UTF-8 codepoint from a UTF-8 string
uint32_t nextUtf8Codepoint(const std::string& s, size_t& index);

} // namespace sc
