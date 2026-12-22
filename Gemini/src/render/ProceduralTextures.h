#pragma once
// ============================================================================
// Deterministic Procedural PBR Material & Decal Texture Generator
// Produces full mipmap chains in C++ (512x512 fine-grain asphalt albedo &
// normal+roughness+AO, limestone strata, Mediterranean grass/gravel, stacked
// 4-car license plate atlas, and grooved tire skid decal mask).
// ============================================================================

#include "core/Math.h"
#include "render/VectorFont.h"
#include <vector>
#include <cstdint>

namespace cv {

struct MipLevelData {
    uint32_t             width  = 0;
    uint32_t             height = 0;
    std::vector<uint8_t> pixelsRGBA8;
};

struct ProceduralTexture2D {
    bool                      isSrgb = false;
    std::vector<MipLevelData> mips;
};

struct GeneratedTextureSet {
    ProceduralTexture2D asphaltAlbedo;      // [0] Fine crushed-stone aggregate asphalt
    ProceduralTexture2D asphaltNormRough;   // [1] RG=normal XY, B=roughness, A=AO
    ProceduralTexture2D rockAlbedo;         // [2] Coastal limestone & concrete strata
    ProceduralTexture2D rockNormRough;      // [3] Limestone normal + roughness
    ProceduralTexture2D grassGravelAlbedo;  // [4] Mediterranean grass & gravel
    ProceduralTexture2D grassNormRough;     // [5] Grass/pebble normal + roughness
    ProceduralTexture2D licensePlateAlbedo; // [6] 4-row plate atlas (CV-26RS, MR-01EX, GT-02EM, RS-03YL)
    ProceduralTexture2D skidDecalMask;      // [7] Soft-edged grooved rubber skid mask
};

class ProceduralTextures {
public:
    static GeneratedTextureSet generateAll(const VectorFont& font, uint32_t seed = 20261221u);
};

} // namespace cv
