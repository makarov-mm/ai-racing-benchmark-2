// Material table for buildings and props. The material number is stored in the vertex colour alpha.
#pragma once

#include <vector>

#include "core/math.hpp"

namespace kromka {

struct MaterialData {
    Vec4 tint;      // rgb, w is the roughness multiplier (for the atlas it is the roughness itself)
    Vec4 surface;   // texture layer, scale 1/m, metalness, relief strength
    Vec4 emissive;  // rgb, w — MaterialFlags
};

enum MaterialFlags : std::uint32_t {
    kMaterialTriplanar = 1,  // coordinates from the world position
    kMaterialAtlas = 2,      // colour from the sign atlas
    kMaterialCutout = 4,     // cut-outs from the atlas alpha
    kMaterialBlink = 8,      // blinking signal
    kMaterialStart = 16,     // start light: red during the countdown, green after GO; the vertex colour holds its step in quarters
};

enum class Material : std::uint8_t {
    Concrete,       // concrete textured in world coordinates
    ConcreteDark,
    Plaster,        // whitewashed walls
    PlasterWarm,
    Masonry,        // limestone masonry
    RoofTiles,
    GalvanizedSteel,
    PaintedMetal,   // vertex colour
    DarkMetal,
    Wood,
    Plastic,        // vertex colour, matt
    Reflector,
    LampWarm,       // gallery luminaires
    LampCold,       // arch light strips
    SignalRed,
    SignalGreen,
    SignalAmber,
    StartLight,
    Atlas,          // boards and signs
    AtlasCutout,    // netting
    WindowGlass,
    Bark,
    Fabric,
    TyreWall,
    Count,
};

std::vector<MaterialData> materialTable();

}  // namespace kromka
