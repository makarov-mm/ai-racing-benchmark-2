#pragma once
#include <cstdint>
#include <string>

namespace sc {

// Surface material identifiers shared between physics, track geometry, skidmarks, and particles
enum class SurfaceType : uint8_t {
    DryAsphalt = 0,
    WetAsphalt = 1,
    Curb       = 2,
    Gravel     = 3,
    Grass      = 4,
    Rock       = 5,
    Count
};

inline const char* surfaceName(SurfaceType s) {
    switch (s) {
        case SurfaceType::DryAsphalt: return "Dry Asphalt";
        case SurfaceType::WetAsphalt: return "Wet Asphalt";
        case SurfaceType::Curb:       return "Curb";
        case SurfaceType::Gravel:     return "Gravel";
        case SurfaceType::Grass:      return "Grass";
        case SurfaceType::Rock:       return "Rock";
        default:                      return "Unknown";
    }
}

// Four distinct vehicle archetypes for the 4-car race
enum class CarArchetype : uint8_t {
    PlayerRed         = 0, // Solara GT-8 (Glossy Deep Red coupe)
    BlueExpert        = 1, // Apex V10 MR (Metallic Cobalt Blue mid-engine sports car)
    GreenIntermediate = 2, // Verdant GT-S (Metallic Emerald Green long-hood fastback GT)
    YellowRookie      = 3, // Volta RS-H (Bright Racing Yellow compact hot hatchback)
    Count             = 4
};

inline const char* driverDisplayName(CarArchetype a) {
    switch (a) {
        case CarArchetype::PlayerRed:         return "PLAYER";
        case CarArchetype::BlueExpert:        return "BLUE (EXPERT)";
        case CarArchetype::GreenIntermediate: return "GREEN (INTERM)";
        case CarArchetype::YellowRookie:      return "YELLOW (ROOKIE)";
        default:                              return "DRIVER";
    }
}

inline const char* driverShortTag(CarArchetype a) {
    switch (a) {
        case CarArchetype::PlayerRed:         return "YOU";
        case CarArchetype::BlueExpert:        return "BLU";
        case CarArchetype::GreenIntermediate: return "GRN";
        case CarArchetype::YellowRookie:      return "YLW";
        default:                              return "DRV";
    }
}

inline const char* carModelName(CarArchetype a) {
    switch (a) {
        case CarArchetype::PlayerRed:         return "Solara GT-8";
        case CarArchetype::BlueExpert:        return "Apex V10 MR";
        case CarArchetype::GreenIntermediate: return "Verdant GT-S";
        case CarArchetype::YellowRookie:      return "Volta RS-H";
        default:                              return "Solara GT-8";
    }
}

enum class GameMode : uint8_t {
    Race      = 0, // Default 4-car, 2-lap race
    TimeTrial = 1  // Preserved solo 2-lap time trial (--time-trial)
};

// Ray-traced reflections mode selection
enum class RtModeRequest : uint8_t {
    Auto = 0,
    On   = 1,
    Off  = 2
};

enum class RtEffectiveMode : uint8_t {
    RasterFallback = 0,
    HardwareRT     = 1
};

inline const char* rtRequestName(RtModeRequest r) {
    switch (r) {
        case RtModeRequest::Auto: return "AUTO";
        case RtModeRequest::On:   return "ON";
        case RtModeRequest::Off:  return "OFF";
        default:                  return "AUTO";
    }
}

inline const char* rtEffectiveName(RtEffectiveMode e) {
    return (e == RtEffectiveMode::HardwareRT) ? "HARDWARE RT" : "RASTER FALLBACK";
}

// Quality settings adjustable at runtime
enum class ShadowQuality : uint8_t {
    Low = 0,    // 1024
    Medium = 1, // 1536
    High = 2    // 2048
};

struct GraphicsSettings {
    ShadowQuality shadowQuality = ShadowQuality::High;
    int reflectionFacesPerFrame = 2; // Raster cubemap update budget: 1, 2, or 6
    RtModeRequest rtRequested = RtModeRequest::Auto;
    RtEffectiveMode rtEffective = RtEffectiveMode::RasterFallback;
    std::string rtStatusReason = "Not initialized";
    float rtInternalScale = 0.5f;    // Half-res RT reflection buffer (960x540 at 1080p)
    bool enableWetReflections = true;
    bool enableBloom = true;
    bool enableLensFlare = true;
    bool enableFXAA = true;
};

// Standard mesh vertex shared by procedural generators, RT BLAS, and Vulkan vertex input
struct Vertex {
    float px, py, pz;     // position
    float nx, ny, nz;     // normal
    float tx, ty, tz, tw; // tangent (xyz) + bitangent sign (w)
    float u, v;           // texcoord
    float cr, cg, cb, ca; // vertex color / AO / blend weights
};

// Material IDs mapped to textures/parameters in shader
enum class MaterialId : uint32_t {
    Asphalt = 0,
    Curb,
    Terrain,
    CliffRock,
    Guardrail,
    Concrete,
    WoodBark,
    PineFoliage,
    SignAtlas,
    CarPaint,
    CarGlass,
    CarInterior,
    CarPlastic,
    CarAluminum,
    CarTire,
    CarBrakeDisc,
    CarCaliper,
    CarHeadlight,
    CarTaillight,
    CarReverseLight,
    CarPlate,
    StartArchLight,
    SeaWater,
    VillaWall,
    VillaRoof,
    Count
};

// Application runtime options (CLI flags)
struct LaunchOptions {
    GameMode gameMode = GameMode::Race;
    RtModeRequest rtMode = RtModeRequest::Auto;
    bool simulateNoRt = false;
    bool benchmarkMode = false;
    bool benchmarkRace = false;
    uint64_t seed = 42ULL;
    int windowWidth = 1920;
    int windowHeight = 1080;
    float benchmarkSeconds = 60.0f;
};

} // namespace sc
