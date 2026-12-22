#pragma once
#include "core/Math.h"
#include "core/Types.h"
#include "track/Track.h"
#include "physics/VehiclePhysics.h"
#include "game/RaceManager.h"
#include "effects/EffectsSystem.h"
#include "assets/ProceduralTextures.h"
#include "render/RtReflections.h"
#include <vector>
#include <string>

namespace sc {

struct HudVertex {
    float x, y;
    float u, v;
    float r, g, b, a;
    float mode; // 0.0 = solid shape, 1.0 = SDF text
};

struct HudBuildContext {
    float screenW = 1920.0f;
    float screenH = 1080.0f;
    float fps = 60.0f;
    float frameMs = 16.6f;
    bool showDiagnostics = false;
    bool benchmarkMode = false;
    float benchmarkProgress = 0.0f;
    int pauseSelection = 0;    // 0 = Resume, 1 = Restart, 2 = Graphics / RT, 3 = Quit
    bool pauseGraphicsSubmenu = false;
    std::string gpuName;
    std::string presentMode;
    GraphicsSettings gfxSettings;
    RtDiagnostics rtDiag;
};

class HudBuilder {
public:
    void init(const FontAtlas& font, const Track& track);

    void build(const HudBuildContext& ctx,
               const Track& track,
               const VehiclePhysics& car,
               const RaceManager& race,
               const EffectsSystem& fx,
               std::vector<HudVertex>& outVerts) const;

private:
    void pushRect(std::vector<HudVertex>& out, float x, float y, float w, float h, const Vec4& col) const;
    void pushLine(std::vector<HudVertex>& out, Vec2 a, Vec2 b, float thickness, const Vec4& col) const;
    void pushCircleArc(std::vector<HudVertex>& out, Vec2 center, float rInner, float rOuter,
                       float startAng, float endAng, int segs, const Vec4& col) const;
    void pushText(std::vector<HudVertex>& out, float x, float y, float fontSize,
                  const std::string& utf8Text, const Vec4& col, float alignFrac = 0.0f) const;
    float measureText(float fontSize, const std::string& utf8Text) const;

    const FontAtlas* font_ = nullptr;
    std::vector<Vec2> minimapPts_;
    Vec2 mapMin_{0, 0}, mapMax_{1, 1};
    float mapScale_ = 1.0f;
};

} // namespace sc
