#pragma once
// ============================================================================
// Custom Procedural Vector-Stroke Font & 2D Vulkan HUD Batcher — Costa Veloce
// - Supports full printable ASCII (0x20..0x7E) + punctuation/math symbols
// - Dual-channel R8G8 atlas (R = crisp anti-aliased fill, G = high-contrast outline)
//   ensuring clear legibility over both bright sky/concrete and dark shadow.
// - Zero GDI, zero external font files.
// ============================================================================

#include "core/Math.h"
#include <vector>
#include <string_view>
#include <cstdint>

namespace cv {

struct UiVertex {
    Vec2     posPx;    // Screen pixel coordinates (0..width, 0..height)
    Vec2     uv;
    Vec4     color;
    uint32_t mode = 0; // 0 = solid/gradient geometry, 1 = outlined font glyph
};

struct GlyphMetric {
    float u0 = 0.0f, v0 = 0.0f;
    float u1 = 0.0f, v1 = 0.0f;
    float advanceEm = 0.62f;
    bool  valid     = false;
};

class VectorFont {
public:
    static constexpr int kAtlasWidth  = 1024;
    static constexpr int kAtlasHeight = 1024;
    static constexpr int kCellW       = 64;
    static constexpr int kCellH       = 84;
    static constexpr int kGridCols    = 16;
    static constexpr int kMaxGlyphs   = 112;

    VectorFont() = default;

    void generateAtlas();

    const std::vector<uint8_t>& atlasPixelsRG8() const { return pixelsRG8_; }
    const GlyphMetric& lookupGlyph(uint32_t codepoint) const;

    float measureTextWidth(std::string_view utf8Text, float fontSizePx) const;

    static uint32_t decodeNextUtf8(std::string_view text, size_t& ioCursor);

private:
    static int mapCodepointToSlot(uint32_t cp);

    std::vector<uint8_t> pixelsRG8_;
    GlyphMetric          glyphs_[kMaxGlyphs]{};
};

class UiBatch {
public:
    void clear() {
        vertices_.clear();
        indices_.clear();
    }

    const std::vector<UiVertex>& vertices() const { return vertices_; }
    const std::vector<uint32_t>& indices() const { return indices_; }
    bool empty() const { return indices_.empty(); }

    void drawRect(float x, float y, float w, float h, const Vec4& color);
    void drawBorderedCard(float x, float y, float w, float h, const Vec4& bgCol, const Vec4& borderCol, float borderPx = 1.5f);
    void drawTriangle(const Vec2& a, const Vec2& b, const Vec2& c, const Vec4& color);
    void drawQuadPoints(const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& d, const Vec4& color);
    void drawLine(const Vec2& a, const Vec2& b, float thicknessPx, const Vec4& color);
    void drawArc(const Vec2& center, float radiusIn, float radiusOut,
                 float angleStartRad, float angleEndRad, int segments, const Vec4& color);

    void drawText(const VectorFont& font, std::string_view utf8Text,
                  float x, float y, float fontSizePx, const Vec4& color);
    void drawTextCentered(const VectorFont& font, std::string_view utf8Text,
                          float centerX, float y, float fontSizePx, const Vec4& color);
    void drawTextRight(const VectorFont& font, std::string_view utf8Text,
                       float rightX, float y, float fontSizePx, const Vec4& color);

private:
    std::vector<UiVertex> vertices_;
    std::vector<uint32_t> indices_;
};

} // namespace cv
