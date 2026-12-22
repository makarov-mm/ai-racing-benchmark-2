// In-house vector font: every glyph is described by strokes. Used by the interface, the signs and the number plates.
#pragma once

#include <string_view>
#include <vector>

#include "world/world.hpp"

namespace kromka {

struct Glyph {
    std::vector<std::vector<Vec2>> strokes;  // polylines; cap height is 10 units, origin at the lower left
    float width{};
    Vec2 uvMin, uvMax;                       // atlas area with a margin around the glyph
    float cellWidth{}, cellHeight{};         // area size in font units
};

class Font {
public:
    static constexpr float kCapHeight = 10.0f;
    static constexpr float kHalfStroke = 0.62f;  // half of the stroke thickness
    static constexpr float kSpacing = 1.75f;     // gap between letters
    static constexpr float kSpace = 3.4f;
    static constexpr float kMargin = 2.4f;       // margin around a glyph in the atlas
    static constexpr float kPixelsPerUnit = 4.6f;

    static const Font& instance();
    const Glyph* find(char32_t code) const;      // lower-case letters map to capitals
    float measure(std::string_view text) const;  // in font units
    static float distance(const Glyph& glyph, Vec2 p);  // from a point to the nearest stroke, in font units
    TextureData buildAtlas() const;

    // Walks over the characters of a string: the glyph and its left edge in font units.
    template <class Visit>
    void layout(std::string_view text, Visit&& visit) const {
        float x = 0;
        for (std::size_t i = 0; i < text.size();) {
            const char32_t code = decode(text, i);
            const Glyph* g = find(code);
            if (!g) {
                x += kSpace + kSpacing;
                continue;
            }
            visit(*g, x);
            x += g->width + kSpacing;
        }
    }

private:
    Font();
    static char32_t decode(std::string_view text, std::size_t& i);

    std::vector<std::pair<char32_t, Glyph>> glyphs_;  // in ascending code order
    std::uint32_t atlasWidth_{}, atlasHeight_{};
    float cellW_{}, cellH_{};
};

}  // namespace kromka
