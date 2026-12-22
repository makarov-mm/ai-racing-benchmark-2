// Own vector (stroke) font: every glyph is a set of poly-lines on an 8 x 12 unit grid.
// The same strokes feed (a) a signed-distance atlas for the HUD and (b) thick-line geometry
// for 3D lettering (number plate, distance boards, start-arch banner).
// Upper-case Latin, digits, punctuation and a few symbols; lower case maps to upper case.
#pragma once
#include <cstdint>
#include <vector>

#include "math.h"

namespace hr::font {

constexpr int kUnitPx = 4;                       // atlas resolution: pixels per design unit
constexpr int kCellW = 12 * kUnitPx;             // design box 8 wide + 2 units margin each side
constexpr int kCellH = 18 * kUnitPx;             // cap height 12 + 4 below + 2 above
constexpr int kCols = 12;
constexpr float kSdfRange = 2.0f;                // design units covered by the 8-bit distance
constexpr float kCap = 12.0f;                    // design units of the cap height

struct GlyphInfo {
    float width;        // design units (advance without letter spacing)
    float u0, v0, u1, v1;   // atlas rectangle of the whole cell
};

int glyphCount();
// UTF-8 decoding (advances p). Returns 0 at the end of the string.
uint32_t nextCodepoint(const char*& p);
// Glyph index for a code point, -1 for blank / unknown (use spaceWidth()).
int glyphIndex(uint32_t cp);
const GlyphInfo& glyph(int index);
float spaceWidth();                              // design units
constexpr float kLetterGap = 2.6f;               // design units between glyphs

// 8-bit distance atlas: value 255 on the stroke centre line, 0 at kSdfRange units away.
void buildAtlas(std::vector<uint8_t>& pixels, int& width, int& height);

// Stroke poly-lines of a text, in units of the cap height (baseline y = 0, text starts at x = 0).
struct TextStrokes {
    std::vector<std::vector<Vec2>> lines;
    float width = 0.0f;
};
TextStrokes layoutStrokes(const char* utf8);
// Width of a text in units of the cap height.
float textWidth(const char* utf8);

}  // namespace hr::font
