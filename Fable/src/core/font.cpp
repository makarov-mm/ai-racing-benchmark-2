#include "font.h"

#include <cstdlib>

namespace hr::font {
namespace {

struct Def {
    uint32_t cp;
    const char* strokes;   // "x,y x,y | x,y ..."; optional "wN;" prefix = glyph width in units
};

// clang-format off
const Def kDefs[] = {
    {'0', "2,0 6,0 8,2 8,10 6,12 2,12 0,10 0,2 2,0 | 2,3 6,9"},
    {'1', "w6;0,9 3,12 3,0 | 0,0 6,0"},
    {'2', "0,10 2,12 6,12 8,10 8,7 0,0 8,0"},
    {'3', "0,10 2,12 6,12 8,10 8,8 6,6 3,6 | 6,6 8,4 8,2 6,0 2,0 0,2"},
    {'4', "6,0 6,12 0,4 8,4"},
    {'5', "8,12 0,12 0,7 6,7 8,5 8,2 6,0 2,0 0,2"},
    {'6', "8,10 6,12 2,12 0,10 0,2 2,0 6,0 8,2 8,5 6,7 0,7"},
    {'7', "0,12 8,12 3,0"},
    {'8', "2,6 0,8 0,10 2,12 6,12 8,10 8,8 6,6 2,6 0,4 0,2 2,0 6,0 8,2 8,4 6,6"},
    {'9', "0,2 2,0 6,0 8,2 8,10 6,12 2,12 0,10 0,7 2,5 8,5"},
    {'A', "0,0 0,8 4,12 8,8 8,0 | 0,4 8,4"},
    {'B', "0,0 0,12 6,12 8,10 8,8 6,6 0,6 | 6,6 8,4 8,2 6,0 0,0"},
    {'C', "8,10 6,12 2,12 0,10 0,2 2,0 6,0 8,2"},
    {'D', "0,0 0,12 5,12 8,9 8,3 5,0 0,0"},
    {'E', "8,12 0,12 0,0 8,0 | 0,6 6,6"},
    {'F', "8,12 0,12 0,0 | 0,6 6,6"},
    {'G', "8,10 6,12 2,12 0,10 0,2 2,0 6,0 8,2 8,6 4,6"},
    {'H', "0,0 0,12 | 8,0 8,12 | 0,6 8,6"},
    {'I', "w4;2,0 2,12 | 0,0 4,0 | 0,12 4,12"},
    {'J', "8,12 8,2 6,0 2,0 0,2"},
    {'K', "0,0 0,12 | 8,12 0,5 | 3,7 8,0"},
    {'L', "0,12 0,0 8,0"},
    {'M', "0,0 0,12 4,6 8,12 8,0"},
    {'N', "0,0 0,12 8,0 8,12"},
    {'O', "2,0 6,0 8,2 8,10 6,12 2,12 0,10 0,2 2,0"},
    {'P', "0,0 0,12 6,12 8,10 8,8 6,6 0,6"},
    {'Q', "2,0 6,0 8,2 8,10 6,12 2,12 0,10 0,2 2,0 | 5,3 8,0"},
    {'R', "0,0 0,12 6,12 8,10 8,8 6,6 0,6 | 4,6 8,0"},
    {'S', "8,10 6,12 2,12 0,10 0,8 2,6 6,6 8,4 8,2 6,0 2,0 0,2"},
    {'T', "0,12 8,12 | 4,12 4,0"},
    {'U', "0,12 0,2 2,0 6,0 8,2 8,12"},
    {'V', "0,12 4,0 8,12"},
    {'W', "0,12 2,0 4,7 6,0 8,12"},
    {'X', "0,0 8,12 | 0,12 8,0"},
    {'Y', "0,12 4,6 8,12 | 4,6 4,0"},
    {'Z', "0,12 8,12 0,0 8,0"},
    // punctuation
    {'.', "w2;1,0 1,1"},
    {',', "w2;1,1 1,0 0,-2"},
    {':', "w2;1,2 1,3 | 1,8 1,9"},
    {';', "w2;1,8 1,9 | 1,3 1,2 0,0"},
    {'!', "w2;1,12 1,4 | 1,0 1,1"},
    {'?', "0,10 2,12 6,12 8,10 8,8 4,5 4,4 | 4,0 4,1"},
    {'-', "w6;0,6 6,6"},
    {'+', "w6;0,6 6,6 | 3,3 3,9"},
    {'/', "w6;0,0 6,12"},
    {'(', "w4;4,12 1,9 1,3 4,0"},
    {')', "w4;0,12 3,9 3,3 0,0"},
    {'%', "0,11 1,12 2,12 3,11 3,9 2,8 1,8 0,9 0,11 | 5,3 6,4 7,4 8,3 8,1 7,0 6,0 5,1 5,3 | 0,0 8,12"},
    {'\'', "w2;1,12 1,9"},
    {'"', "w4;1,12 1,9 | 3,12 3,9"},
    {'=', "w6;0,4 6,4 | 0,8 6,8"},
    {'<', "w6;6,10 0,6 6,2"},
    {'>', "w6;0,10 6,6 0,2"},
    {'_', "0,0 8,0"},
    {'*', "w6;3,3 3,9 | 0,4 6,8 | 0,8 6,4"},
    {'#', "2,0 3,12 | 5,0 6,12 | 0,4 8,4 | 0,8 8,8"},
    {'[', "w4;4,12 1,12 1,0 4,0"},
    {']', "w4;0,12 3,12 3,0 0,0"},
    {0x2022, "w4;1,5 3,5 3,7 1,7 1,5"},                                  // bullet
    {0x2191, "w6;3,0 3,12 | 0,9 3,12 6,9"},                              // up arrow
    {0x2193, "w6;3,12 3,0 | 0,3 3,0 6,3"},                               // down arrow
    {0x25B6, "w6;0,2 0,10 6,6 0,2"},                                     // play / marker triangle
};
// typographic dashes drawn with the hyphen glyph
const struct { uint32_t cp; char latin; } kAlias[] = {
    {0x2014, '-'}, {0x2013, '-'}, {0x2212, '-'},
};
// clang-format on
constexpr int kDefCount = static_cast<int>(sizeof(kDefs) / sizeof(kDefs[0]));

struct Parsed {
    std::vector<std::vector<Vec2>> lines;
    float width = 8.0f;
};

Parsed parse(const char* s) {
    Parsed g;
    if (s[0] == 'w') {
        g.width = static_cast<float>(std::atof(s + 1));
        while (*s && *s != ';') ++s;
        if (*s) ++s;
    }
    std::vector<Vec2> cur;
    while (*s) {
        while (*s == ' ') ++s;
        if (*s == '|') {
            if (!cur.empty()) g.lines.push_back(cur);
            cur.clear();
            ++s;
            continue;
        }
        if (!*s) break;
        char* end = nullptr;
        float x = std::strtof(s, &end);
        s = end;
        if (*s == ',') ++s;
        float y = std::strtof(s, &end);
        s = end;
        cur.push_back({x, y});
    }
    if (!cur.empty()) g.lines.push_back(cur);
    return g;
}

struct Table {
    std::vector<Parsed> glyphs;
    std::vector<GlyphInfo> info;
    Table() {
        int rows = (kDefCount + kCols - 1) / kCols;
        float aw = static_cast<float>(kCols * kCellW), ah = static_cast<float>(rows * kCellH);
        for (int i = 0; i < kDefCount; ++i) {
            glyphs.push_back(parse(kDefs[i].strokes));
            GlyphInfo gi;
            gi.width = glyphs.back().width;
            int cx = i % kCols, cy = i / kCols;
            gi.u0 = static_cast<float>(cx * kCellW) / aw;
            gi.u1 = static_cast<float>((cx + 1) * kCellW) / aw;
            gi.v0 = static_cast<float>(cy * kCellH) / ah;
            gi.v1 = static_cast<float>((cy + 1) * kCellH) / ah;
            info.push_back(gi);
        }
    }
};
const Table& table() {
    static const Table t;
    return t;
}

float distToSegment(Vec2 p, Vec2 a, Vec2 b) {
    Vec2 ab = b - a;
    float l2 = dot(ab, ab);
    float t = l2 > 1e-9f ? clampf(dot(p - a, ab) / l2, 0.0f, 1.0f) : 0.0f;
    return length(p - (a + ab * t));
}

}  // namespace

int glyphCount() { return kDefCount; }

uint32_t nextCodepoint(const char*& p) {
    const unsigned char* s = reinterpret_cast<const unsigned char*>(p);
    if (!*s) return 0;
    uint32_t cp;
    int extra;
    if (*s < 0x80) { cp = *s; extra = 0; }
    else if ((*s & 0xE0) == 0xC0) { cp = *s & 0x1Fu; extra = 1; }
    else if ((*s & 0xF0) == 0xE0) { cp = *s & 0x0Fu; extra = 2; }
    else if ((*s & 0xF8) == 0xF0) { cp = *s & 0x07u; extra = 3; }
    else { cp = '?'; extra = 0; }
    ++s;
    for (int i = 0; i < extra && (*s & 0xC0) == 0x80; ++i) cp = (cp << 6) | (*s++ & 0x3Fu);
    p = reinterpret_cast<const char*>(s);
    return cp;
}

int glyphIndex(uint32_t cp) {
    if (cp >= 'a' && cp <= 'z') cp -= 32;
    for (const auto& a : kAlias)
        if (a.cp == cp) { cp = static_cast<uint32_t>(a.latin); break; }
    for (int i = 0; i < kDefCount; ++i)
        if (kDefs[i].cp == cp) return i;
    return -1;
}

const GlyphInfo& glyph(int index) { return table().info[static_cast<size_t>(index)]; }
float spaceWidth() { return 5.0f; }

void buildAtlas(std::vector<uint8_t>& pixels, int& width, int& height) {
    const Table& t = table();
    int rows = (kDefCount + kCols - 1) / kCols;
    width = kCols * kCellW;
    height = rows * kCellH;
    pixels.assign(static_cast<size_t>(width * height), 0);
    for (int i = 0; i < kDefCount; ++i) {
        const Parsed& g = t.glyphs[static_cast<size_t>(i)];
        int ox = (i % kCols) * kCellW, oy = (i / kCols) * kCellH;
        for (int py = 0; py < kCellH; ++py)
            for (int px = 0; px < kCellW; ++px) {
                // cell covers x in [-2, 10], y in [-4, 14] (y up), row 0 is the top
                Vec2 p{(static_cast<float>(px) + 0.5f) / kUnitPx - 2.0f, 14.0f - (static_cast<float>(py) + 0.5f) / kUnitPx};
                float d = 1e9f;
                for (const auto& line : g.lines) {
                    if (line.size() == 1) d = std::min(d, length(p - line[0]));
                    for (size_t k = 0; k + 1 < line.size(); ++k) d = std::min(d, distToSegment(p, line[k], line[k + 1]));
                }
                float v = clampf(1.0f - d / kSdfRange, 0.0f, 1.0f);
                pixels[static_cast<size_t>((oy + py) * width + ox + px)] = static_cast<uint8_t>(v * 255.0f + 0.5f);
            }
    }
}

TextStrokes layoutStrokes(const char* utf8) {
    const Table& t = table();
    TextStrokes out;
    float x = 0.0f;
    const char* p = utf8;
    bool first = true;
    while (uint32_t cp = nextCodepoint(p)) {
        int gi = glyphIndex(cp);
        if (!first) x += kLetterGap;
        first = false;
        if (gi < 0) { x += spaceWidth(); continue; }
        const Parsed& g = t.glyphs[static_cast<size_t>(gi)];
        for (const auto& line : g.lines) {
            std::vector<Vec2> l;
            for (Vec2 q : line) l.push_back({(x + q.x) / kCap, q.y / kCap});
            out.lines.push_back(std::move(l));
        }
        x += g.width;
    }
    out.width = x / kCap;
    return out;
}

float textWidth(const char* utf8) {
    float x = 0.0f;
    const char* p = utf8;
    bool first = true;
    while (uint32_t cp = nextCodepoint(p)) {
        int gi = glyphIndex(cp);
        if (!first) x += kLetterGap;
        first = false;
        x += gi < 0 ? spaceWidth() : glyph(gi).width;
    }
    return x / kCap;
}

}  // namespace hr::font
