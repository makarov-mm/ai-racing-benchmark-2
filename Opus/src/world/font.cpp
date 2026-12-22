#include "world/font.hpp"

#include <algorithm>
#include <charconv>

#include "core/parallel.hpp"
#include "world/builders.hpp"

namespace kromka {
namespace {

struct Definition {
    char32_t code;
    float width;
    std::string_view path;  // M starts, L is a line, C is a cubic curve, Z closes
};

#define KROMKA_O "M3.4 10C5.5 10 6.8 8.5 6.8 6.2L6.8 3.8C6.8 1.5 5.5 0 3.4 0C1.3 0 0 1.5 0 3.8L0 6.2C0 8.5 1.3 10 3.4 10Z"
#define KROMKA_P "M0 0L0 10L3.3 10C5.1 10 6.2 8.9 6.2 7.2C6.2 5.5 5.1 4.4 3.3 4.4L0 4.4"
#define KROMKA_E "M5.6 10L0 10L0 0L5.6 0M0 5.2L4.9 5.2"

constexpr Definition kGlyphs[] = {
    {U'0', 6.4f, "M3.2 10C5.2 10 6.4 8.6 6.4 6.5L6.4 3.5C6.4 1.4 5.2 0 3.2 0C1.2 0 0 1.4 0 3.5L0 6.5C0 8.6 1.2 10 3.2 10Z"},
    {U'1', 6.4f, "M1.4 8.0L4.0 10L4.0 0"},
    {U'2', 6.4f, "M0.2 7.3C0.2 9.0 1.4 10 3.2 10C5.0 10 6.2 9.0 6.2 7.4C6.2 6.2 5.6 5.3 4.4 4.1L0.2 0L6.4 0"},
    {U'3', 6.4f, "M0.3 8.2C0.7 9.3 1.7 10 3.1 10C4.9 10 6.1 9.0 6.1 7.6C6.1 6.2 5.0 5.3 3.4 5.3L2.3 5.3M3.4 5.3C5.2 5.3 6.4 4.3 6.4 2.7C6.4 1.0 5.1 0 3.1 0C1.4 0 0.3 0.8 0 2.1"},
    {U'4', 6.4f, "M4.9 0L4.9 10L0 3.0L6.6 3.0"},
    {U'5', 6.4f, "M5.9 10L1.0 10L0.6 5.4C1.3 6.0 2.2 6.3 3.2 6.3C5.1 6.3 6.4 5.1 6.4 3.2C6.4 1.2 5.1 0 3.1 0C1.5 0 0.4 0.7 0 1.9"},
    {U'6', 6.4f, "M5.9 8.4C5.4 9.4 4.5 10 3.3 10C1.2 10 0 8.3 0 5.4L0 3.3C0 1.3 1.3 0 3.2 0C5.1 0 6.4 1.3 6.4 3.1C6.4 4.9 5.1 6.1 3.3 6.1C1.7 6.1 0.4 5.2 0 3.9"},
    {U'7', 6.4f, "M0 10L6.3 10L2.2 0"},
    {U'8', 6.4f, "M3.2 5.4C1.5 5.4 0.4 6.3 0.4 7.7C0.4 9.1 1.5 10 3.2 10C4.9 10 6.0 9.1 6.0 7.7C6.0 6.3 4.9 5.4 3.2 5.4C1.3 5.4 0 4.3 0 2.7C0 1.1 1.3 0 3.2 0C5.1 0 6.4 1.1 6.4 2.7C6.4 4.3 5.1 5.4 3.2 5.4Z"},
    {U'9', 6.4f, "M0.5 1.6C1.0 0.6 1.9 0 3.1 0C5.2 0 6.4 1.7 6.4 4.6L6.4 6.7C6.4 8.7 5.1 10 3.2 10C1.3 10 0 8.7 0 6.9C0 5.1 1.3 3.9 3.1 3.9C4.7 3.9 6.0 4.8 6.4 6.1"},
    {U'A', 7.0f, "M0 0L3.5 10L7 0M1.2 3.2L5.8 3.2"},
    {U'B', 6.3f, "M0 0L0 10L3.4 10C5.0 10 5.9 9.1 5.9 7.7C5.9 6.3 5.0 5.4 3.4 5.4L0 5.4M3.4 5.4C5.2 5.4 6.3 4.4 6.3 2.7C6.3 1.0 5.2 0 3.4 0L0 0"},
    {U'C', 6.5f, "M6.4 7.9C5.9 9.2 4.8 10 3.4 10C1.3 10 0 8.5 0 6.2L0 3.8C0 1.5 1.3 0 3.4 0C4.8 0 5.9 0.8 6.4 2.1"},
    {U'D', 6.6f, "M0 0L0 10L3.0 10C5.3 10 6.6 8.5 6.6 6.2L6.6 3.8C6.6 1.5 5.3 0 3.0 0Z"},
    {U'E', 5.6f, KROMKA_E},
    {U'F', 5.4f, "M5.6 10L0 10L0 0M0 5.0L4.8 5.0"},
    {U'G', 6.7f, "M6.4 8.0C5.9 9.2 4.8 10 3.4 10C1.3 10 0 8.5 0 6.2L0 3.8C0 1.5 1.3 0 3.4 0C5.4 0 6.6 1.3 6.6 3.4L6.6 4.7L3.7 4.7"},
    {U'H', 6.6f, "M0 0L0 10M6.6 0L6.6 10M0 5.2L6.6 5.2"},
    {U'I', 0.4f, "M0.2 0L0.2 10"},
    {U'J', 4.6f, "M4.4 10L4.4 2.8C4.4 1.0 3.6 0 2.1 0C0.9 0 0.2 0.6 0 1.7"},
    {U'K', 6.3f, "M0 0L0 10M6.0 10L0.2 4.4M2.3 6.4L6.4 0"},
    {U'L', 5.2f, "M0 10L0 0L5.2 0"},
    {U'M', 7.8f, "M0 0L0 10L3.9 3.6L7.8 10L7.8 0"},
    {U'N', 6.8f, "M0 0L0 10L6.8 0L6.8 10"},
    {U'O', 6.8f, KROMKA_O},
    {U'P', 6.2f, KROMKA_P},
    {U'Q', 7.0f, KROMKA_O "M4.2 2.4L7.0 -0.4"},
    {U'R', 6.4f, KROMKA_P "M3.2 4.4L6.4 0"},
    {U'S', 6.2f, "M5.9 8.1C5.5 9.3 4.5 10 3.1 10C1.4 10 0.3 9.0 0.3 7.5C0.3 6.0 1.3 5.5 3.1 5.1C5.1 4.7 6.2 4.1 6.2 2.5C6.2 0.9 5.0 0 3.1 0C1.4 0 0.3 0.8 0 2.1"},
    {U'T', 6.4f, "M0 10L6.4 10M3.2 10L3.2 0"},
    {U'U', 6.6f, "M0 10L0 3.6C0 1.3 1.2 0 3.3 0C5.4 0 6.6 1.3 6.6 3.6L6.6 10"},
    {U'V', 7.0f, "M0 10L3.5 0L7 10"},
    {U'W', 10.0f, "M0 10L2.4 0L5 8.2L7.6 0L10 10"},
    {U'X', 6.6f, "M0 10L6.6 0M6.6 10L0 0"},
    {U'Y', 6.8f, "M0 10L3.4 4.9L6.8 10M3.4 4.9L3.4 0"},
    {U'Z', 6.2f, "M0 10L6.2 10L0 0L6.2 0"},
    {U'.', 0.4f, "M0.2 0L0.2 0.05"},
    {U',', 0.6f, "M0.4 0.1L-0.1 -1.6"},
    {U':', 0.4f, "M0.2 1.4L0.2 1.45M0.2 6.4L0.2 6.45"},
    {U'-', 3.4f, "M0 4.8L3.4 4.8"},
    {U'–', 5.0f, "M0 4.8L5.0 4.8"},
    {U'—', 7.6f, "M0 4.8L7.6 4.8"},
    {U'+', 5.2f, "M0 4.8L5.2 4.8M2.6 2.2L2.6 7.4"},
    {U'=', 5.2f, "M0 3.4L5.2 3.4M0 6.2L5.2 6.2"},
    {U'/', 4.2f, "M0 -0.6L4.2 10.6"},
    {U'(', 2.2f, "M2.2 11C0.6 9.2 0 7.2 0 4.8C0 2.4 0.6 0.4 2.2 -1.4"},
    {U')', 2.2f, "M0 11C1.6 9.2 2.2 7.2 2.2 4.8C2.2 2.4 1.6 0.4 0 -1.4"},
    {U'%', 8.4f, "M1.8 10C3.0 10 3.6 9.2 3.6 7.9C3.6 6.6 3.0 5.8 1.8 5.8C0.6 5.8 0 6.6 0 7.9C0 9.2 0.6 10 1.8 10ZM7.0 10L1.4 0M6.6 4.2C7.8 4.2 8.4 3.4 8.4 2.1C8.4 0.8 7.8 0 6.6 0C5.4 0 4.8 0.8 4.8 2.1C4.8 3.4 5.4 4.2 6.6 4.2Z"},
    {U'!', 0.4f, "M0.2 10L0.2 3.3M0.2 0L0.2 0.05"},
    {U'?', 5.8f, "M0 7.6C0.2 9.1 1.3 10 2.9 10C4.7 10 5.8 9.0 5.8 7.5C5.8 5.5 2.9 5.3 2.9 3.0M2.9 0L2.9 0.05"},
    {U'°', 2.8f, "M1.4 10.2C2.3 10.2 2.8 9.6 2.8 8.8C2.8 8.0 2.3 7.4 1.4 7.4C0.5 7.4 0 8.0 0 8.8C0 9.6 0.5 10.2 1.4 10.2Z"},
    {U'×', 4.4f, "M0 2.6L4.4 7.0M4.4 2.6L0 7.0"},
    {U'→', 7.6f, "M0 4.8L7.4 4.8M4.6 7.8L7.6 4.8L4.6 1.8"},
    {U'←', 7.6f, "M7.6 4.8L0.2 4.8M3.0 7.8L0 4.8L3.0 1.8"},
    {U'•', 1.0f, "M0.5 4.7L0.5 4.9"},
    {U'\'', 0.5f, "M0.4 10.2L0.2 7.4"},
    {U'"', 2.4f, "M0.4 10.2L0.3 7.4M2.1 10.2L2.0 7.4"},
    {U'&', 7.0f, "M7.0 0L1.9 6.4C1.3 7.2 1.2 7.8 1.2 8.2C1.2 9.3 2.0 10 3.1 10C4.2 10 5.0 9.3 5.0 8.3C5.0 7.1 4.0 6.4 2.8 5.7C1.0 4.7 0 3.9 0 2.5C0 1.0 1.2 0 2.9 0C5.0 0 6.4 1.6 6.6 4.2"},
    {U'#', 6.6f, "M2.2 0L3.2 10M4.6 0L5.6 10M0.4 6.6L6.6 6.6M0 3.4L6.2 3.4"},
    {U';', 0.6f, "M0.4 6.4L0.4 6.45M0.4 0.1L-0.1 -1.6"},
    {U'*', 4.0f, "M2.0 9.8L2.0 5.8M0.3 8.8L3.7 6.8M3.7 8.8L0.3 6.8"},
    {U'_', 5.6f, "M0 -1.0L5.6 -1.0"},
    {U'<', 4.6f, "M4.6 8.4L0 4.8L4.6 1.2"},
    {U'>', 4.6f, "M0 8.4L4.6 4.8L0 1.2"},
    {U'[', 2.0f, "M2.0 11L0 11L0 -1.4L2.0 -1.4"},
    {U']', 2.0f, "M0 11L2.0 11L2.0 -1.4L0 -1.4"},
    {U'\\', 4.2f, "M0 10.6L4.2 -0.6"},
};

#undef KROMKA_O
#undef KROMKA_P
#undef KROMKA_E

std::vector<std::vector<Vec2>> parsePath(std::string_view path) {
    std::vector<std::vector<Vec2>> out;
    std::size_t i = 0;
    const auto number = [&] {
        while (i < path.size() && path[i] == ' ') ++i;
        float v = 0;
        const auto result = std::from_chars(path.data() + i, path.data() + path.size(), v);
        i = std::size_t(result.ptr - path.data());
        return v;
    };
    const auto point = [&] {
        const float x = number();
        return Vec2{x, number()};
    };
    while (i < path.size()) {
        const char command = path[i++];
        if (command == 'M') out.push_back({point()});
        else if (command == 'L') out.back().push_back(point());
        else if (command == 'Z') out.back().push_back(out.back().front());
        else if (command == 'C') {
            const Vec2 a = out.back().back(), b = point(), c = point(), d = point();
            for (int k = 1; k <= 10; ++k) {
                const float t = float(k) / 10, u = 1 - t;
                out.back().push_back(a * (u * u * u) + b * (3 * u * u * t) + c * (3 * u * t * t) + d * (t * t * t));
            }
        }
    }
    return out;
}

float distanceToSegment(Vec2 p, Vec2 a, Vec2 b) {
    const Vec2 ab = b - a;
    const float l = dot(ab, ab);
    const float t = l > 0 ? saturate(dot(p - a, ab) / l) : 0.0f;
    return length(p - a - ab * t);
}

constexpr char32_t upper(char32_t c) {
    if (c >= U'a' && c <= U'z') return c - U'a' + U'A';
    return c;
}

}  // namespace

const Font& Font::instance() {
    static const Font font;
    return font;
}

Font::Font() {
    for (const Definition& d : kGlyphs) glyphs_.push_back({d.code, {parsePath(d.path), d.width, {}, {}, 0, 0}});
    std::ranges::sort(glyphs_, {}, &std::pair<char32_t, Glyph>::first);
    float widest = 0;
    for (const auto& [code, g] : glyphs_) widest = std::max(widest, g.width);
    cellW_ = widest + 2 * kMargin;
    cellH_ = 13.0f + 2.4f + 2 * kMargin;
    constexpr std::uint32_t columns = 12;
    const auto cw = std::uint32_t(std::ceil(cellW_ * kPixelsPerUnit)), ch = std::uint32_t(std::ceil(cellH_ * kPixelsPerUnit));
    const auto rows = std::uint32_t((glyphs_.size() + columns - 1) / columns);
    atlasWidth_ = columns * cw;
    atlasHeight_ = rows * ch;
    for (std::size_t i = 0; i < glyphs_.size(); ++i) {
        Glyph& g = glyphs_[i].second;
        const float x = float((i % columns) * cw), y = float(i / columns * ch);
        g.cellWidth = g.width + 2 * kMargin;
        g.cellHeight = cellH_;
        g.uvMin = {x / float(atlasWidth_), y / float(atlasHeight_)};
        g.uvMax = {(x + g.cellWidth * kPixelsPerUnit) / float(atlasWidth_), (y + g.cellHeight * kPixelsPerUnit) / float(atlasHeight_)};
    }
}

char32_t Font::decode(std::string_view text, std::size_t& i) {
    const auto byte = [&](std::size_t k) { return k < text.size() ? char32_t(static_cast<unsigned char>(text[k])) : 0; };
    const char32_t c = byte(i);
    if (c < 0x80) {
        ++i;
        return c;
    }
    const int extra = c >= 0xF0 ? 3 : c >= 0xE0 ? 2 : 1;
    char32_t code = c & (0x3Fu >> extra);
    for (int k = 1; k <= extra; ++k) code = (code << 6) | (byte(i + std::size_t(k)) & 0x3F);
    i += std::size_t(extra) + 1;
    return code;
}

const Glyph* Font::find(char32_t code) const {
    code = upper(code);
    const auto it = std::ranges::lower_bound(glyphs_, code, {}, &std::pair<char32_t, Glyph>::first);
    return it != glyphs_.end() && it->first == code ? &it->second : nullptr;
}

float Font::measure(std::string_view text) const {
    float right = 0;
    layout(text, [&](const Glyph& g, float x) { right = x + g.width; });
    return right;
}

float Font::distance(const Glyph& glyph, Vec2 p) {
    float d = 1e9f;
    for (const auto& stroke : glyph.strokes)
        for (std::size_t k = 0; k + 1 < stroke.size(); ++k) d = std::min(d, distanceToSegment(p, stroke[k], stroke[k + 1]));
    return d;
}

TextureData Font::buildAtlas() const {
    TextureData data{atlasWidth_, atlasHeight_, 1, 1, {}};
    std::vector<std::uint8_t> pixels(std::size_t(atlasWidth_) * atlasHeight_);
    parallelFor(glyphs_.size(), [&](std::size_t i) {
        const Glyph& g = glyphs_[i].second;
        const auto x0 = std::uint32_t(g.uvMin.x * float(atlasWidth_) + 0.5f), y0 = std::uint32_t(g.uvMin.y * float(atlasHeight_) + 0.5f);
        const auto w = std::uint32_t(std::ceil(g.cellWidth * kPixelsPerUnit)), h = std::uint32_t(cellH_ * kPixelsPerUnit);
        for (std::uint32_t y = 0; y < h; ++y)
            for (std::uint32_t x = 0; x < w && x0 + x < atlasWidth_; ++x) {
                // The top of the cell matches a height of 13 units above the baseline.
                const Vec2 p{(float(x) + 0.5f) / kPixelsPerUnit - kMargin, 13.0f + kMargin - (float(y) + 0.5f) / kPixelsPerUnit};
                pixels[std::size_t(y0 + y) * atlasWidth_ + x0 + x] = std::uint8_t(saturate(0.5f + (kHalfStroke - distance(g, p)) / (2 * kMargin)) * 255.0f + 0.5f);
            }
    });
    data.levels.push_back(std::move(pixels));
    return data;
}

void buildFont(WorldData& out) { out.font = Font::instance().buildAtlas(); }

}  // namespace kromka
