#include "render/VectorFont.h"
#include <cmath>
#include <algorithm>

namespace cv {

namespace {

struct StrokeSeg {
    float x0, y0, x1, y1;
};

struct GlyphStrokes {
    std::vector<StrokeSeg> segs;
    float advance = 0.62f;

    void line(float x0, float y0, float x1, float y1) {
        segs.push_back({x0, y0, x1, y1});
    }

    void arc(float cx, float cy, float rx, float ry, float a0, float a1, int steps = 10) {
        for (int i = 0; i < steps; ++i) {
            float t0 = lerpf(a0, a1, static_cast<float>(i) / steps);
            float t1 = lerpf(a0, a1, static_cast<float>(i + 1) / steps);
            line(cx + std::cos(t0) * rx, cy + std::sin(t0) * ry,
                 cx + std::cos(t1) * rx, cy + std::sin(t1) * ry);
        }
    }
};

float distPointToSegment2D(Vec2 p, Vec2 a, Vec2 b) {
    Vec2 ab = b - a;
    float l2 = ab.lengthSq();
    float t = (l2 > 1e-8f) ? clampf(dot(p - a, ab) / l2, 0.0f, 1.0f) : 0.0f;
    return (p - (a + ab * t)).length();
}

// Motorsport-instrument vector strokes in normalized glyph box:
// X in [0.12 .. 0.88], cap-top Y = 0.16, baseline Y = 0.80, descender Y = 0.94
GlyphStrokes buildUppercaseOrSymbolStrokes(uint32_t cp) {
    GlyphStrokes g;
    const float L = 0.16f, R = 0.74f, M = 0.45f;
    const float T = 0.16f, B = 0.80f, H = 0.48f;

    switch (cp) {
        case ' ': g.advance = 0.32f; break;
        case '!': g.line(0.30f, T, 0.30f, 0.62f); g.line(0.30f, 0.75f, 0.30f, 0.80f); g.advance = 0.36f; break;
        case '"': g.line(0.24f, T, 0.24f, 0.34f); g.line(0.44f, T, 0.44f, 0.34f); g.advance = 0.46f; break;
        case '#':
            g.line(0.34f, T, 0.26f, B); g.line(0.64f, T, 0.56f, B);
            g.line(0.14f, 0.38f, 0.78f, 0.38f); g.line(0.12f, 0.58f, 0.76f, 0.58f);
            g.advance = 0.66f; break;
        case '$':
            g.arc(0.50f, 0.34f, 0.26f, 0.14f, 0.55f * kPi, 1.85f * kPi, 8);
            g.arc(0.48f, 0.62f, 0.28f, 0.14f, -0.45f * kPi, 0.88f * kPi, 8);
            g.line(0.49f, 0.10f, 0.49f, 0.86f);
            g.advance = 0.60f; break;
        case '%':
            g.line(0.76f, T, 0.20f, B);
            g.arc(0.28f, 0.28f, 0.11f, 0.11f, 0.0f, kTwoPi, 10);
            g.arc(0.68f, 0.68f, 0.11f, 0.11f, 0.0f, kTwoPi, 10);
            g.advance = 0.68f; break;
        case '&':
            g.arc(0.44f, 0.30f, 0.18f, 0.14f, 0.0f, kTwoPi, 10);
            g.arc(0.42f, 0.62f, 0.24f, 0.18f, 0.25f * kPi, 1.55f * kPi, 10);
            g.line(0.56f, 0.46f, 0.80f, B);
            g.advance = 0.66f; break;
        case '\'': g.line(0.26f, T, 0.22f, 0.34f); g.advance = 0.28f; break;
        case '(': g.arc(0.46f, H, 0.22f, 0.36f, 0.58f * kPi, 1.42f * kPi, 10); g.advance = 0.40f; break;
        case ')': g.arc(0.18f, H, 0.22f, 0.36f, -0.42f * kPi, 0.42f * kPi, 10); g.advance = 0.40f; break;
        case '*':
            g.line(0.38f, 0.24f, 0.38f, 0.56f);
            g.line(0.22f, 0.32f, 0.54f, 0.48f);
            g.line(0.54f, 0.32f, 0.22f, 0.48f);
            g.advance = 0.50f; break;
        case '+': g.line(M, 0.28f, M, 0.68f); g.line(0.24f, H, 0.74f, H); g.advance = 0.60f; break;
        case ',': g.line(0.28f, 0.74f, 0.20f, 0.90f); g.advance = 0.30f; break;
        case '-': case 0x2013: g.line(0.20f, H, 0.68f, H); g.advance = 0.54f; break;
        case 0x2014: g.line(0.12f, H, 0.86f, H); g.advance = 0.70f; break;
        case '.': g.line(0.26f, 0.75f, 0.26f, 0.80f); g.advance = 0.28f; break;
        case '/': g.line(0.68f, T, 0.20f, B); g.advance = 0.54f; break;
        case ':':
            g.line(0.28f, 0.36f, 0.28f, 0.41f);
            g.line(0.28f, 0.72f, 0.28f, 0.77f);
            g.advance = 0.32f; break;
        case ';':
            g.line(0.28f, 0.36f, 0.28f, 0.41f);
            g.line(0.28f, 0.72f, 0.20f, 0.88f);
            g.advance = 0.32f; break;
        case '<': g.line(0.64f, 0.26f, 0.22f, H); g.line(0.22f, H, 0.64f, 0.70f); g.advance = 0.56f; break;
        case '=': g.line(0.20f, 0.38f, 0.70f, 0.38f); g.line(0.20f, 0.58f, 0.70f, 0.58f); g.advance = 0.56f; break;
        case '>': g.line(0.22f, 0.26f, 0.64f, H); g.line(0.64f, H, 0.22f, 0.70f); g.advance = 0.56f; break;
        case '?':
            g.arc(0.46f, 0.32f, 0.22f, 0.16f, -0.95f * kPi, 0.25f * kPi, 10);
            g.line(0.62f, 0.40f, 0.46f, 0.54f); g.line(0.46f, 0.54f, 0.46f, 0.62f);
            g.line(0.46f, 0.75f, 0.46f, 0.80f);
            g.advance = 0.56f; break;
        case '@':
            g.arc(0.50f, H, 0.32f, 0.30f, 0.15f * kPi, 1.85f * kPi, 14);
            g.arc(0.50f, H, 0.14f, 0.14f, 0.0f, kTwoPi, 10);
            g.advance = 0.68f; break;
        case '[': g.line(0.44f, T, 0.22f, T); g.line(0.22f, T, 0.22f, B); g.line(0.22f, B, 0.44f, B); g.advance = 0.38f; break;
        case '\\': g.line(0.20f, T, 0.68f, B); g.advance = 0.54f; break;
        case ']': g.line(0.18f, T, 0.40f, T); g.line(0.40f, T, 0.40f, B); g.line(0.40f, B, 0.18f, B); g.advance = 0.38f; break;
        case '^': g.line(0.20f, 0.38f, 0.44f, T); g.line(0.44f, T, 0.68f, 0.38f); g.advance = 0.54f; break;
        case '_': g.line(0.12f, 0.84f, 0.78f, 0.84f); g.advance = 0.56f; break;
        case '`': g.line(0.22f, T, 0.32f, 0.30f); g.advance = 0.32f; break;
        case '{': g.line(0.42f, T, 0.28f, T); g.line(0.28f, T, 0.28f, B); g.line(0.28f, B, 0.42f, B); g.line(0.18f, H, 0.28f, H); g.advance = 0.40f; break;
        case '|': g.line(0.28f, 0.12f, 0.28f, 0.86f); g.advance = 0.32f; break;
        case '}': g.line(0.18f, T, 0.32f, T); g.line(0.32f, T, 0.32f, B); g.line(0.32f, B, 0.18f, B); g.line(0.32f, H, 0.42f, H); g.advance = 0.40f; break;
        case '~': g.arc(0.30f, H, 0.14f, 0.08f, kPi, kTwoPi, 6); g.arc(0.58f, H, 0.14f, 0.08f, 0.0f, kPi, 6); g.advance = 0.60f; break;
        case 0x00B0: g.arc(0.30f, 0.26f, 0.10f, 0.10f, 0.0f, kTwoPi, 10); g.advance = 0.38f; break;
        case 0x00D7: g.line(0.20f, 0.28f, 0.68f, 0.68f); g.line(0.68f, 0.28f, 0.20f, 0.68f); g.advance = 0.56f; break;
        case 0x2022: g.arc(0.32f, H, 0.08f, 0.08f, 0.0f, kTwoPi, 8); g.advance = 0.42f; break;

        // Digits 0..9 (tabular fixed advance 0.60 for jitter-free HUD timers & speedometer)
        case '0':
            g.arc(M, 0.34f, 0.30f, 0.18f, kPi, kTwoPi, 8);
            g.arc(M, 0.62f, 0.30f, 0.18f, 0.0f, kPi, 8);
            g.line(0.19f, 0.34f, 0.19f, 0.62f);
            g.line(0.79f, 0.34f, 0.79f, 0.62f);
            g.advance = 0.60f; break;
        case '1':
            g.line(0.30f, 0.28f, 0.52f, T);
            g.line(0.52f, T, 0.52f, B);
            g.line(0.28f, B, 0.74f, B);
            g.advance = 0.60f; break;
        case '2':
            g.arc(M, 0.33f, 0.29f, 0.17f, -0.92f * kPi, 0.22f * kPi, 9);
            g.line(0.71f, 0.44f, 0.19f, B);
            g.line(0.19f, B, 0.79f, B);
            g.advance = 0.60f; break;
        case '3':
            g.arc(0.47f, 0.32f, 0.28f, 0.16f, -0.85f * kPi, 0.50f * kPi, 9);
            g.arc(0.47f, 0.64f, 0.30f, 0.16f, -0.50f * kPi, 0.88f * kPi, 9);
            g.line(0.36f, H, 0.48f, H);
            g.advance = 0.60f; break;
        case '4':
            g.line(0.64f, T, 0.16f, 0.60f);
            g.line(0.16f, 0.60f, 0.82f, 0.60f);
            g.line(0.64f, T, 0.64f, B);
            g.advance = 0.60f; break;
        case '5':
            g.line(0.76f, T, 0.22f, T);
            g.line(0.22f, T, 0.20f, 0.46f);
            g.arc(0.48f, 0.62f, 0.30f, 0.18f, -0.78f * kPi, 0.85f * kPi, 10);
            g.advance = 0.60f; break;
        case '6':
            g.arc(0.50f, 0.34f, 0.28f, 0.18f, -0.95f * kPi, -0.15f * kPi, 6);
            g.line(0.22f, 0.34f, 0.20f, 0.62f);
            g.arc(0.49f, 0.62f, 0.29f, 0.18f, 0.0f, kTwoPi, 12);
            g.advance = 0.60f; break;
        case '7':
            g.line(0.18f, T, 0.80f, T);
            g.line(0.80f, T, 0.36f, B);
            g.advance = 0.60f; break;
        case '8':
            g.arc(M, 0.32f, 0.26f, 0.16f, 0.0f, kTwoPi, 12);
            g.arc(M, 0.64f, 0.30f, 0.16f, 0.0f, kTwoPi, 12);
            g.advance = 0.60f; break;
        case '9':
            g.arc(0.49f, 0.34f, 0.29f, 0.18f, 0.0f, kTwoPi, 12);
            g.line(0.78f, 0.34f, 0.76f, 0.62f);
            g.arc(0.48f, 0.62f, 0.28f, 0.18f, 0.05f * kPi, 0.88f * kPi, 7);
            g.advance = 0.60f; break;

        // Latin Uppercase A..Z
        case 'A':
            g.line(0.14f, B, M, T); g.line(M, T, 0.84f, B); g.line(0.26f, 0.58f, 0.72f, 0.58f);
            g.advance = 0.62f; break;
        case 'B':
            g.line(L, T, L, B);
            g.line(L, T, 0.54f, T); g.line(L, H, 0.56f, H); g.line(L, B, 0.56f, B);
            g.arc(0.54f, 0.32f, 0.22f, 0.16f, -kHalfPi, kHalfPi, 8);
            g.arc(0.56f, 0.64f, 0.24f, 0.16f, -kHalfPi, kHalfPi, 8);
            g.advance = 0.62f; break;
        case 'C':
            g.arc(0.52f, H, 0.34f, 0.32f, 0.24f * kPi, 1.76f * kPi, 12);
            g.advance = 0.60f; break;
        case 'D':
            g.line(L, T, L, B); g.line(L, T, 0.46f, T); g.line(L, B, 0.46f, B);
            g.arc(0.46f, H, 0.34f, 0.32f, -kHalfPi, kHalfPi, 10);
            g.advance = 0.62f; break;
        case 'E':
            g.line(L, T, L, B); g.line(L, T, 0.78f, T); g.line(L, H, 0.70f, H); g.line(L, B, 0.80f, B);
            g.advance = 0.58f; break;
        case 'F':
            g.line(L, T, L, B); g.line(L, T, 0.78f, T); g.line(L, H, 0.68f, H);
            g.advance = 0.56f; break;
        case 'G':
            g.arc(0.52f, H, 0.34f, 0.32f, 0.12f * kPi, 1.78f * kPi, 12);
            g.line(0.84f, 0.52f, 0.84f, B); g.line(0.52f, 0.52f, 0.84f, 0.52f);
            g.advance = 0.64f; break;
        case 'H':
            g.line(L, T, L, B); g.line(R, T, R, B); g.line(L, H, R, H);
            g.advance = 0.62f; break;
        case 'I':
            g.line(0.32f, T, 0.32f, B); g.line(0.18f, T, 0.46f, T); g.line(0.18f, B, 0.46f, B);
            g.advance = 0.40f; break;
        case 'J':
            g.line(0.66f, T, 0.66f, 0.62f);
            g.arc(0.42f, 0.62f, 0.24f, 0.18f, 0.0f, 0.95f * kPi, 8);
            g.advance = 0.54f; break;
        case 'K':
            g.line(L, T, L, B); g.line(0.78f, T, L, 0.52f); g.line(0.32f, 0.43f, 0.80f, B);
            g.advance = 0.60f; break;
        case 'L':
            g.line(L, T, L, B); g.line(L, B, 0.78f, B);
            g.advance = 0.54f; break;
        case 'M':
            g.line(0.14f, B, 0.14f, T); g.line(0.14f, T, 0.50f, 0.62f);
            g.line(0.50f, 0.62f, 0.86f, T); g.line(0.86f, T, 0.86f, B);
            g.advance = 0.70f; break;
        case 'N':
            g.line(L, B, L, T); g.line(L, T, R, B); g.line(R, B, R, T);
            g.advance = 0.62f; break;
        case 'O':
            g.arc(0.50f, H, 0.33f, 0.32f, 0.0f, kTwoPi, 14);
            g.advance = 0.64f; break;
        case 'P':
            g.line(L, T, L, B); g.line(L, T, 0.54f, T); g.line(L, 0.50f, 0.54f, 0.50f);
            g.arc(0.54f, 0.33f, 0.24f, 0.17f, -kHalfPi, kHalfPi, 8);
            g.advance = 0.60f; break;
        case 'Q':
            g.arc(0.50f, H, 0.33f, 0.32f, 0.0f, kTwoPi, 14);
            g.line(0.58f, 0.62f, 0.84f, 0.84f);
            g.advance = 0.64f; break;
        case 'R':
            g.line(L, T, L, B); g.line(L, T, 0.54f, T); g.line(L, 0.50f, 0.54f, 0.50f);
            g.arc(0.54f, 0.33f, 0.24f, 0.17f, -kHalfPi, kHalfPi, 8);
            g.line(0.50f, 0.50f, 0.80f, B);
            g.advance = 0.62f; break;
        case 'S':
            g.arc(0.50f, 0.32f, 0.28f, 0.16f, 0.55f * kPi, 1.85f * kPi, 9);
            g.arc(0.48f, 0.64f, 0.30f, 0.16f, -0.45f * kPi, 0.88f * kPi, 9);
            g.advance = 0.58f; break;
        case 'T':
            g.line(0.14f, T, 0.84f, T); g.line(M, T, M, B);
            g.advance = 0.58f; break;
        case 'U':
            g.line(L, T, L, 0.60f); g.line(R, T, R, 0.60f);
            g.arc(M, 0.60f, 0.33f, 0.20f, 0.0f, kPi, 9);
            g.advance = 0.62f; break;
        case 'V':
            g.line(0.14f, T, M, B); g.line(M, B, 0.84f, T);
            g.advance = 0.60f; break;
        case 'W':
            g.line(0.10f, T, 0.28f, B); g.line(0.28f, B, 0.50f, 0.36f);
            g.line(0.50f, 0.36f, 0.72f, B); g.line(0.72f, B, 0.90f, T);
            g.advance = 0.72f; break;
        case 'X':
            g.line(0.16f, T, 0.82f, B); g.line(0.82f, T, 0.16f, B);
            g.advance = 0.60f; break;
        case 'Y':
            g.line(0.16f, T, M, H); g.line(0.82f, T, M, H); g.line(M, H, M, B);
            g.advance = 0.58f; break;
        case 'Z':
            g.line(0.16f, T, 0.82f, T); g.line(0.82f, T, 0.16f, B); g.line(0.16f, B, 0.82f, B);
            g.advance = 0.58f; break;

        default:
            g.line(0.20f, T, 0.76f, T); g.line(0.76f, T, 0.76f, B);
            g.line(0.76f, B, 0.20f, B); g.line(0.20f, B, 0.20f, T);
            g.advance = 0.56f; break;
    }
    return g;
}

GlyphStrokes buildGlyphStrokesForCodepoint(uint32_t cp) {
    if (cp >= 'a' && cp <= 'z') {
        GlyphStrokes up = buildUppercaseOrSymbolStrokes(cp - ('a' - 'A'));
        for (auto& s : up.segs) {
            s.y0 = 0.80f - (0.80f - s.y0) * 0.76f;
            s.y1 = 0.80f - (0.80f - s.y1) * 0.76f;
            s.x0 *= 0.88f;
            s.x1 *= 0.88f;
        }
        up.advance *= 0.85f;
        return up;
    }
    return buildUppercaseOrSymbolStrokes(cp);
}

} // namespace

uint32_t VectorFont::decodeNextUtf8(std::string_view text, size_t& ioCursor) {
    if (ioCursor >= text.size()) return 0;
    uint8_t c0 = static_cast<uint8_t>(text[ioCursor++]);
    if (c0 < 0x80u) return c0;
    if ((c0 & 0xE0u) == 0xC0u && ioCursor < text.size()) {
        uint8_t c1 = static_cast<uint8_t>(text[ioCursor++]);
        return ((static_cast<uint32_t>(c0 & 0x1Fu) << 6u) | static_cast<uint32_t>(c1 & 0x3Fu));
    }
    if ((c0 & 0xF0u) == 0xE0u && ioCursor + 1 < text.size()) {
        uint8_t c1 = static_cast<uint8_t>(text[ioCursor++]);
        uint8_t c2 = static_cast<uint8_t>(text[ioCursor++]);
        return ((static_cast<uint32_t>(c0 & 0x0Fu) << 12u) |
                (static_cast<uint32_t>(c1 & 0x3Fu) << 6u) |
                 static_cast<uint32_t>(c2 & 0x3Fu));
    }
    if ((c0 & 0xF8u) == 0xF0u && ioCursor + 2 < text.size()) {
        uint8_t c1 = static_cast<uint8_t>(text[ioCursor++]);
        uint8_t c2 = static_cast<uint8_t>(text[ioCursor++]);
        uint8_t c3 = static_cast<uint8_t>(text[ioCursor++]);
        return ((static_cast<uint32_t>(c0 & 0x07u) << 18u) |
                (static_cast<uint32_t>(c1 & 0x3Fu) << 12u) |
                (static_cast<uint32_t>(c2 & 0x3Fu) << 6u) |
                 static_cast<uint32_t>(c3 & 0x3Fu));
    }
    return '?';
}

int VectorFont::mapCodepointToSlot(uint32_t cp) {
    if (cp >= 0x20u && cp <= 0x7Eu) {
        return static_cast<int>(cp - 0x20u); // Slots 0..94
    }
    if (cp == 0x2013u) return 95; // en-dash
    if (cp == 0x2014u) return 96; // em-dash
    if (cp == 0x00B0u) return 97; // degree
    if (cp == 0x00D7u) return 98; // multiply
    if (cp == 0x2022u) return 99; // bullet
    return static_cast<int>('?' - 0x20u);
}

void VectorFont::generateAtlas() {
    pixelsRG8_.assign(static_cast<size_t>(kAtlasWidth * kAtlasHeight * 2), 0u);
    for (auto& gm : glyphs_) gm = GlyphMetric{};

    auto rasterizeSlot = [&](int slot, uint32_t cp) {
        if (slot < 0 || slot >= kMaxGlyphs) return;
        GlyphStrokes gs = buildGlyphStrokesForCodepoint(cp);

        int col = slot % kGridCols;
        int row = slot / kGridCols;
        int x0 = col * kCellW;
        int y0 = row * kCellH;

        const int pad = 3;
        const int innerW = kCellW - pad * 2;
        const int innerH = kCellH - pad * 2;

        GlyphMetric& gm = glyphs_[slot];
        gm.valid     = true;
        gm.advanceEm = gs.advance;
        gm.u0 = static_cast<float>(x0 + pad) / static_cast<float>(kAtlasWidth);
        gm.v0 = static_cast<float>(y0 + pad) / static_cast<float>(kAtlasHeight);
        gm.u1 = static_cast<float>(x0 + pad + innerW) / static_cast<float>(kAtlasWidth);
        gm.v1 = static_cast<float>(y0 + pad + innerH) / static_cast<float>(kAtlasHeight);

        if (gs.segs.empty()) return;

        const float halfStroke   = 0.048f;
        const float aaWidth      = 0.017f;
        const float outlineWidth = 0.056f;
        const float aspect       = static_cast<float>(innerW) / static_cast<float>(innerH);

        for (int py = 0; py < kCellH; ++py) {
            if (y0 + py >= kAtlasHeight) break;
            float ny = (static_cast<float>(py - pad) + 0.5f) / static_cast<float>(innerH);
            for (int px = 0; px < kCellW; ++px) {
                if (x0 + px >= kAtlasWidth) break;
                float nx = (static_cast<float>(px - pad) + 0.5f) / static_cast<float>(innerW);
                Vec2 p(nx * aspect, ny);

                float minDist = 1e9f;
                for (const auto& seg : gs.segs) {
                    float d = distPointToSegment2D(p, Vec2(seg.x0 * aspect, seg.y0), Vec2(seg.x1 * aspect, seg.y1));
                    if (d < minDist) minDist = d;
                }

                float fillAlpha    = 1.0f - smoothstepf(halfStroke - aaWidth, halfStroke + aaWidth, minDist);
                float outlineAlpha = 1.0f - smoothstepf(halfStroke + outlineWidth * 0.35f,
                                                        halfStroke + outlineWidth + aaWidth * 1.6f, minDist);

                size_t dstIdx = static_cast<size_t>(((y0 + py) * kAtlasWidth + (x0 + px)) * 2);
                pixelsRG8_[dstIdx + 0] = static_cast<uint8_t>(clampf(fillAlpha * 255.0f, 0.0f, 255.0f));
                pixelsRG8_[dstIdx + 1] = static_cast<uint8_t>(clampf(outlineAlpha * 255.0f, 0.0f, 255.0f));
            }
        }
    };

    for (uint32_t cp = 0x20u; cp <= 0x7Eu; ++cp) rasterizeSlot(mapCodepointToSlot(cp), cp);
    rasterizeSlot(95, 0x2013u);
    rasterizeSlot(96, 0x2014u);
    rasterizeSlot(97, 0x00B0u);
    rasterizeSlot(98, 0x00D7u);
    rasterizeSlot(99, 0x2022u);
}

const GlyphMetric& VectorFont::lookupGlyph(uint32_t codepoint) const {
    return glyphs_[mapCodepointToSlot(codepoint)];
}

float VectorFont::measureTextWidth(std::string_view utf8Text, float fontSizePx) const {
    float w = 0.0f;
    size_t cursor = 0;
    while (cursor < utf8Text.size()) {
        uint32_t cp = decodeNextUtf8(utf8Text, cursor);
        if (cp == 0) break;
        const GlyphMetric& gm = lookupGlyph(cp);
        w += gm.advanceEm * fontSizePx;
    }
    return w;
}

void UiBatch::drawRect(float x, float y, float w, float h, const Vec4& color) {
    uint32_t base = static_cast<uint32_t>(vertices_.size());
    vertices_.push_back({{x,     y},     {0, 0}, color, 0});
    vertices_.push_back({{x + w, y},     {1, 0}, color, 0});
    vertices_.push_back({{x + w, y + h}, {1, 1}, color, 0});
    vertices_.push_back({{x,     y + h}, {0, 1}, color, 0});
    indices_.push_back(base + 0); indices_.push_back(base + 1); indices_.push_back(base + 2);
    indices_.push_back(base + 0); indices_.push_back(base + 2); indices_.push_back(base + 3);
}

void UiBatch::drawBorderedCard(float x, float y, float w, float h, const Vec4& bgCol, const Vec4& borderCol, float borderPx) {
    drawRect(x, y, w, h, bgCol);
    drawRect(x, y, w, borderPx, borderCol);
    drawRect(x, y + h - borderPx, w, borderPx, borderCol);
    drawRect(x, y + borderPx, borderPx, h - borderPx * 2.0f, borderCol);
    drawRect(x + w - borderPx, y + borderPx, borderPx, h - borderPx * 2.0f, borderCol);
}

void UiBatch::drawTriangle(const Vec2& a, const Vec2& b, const Vec2& c, const Vec4& color) {
    uint32_t base = static_cast<uint32_t>(vertices_.size());
    vertices_.push_back({a, {0, 0}, color, 0});
    vertices_.push_back({b, {1, 0}, color, 0});
    vertices_.push_back({c, {0, 1}, color, 0});
    indices_.push_back(base + 0);
    indices_.push_back(base + 1);
    indices_.push_back(base + 2);
}

void UiBatch::drawQuadPoints(const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& d, const Vec4& color) {
    uint32_t base = static_cast<uint32_t>(vertices_.size());
    vertices_.push_back({a, {0, 0}, color, 0});
    vertices_.push_back({b, {1, 0}, color, 0});
    vertices_.push_back({c, {1, 1}, color, 0});
    vertices_.push_back({d, {0, 1}, color, 0});
    indices_.push_back(base + 0); indices_.push_back(base + 1); indices_.push_back(base + 2);
    indices_.push_back(base + 0); indices_.push_back(base + 2); indices_.push_back(base + 3);
}

void UiBatch::drawLine(const Vec2& a, const Vec2& b, float thicknessPx, const Vec4& color) {
    Vec2 dir = (b - a);
    float len = dir.length();
    if (len < 1e-4f) return;
    dir = dir * (1.0f / len);
    Vec2 nrm(-dir.y, dir.x);
    Vec2 off = nrm * (thicknessPx * 0.5f);

    uint32_t base = static_cast<uint32_t>(vertices_.size());
    vertices_.push_back({a - off, {0, 0}, color, 0});
    vertices_.push_back({b - off, {1, 0}, color, 0});
    vertices_.push_back({b + off, {1, 1}, color, 0});
    vertices_.push_back({a + off, {0, 1}, color, 0});
    indices_.push_back(base + 0); indices_.push_back(base + 1); indices_.push_back(base + 2);
    indices_.push_back(base + 0); indices_.push_back(base + 2); indices_.push_back(base + 3);
}

void UiBatch::drawArc(
    const Vec2& center, float radiusIn, float radiusOut,
    float angleStartRad, float angleEndRad, int segments, const Vec4& color)
{
    if (segments < 1) return;
    uint32_t base = static_cast<uint32_t>(vertices_.size());
    for (int i = 0; i <= segments; ++i) {
        float ang = lerpf(angleStartRad, angleEndRad, static_cast<float>(i) / segments);
        Vec2 d(std::cos(ang), std::sin(ang));
        vertices_.push_back({center + d * radiusIn,  {0, 0}, color, 0});
        vertices_.push_back({center + d * radiusOut, {1, 1}, color, 0});
    }
    for (int i = 0; i < segments; ++i) {
        uint32_t i0 = base + static_cast<uint32_t>(i * 2);
        indices_.push_back(i0 + 0); indices_.push_back(i0 + 1); indices_.push_back(i0 + 3);
        indices_.push_back(i0 + 0); indices_.push_back(i0 + 3); indices_.push_back(i0 + 2);
    }
}

void UiBatch::drawText(
    const VectorFont& font, std::string_view utf8Text,
    float x, float y, float fontSizePx, const Vec4& color)
{
    float penX = x;
    const float cellAspect = static_cast<float>(VectorFont::kCellW - 6) / static_cast<float>(VectorFont::kCellH - 6);
    const float quadW = fontSizePx * cellAspect * 1.15f;
    const float quadH = fontSizePx * 1.15f;

    size_t cursor = 0;
    while (cursor < utf8Text.size()) {
        uint32_t cp = VectorFont::decodeNextUtf8(utf8Text, cursor);
        if (cp == 0) break;
        const GlyphMetric& gm = font.lookupGlyph(cp);
        if (gm.valid && cp != ' ') {
            uint32_t base = static_cast<uint32_t>(vertices_.size());
            vertices_.push_back({{penX,         y},         {gm.u0, gm.v0}, color, 1});
            vertices_.push_back({{penX + quadW, y},         {gm.u1, gm.v0}, color, 1});
            vertices_.push_back({{penX + quadW, y + quadH}, {gm.u1, gm.v1}, color, 1});
            vertices_.push_back({{penX,         y + quadH}, {gm.u0, gm.v1}, color, 1});
            indices_.push_back(base + 0); indices_.push_back(base + 1); indices_.push_back(base + 2);
            indices_.push_back(base + 0); indices_.push_back(base + 2); indices_.push_back(base + 3);
        }
        penX += gm.advanceEm * fontSizePx;
    }
}

void UiBatch::drawTextCentered(
    const VectorFont& font, std::string_view utf8Text,
    float centerX, float y, float fontSizePx, const Vec4& color)
{
    float w = font.measureTextWidth(utf8Text, fontSizePx);
    drawText(font, utf8Text, centerX - w * 0.5f, y, fontSizePx, color);
}

void UiBatch::drawTextRight(
    const VectorFont& font, std::string_view utf8Text,
    float rightX, float y, float fontSizePx, const Vec4& color)
{
    float w = font.measureTextWidth(utf8Text, fontSizePx);
    drawText(font, utf8Text, rightX - w, y, fontSizePx, color);
}

} // namespace cv
