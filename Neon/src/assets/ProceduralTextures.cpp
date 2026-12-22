#include "assets/ProceduralTextures.h"
#include <cmath>
#include <algorithm>
#include <cstring>

namespace sc {

namespace {

inline uint8_t toByte(float v) {
    return static_cast<uint8_t>(clampf(v, 0.0f, 1.0f) * 255.0f + 0.5f);
}

inline void setPixel(ImageData& img, int x, int y, uint8_t r, uint8_t g, uint8_t b, uint8_t a = 255) {
    if (x < 0 || x >= img.width || y < 0 || y >= img.height) return;
    size_t idx = (static_cast<size_t>(y) * static_cast<size_t>(img.width) + static_cast<size_t>(x)) * static_cast<size_t>(img.channels);
    img.pixels[idx + 0] = r;
    if (img.channels >= 3) {
        img.pixels[idx + 1] = g;
        img.pixels[idx + 2] = b;
    }
    if (img.channels == 4) {
        img.pixels[idx + 3] = a;
    }
}

ImageData makeImage(int w, int h, bool srgb, int channels = 4) {
    ImageData img;
    img.width = w;
    img.height = h;
    img.channels = channels;
    img.srgb = srgb;
    img.pixels.assign(static_cast<size_t>(w) * static_cast<size_t>(h) * static_cast<size_t>(channels), 0u);
    return img;
}

ImageData heightToNormal(const std::vector<float>& h, int w, int ht, float strength) {
    ImageData n = makeImage(w, ht, false, 4);
    auto sample = [&](int x, int y) {
        x = ((x % w) + w) % w;
        y = ((y % ht) + ht) % ht;
        return h[static_cast<size_t>(y) * static_cast<size_t>(w) + static_cast<size_t>(x)];
    };
    for (int y = 0; y < ht; ++y) {
        for (int x = 0; x < w; ++x) {
            float dx = (sample(x + 1, y) - sample(x - 1, y)) * strength;
            float dy = (sample(x, y + 1) - sample(x, y - 1)) * strength;
            Vec3 nv = normalize(Vec3(-dx, -dy, 1.0f));
            setPixel(n, x, y,
                     toByte(nv.x * 0.5f + 0.5f),
                     toByte(nv.y * 0.5f + 0.5f),
                     toByte(nv.z * 0.5f + 0.5f), 255);
        }
    }
    return n;
}

float distToSegment2D(Vec2 p, Vec2 a, Vec2 b) {
    Vec2 ab = b - a;
    float l2 = dot(ab, ab);
    if (l2 < 1e-8f) return length(p - a);
    float t = clampf(dot(p - a, ab) / l2, 0.0f, 1.0f);
    Vec2 proj = a + ab * t;
    return length(p - proj);
}

struct StrokeSeg { float x0, y0, x1, y1; };

// Clean geometric vector glyph stroke definitions (ASCII 0-9, A-Z, punctuation, motorsport typography)
std::vector<StrokeSeg> getGlyphStrokes(uint32_t cp) {
    if (cp >= 'a' && cp <= 'z') cp = cp - 'a' + 'A';

    const float L = 0.17f, R = 0.83f, M = 0.50f;
    const float T = 0.14f, B = 0.86f, C = 0.50f;

    switch (cp) {
        case ' ': return {};
        // Digits
        case '0': return {{L,T+0.08f, L,B-0.08f}, {R,T+0.08f, R,B-0.08f}, {L+0.08f,T, R-0.08f,T}, {L+0.08f,B, R-0.08f,B},
                          {L,T+0.08f, L+0.08f,T}, {R,T+0.08f, R-0.08f,T}, {L,B-0.08f, L+0.08f,B}, {R,B-0.08f, R-0.08f,B},
                          {L+0.12f,B-0.14f, R-0.12f,T+0.14f}};
        case '1': return {{M,T, M,B}, {L+0.14f,T+0.16f, M,T}, {L+0.10f,B, R-0.10f,B}};
        case '2': return {{L,T+0.12f, L+0.12f,T}, {L+0.12f,T, R-0.12f,T}, {R-0.12f,T, R,T+0.12f},
                          {R,T+0.12f, R,C-0.06f}, {R,C-0.06f, L,B}, {L,B, R,B}};
        case '3': return {{L,T, R-0.08f,T}, {R-0.08f,T, R,T+0.10f}, {R,T+0.10f, R,C-0.06f}, {R,C-0.06f, M-0.06f,C},
                          {M-0.06f,C, R,C+0.06f}, {R,C+0.06f, R,B-0.10f}, {R,B-0.10f, R-0.08f,B}, {R-0.08f,B, L,B}};
        case '4': return {{R-0.12f,T, R-0.12f,B}, {R-0.12f,T, L,C+0.08f}, {L,C+0.08f, R,C+0.08f}};
        case '5': return {{R,T, L,T}, {L,T, L,C-0.04f}, {L,C-0.04f, R-0.10f,C-0.04f}, {R-0.10f,C-0.04f, R,C+0.08f},
                          {R,C+0.08f, R,B-0.10f}, {R,B-0.10f, R-0.10f,B}, {R-0.10f,B, L,B}};
        case '6': return {{R-0.08f,T, L+0.10f,T}, {L+0.10f,T, L,T+0.12f}, {L,T+0.12f, L,B-0.10f}, {L,B-0.10f, L+0.10f,B},
                          {L+0.10f,B, R-0.10f,B}, {R-0.10f,B, R,B-0.10f}, {R,B-0.10f, R,C+0.04f}, {R,C+0.04f, R-0.10f,C-0.04f},
                          {R-0.10f,C-0.04f, L,C-0.04f}};
        case '7': return {{L,T, R,T}, {R,T, M-0.04f,B}};
        case '8': return {{L+0.10f,T, R-0.10f,T}, {L+0.10f,B, R-0.10f,B}, {L+0.10f,C, R-0.10f,C},
                          {L,T+0.08f, L,C-0.06f}, {R,T+0.08f, R,C-0.06f}, {L,C+0.06f, L,B-0.08f}, {R,C+0.06f, R,B-0.08f},
                          {L,T+0.08f, L+0.10f,T}, {R,T+0.08f, R-0.10f,T}, {L,C-0.06f, L+0.10f,C}, {R,C-0.06f, R-0.10f,C},
                          {L,C+0.06f, L+0.10f,C}, {R,C+0.06f, R-0.10f,C}, {L,B-0.08f, L+0.10f,B}, {R,B-0.08f, R-0.10f,B}};
        case '9': return {{L+0.08f,B, R-0.10f,B}, {R-0.10f,B, R,B-0.12f}, {R,B-0.12f, R,T+0.10f}, {R,T+0.10f, R-0.10f,T},
                          {R-0.10f,T, L+0.10f,T}, {L+0.10f,T, L,T+0.10f}, {L,T+0.10f, L,C-0.02f}, {L,C-0.02f, L+0.10f,C+0.06f},
                          {L+0.10f,C+0.06f, R,C+0.06f}};

        // Latin A-Z
        case 'A': return {{L,B, M,T}, {M,T, R,B}, {L+0.12f,C+0.12f, R-0.12f,C+0.12f}};
        case 'B': return {{L,T, L,B}, {L,T, R-0.10f,T}, {R-0.10f,T, R,T+0.10f}, {R,T+0.10f, R,C-0.06f},
                          {R,C-0.06f, R-0.10f,C}, {L,C, R-0.10f,C}, {R-0.10f,C, R,C+0.08f}, {R,C+0.08f, R,B-0.10f},
                          {R,B-0.10f, R-0.10f,B}, {L,B, R-0.10f,B}};
        case 'C': return {{R,T+0.10f, R-0.10f,T}, {R-0.10f,T, L+0.12f,T}, {L+0.12f,T, L,T+0.12f},
                          {L,T+0.12f, L,B-0.12f}, {L,B-0.12f, L+0.12f,B}, {L+0.12f,B, R-0.10f,B}, {R-0.10f,B, R,B-0.10f}};
        case 'D': return {{L,T, L,B}, {L,T, R-0.16f,T}, {R-0.16f,T, R,T+0.16f}, {R,T+0.16f, R,B-0.16f},
                          {R,B-0.16f, R-0.16f,B}, {L,B, R-0.16f,B}};
        case 'E': return {{L,T, L,B}, {L,T, R,T}, {L,C, R-0.10f,C}, {L,B, R,B}};
        case 'F': return {{L,T, L,B}, {L,T, R,T}, {L,C, R-0.10f,C}};
        case 'G': return {{R,T+0.10f, R-0.10f,T}, {R-0.10f,T, L+0.12f,T}, {L+0.12f,T, L,T+0.12f}, {L,T+0.12f, L,B-0.12f},
                          {L,B-0.12f, L+0.12f,B}, {L+0.12f,B, R-0.08f,B}, {R-0.08f,B, R,B-0.10f}, {R,B-0.10f, R,C+0.04f},
                          {M+0.02f,C+0.04f, R,C+0.04f}};
        case 'H': return {{L,T, L,B}, {R,T, R,B}, {L,C, R,C}};
        case 'I': return {{M,T, M,B}, {L+0.14f,T, R-0.14f,T}, {L+0.14f,B, R-0.14f,B}};
        case 'J': return {{R,T, R,B-0.12f}, {R,B-0.12f, R-0.12f,B}, {R-0.12f,B, L+0.12f,B}, {L+0.12f,B, L,B-0.12f}, {L+0.18f,T, R,T}};
        case 'K': return {{L,T, L,B}, {R,T, L,C+0.06f}, {L+0.12f,C-0.02f, R,B}};
        case 'L': return {{L,T, L,B}, {L,B, R,B}};
        case 'M': return {{L,B, L,T}, {L,T, M,C+0.08f}, {M,C+0.08f, R,T}, {R,T, R,B}};
        case 'N': return {{L,B, L,T}, {L,T, R,B}, {R,B, R,T}};
        case 'O': return {{L,T+0.12f, L,B-0.12f}, {R,T+0.12f, R,B-0.12f}, {L+0.12f,T, R-0.12f,T}, {L+0.12f,B, R-0.12f,B},
                          {L,T+0.12f, L+0.12f,T}, {R,T+0.12f, R-0.12f,T}, {L,B-0.12f, L+0.12f,B}, {R,B-0.12f, R-0.12f,B}};
        case 'P': return {{L,T, L,B}, {L,T, R-0.10f,T}, {R-0.10f,T, R,T+0.10f}, {R,T+0.10f, R,C-0.04f},
                          {R,C-0.04f, R-0.10f,C+0.06f}, {L,C+0.06f, R-0.10f,C+0.06f}};
        case 'Q': return {{L,T+0.12f, L,B-0.12f}, {R,T+0.12f, R,B-0.12f}, {L+0.12f,T, R-0.12f,T}, {L+0.12f,B, R-0.12f,B},
                          {L,T+0.12f, L+0.12f,T}, {R,T+0.12f, R-0.12f,T}, {L,B-0.12f, L+0.12f,B}, {R,B-0.12f, R-0.12f,B},
                          {M+0.06f,C+0.14f, R+0.04f,B+0.04f}};
        case 'R': return {{L,T, L,B}, {L,T, R-0.10f,T}, {R-0.10f,T, R,T+0.10f}, {R,T+0.10f, R,C-0.04f},
                          {R,C-0.04f, R-0.10f,C+0.05f}, {L,C+0.05f, R-0.10f,C+0.05f}, {M+0.04f,C+0.05f, R,B}};
        case 'S': return {{R,T+0.08f, R-0.10f,T}, {R-0.10f,T, L+0.10f,T}, {L+0.10f,T, L,T+0.10f}, {L,T+0.10f, L,C-0.06f},
                          {L,C-0.06f, L+0.10f,C}, {L+0.10f,C, R-0.10f,C}, {R-0.10f,C, R,C+0.08f}, {R,C+0.08f, R,B-0.10f},
                          {R,B-0.10f, R-0.10f,B}, {R-0.10f,B, L+0.10f,B}, {L+0.10f,B, L,B-0.08f}};
        case 'T': return {{L,T, R,T}, {M,T, M,B}};
        case 'U': return {{L,T, L,B-0.12f}, {L,B-0.12f, L+0.12f,B}, {L+0.12f,B, R-0.12f,B}, {R-0.12f,B, R,B-0.12f}, {R,B-0.12f, R,T}};
        case 'V': return {{L,T, M,B}, {M,B, R,T}};
        case 'W': return {{L,T, L+0.16f,B}, {L+0.16f,B, M,C-0.02f}, {M,C-0.02f, R-0.16f,B}, {R-0.16f,B, R,T}};
        case 'X': return {{L,T, R,B}, {R,T, L,B}};
        case 'Y': return {{L,T, M,C+0.02f}, {R,T, M,C+0.02f}, {M,C+0.02f, M,B}};
        case 'Z': return {{L,T, R,T}, {R,T, L,B}, {L,B, R,B}};

        // Punctuation & symbols
        case '.': return {{M-0.02f,B-0.04f, M+0.02f,B-0.04f}};
        case ',': return {{M+0.02f,B-0.08f, M-0.06f,B+0.06f}};
        case ':': return {{M-0.02f,C-0.14f, M+0.02f,C-0.14f}, {M-0.02f,B-0.10f, M+0.02f,B-0.10f}};
        case ';': return {{M-0.02f,C-0.14f, M+0.02f,C-0.14f}, {M+0.02f,B-0.10f, M-0.06f,B+0.04f}};
        case '-': case 0x2013u: case 0x2014u: return {{L+0.06f,C, R-0.06f,C}};
        case '+': return {{L+0.08f,C, R-0.08f,C}, {M,C-0.22f, M,C+0.22f}};
        case '/': return {{L+0.08f,B, R-0.08f,T}};
        case '\\': return {{L+0.08f,T, R-0.08f,B}};
        case '%': return {{L+0.08f,B, R-0.08f,T}, {L+0.12f,T+0.10f, L+0.16f,T+0.10f}, {R-0.16f,B-0.10f, R-0.12f,B-0.10f}};
        case '!': return {{M,T, M,C+0.14f}, {M-0.01f,B-0.04f, M+0.01f,B-0.04f}};
        case '?': return {{L+0.08f,T+0.10f, L+0.18f,T}, {L+0.18f,T, R-0.12f,T}, {R-0.12f,T, R,T+0.12f},
                          {R,T+0.12f, M,C+0.06f}, {M,C+0.06f, M,C+0.18f}, {M-0.01f,B-0.04f, M+0.01f,B-0.04f}};
        case '(': return {{M+0.12f,T, M-0.08f,C}, {M-0.08f,C, M+0.12f,B}};
        case ')': return {{M-0.12f,T, M+0.08f,C}, {M+0.08f,C, M-0.12f,B}};
        case '[': return {{M+0.10f,T, M-0.10f,T}, {M-0.10f,T, M-0.10f,B}, {M-0.10f,B, M+0.10f,B}};
        case ']': return {{M-0.10f,T, M+0.10f,T}, {M+0.10f,T, M+0.10f,B}, {M+0.10f,B, M-0.10f,B}};
        case '=': return {{L+0.08f,C-0.10f, R-0.08f,C-0.10f}, {L+0.08f,C+0.10f, R-0.08f,C+0.10f}};
        case '|': return {{M,T, M,B}};
        case '_': return {{L,B, R,B}};
        case '<': return {{R-0.08f,T+0.12f, L+0.08f,C}, {L+0.08f,C, R-0.08f,B-0.12f}};
        case '>': return {{L+0.08f,T+0.12f, R-0.08f,C}, {R-0.08f,C, L+0.08f,B-0.12f}};
        case 0x00B0u: return {{M-0.08f,T+0.06f, M+0.08f,T+0.06f}, {M+0.08f,T+0.06f, M+0.08f,T+0.22f},
                              {M+0.08f,T+0.22f, M-0.08f,T+0.22f}, {M-0.08f,T+0.22f, M-0.08f,T+0.06f}};
        default: return {{L,T, R,T}, {R,T, R,B}, {R,B, L,B}, {L,B, L,T}};
    }
}

void rasterizeStringIntoRGBA(ImageData& img, int x0, int y0, int charW, int charH, int spacing,
                             const std::string& text, uint8_t r, uint8_t g, uint8_t b, float strokeRadius = 0.088f) {
    size_t idx = 0;
    int cx = x0;
    while (idx < text.size()) {
        uint32_t cp = nextUtf8Codepoint(text, idx);
        auto strokes = getGlyphStrokes(cp);
        for (int py = 0; py < charH; ++py) {
            float ny = (static_cast<float>(py) + 0.5f) / static_cast<float>(charH);
            for (int px = 0; px < charW; ++px) {
                float nx = (static_cast<float>(px) + 0.5f) / static_cast<float>(charW);
                float minD = 1e9f;
                for (const auto& s : strokes) {
                    minD = std::min(minD, distToSegment2D({nx, ny}, {s.x0, s.y0}, {s.x1, s.y1}));
                }
                float cov = 1.0f - smoothstep(strokeRadius - 0.025f, strokeRadius + 0.025f, minD);
                if (cov > 0.01f) {
                    int dx = cx + px;
                    int dy = y0 + py;
                    if (dx >= 0 && dx < img.width && dy >= 0 && dy < img.height) {
                        size_t o = (static_cast<size_t>(dy) * static_cast<size_t>(img.width) + static_cast<size_t>(dx)) * 4;
                        img.pixels[o + 0] = static_cast<uint8_t>(lerpf(img.pixels[o + 0], r, cov));
                        img.pixels[o + 1] = static_cast<uint8_t>(lerpf(img.pixels[o + 1], g, cov));
                        img.pixels[o + 2] = static_cast<uint8_t>(lerpf(img.pixels[o + 2], b, cov));
                    }
                }
            }
        }
        cx += charW + spacing;
    }
}

FontAtlas generateFontAtlas() {
    FontAtlas atlas;
    std::vector<uint32_t> codepoints;
    for (uint32_t c = 32; c <= 126; ++c) codepoints.push_back(c);
    codepoints.push_back(0x2014u); // Em dash
    codepoints.push_back(0x00B0u); // Degree symbol

    constexpr int CELL_W = 32;
    constexpr int CELL_H = 40;
    constexpr int COLS = 16;
    constexpr int ROWS = 7; // 112 cells (>= 97 ASCII + symbols)
    constexpr int ATLAS_W = COLS * CELL_W; // 512
    constexpr int ATLAS_H = ROWS * CELL_H; // 280

    atlas.sdfImage = makeImage(ATLAS_W, ATLAS_H, false, 1);

    for (size_t i = 0; i < codepoints.size(); ++i) {
        int col = static_cast<int>(i % COLS);
        int row = static_cast<int>(i / COLS);
        int x0 = col * CELL_W;
        int y0 = row * CELL_H;

        uint32_t cp = codepoints[i];
        auto strokes = getGlyphStrokes(cp);
        const float strokeHalfW = 0.072f;
        const float sdfRange = 0.22f;

        for (int py = 0; py < CELL_H; ++py) {
            float ny = (static_cast<float>(py) + 0.5f) / static_cast<float>(CELL_H);
            for (int px = 0; px < CELL_W; ++px) {
                float nx = (static_cast<float>(px) + 0.5f) / static_cast<float>(CELL_W);
                float minD = 1e9f;
                for (const auto& s : strokes) {
                    minD = std::min(minD, distToSegment2D({nx, ny}, {s.x0, s.y0}, {s.x1, s.y1}));
                }
                float signedD = strokeHalfW - minD;
                float val = clampf(0.5f + signedD / (2.0f * sdfRange), 0.0f, 1.0f);
                atlas.sdfImage.pixels[static_cast<size_t>(y0 + py) * ATLAS_W + static_cast<size_t>(x0 + px)] = toByte(val);
            }
        }

        GlyphInfo gi;
        gi.u0 = static_cast<float>(x0) / static_cast<float>(ATLAS_W);
        gi.v0 = static_cast<float>(y0) / static_cast<float>(ATLAS_H);
        gi.u1 = static_cast<float>(x0 + CELL_W) / static_cast<float>(ATLAS_W);
        gi.v1 = static_cast<float>(y0 + CELL_H) / static_cast<float>(ATLAS_H);
        gi.advance = (cp == ' ' || cp == 'I' || cp == '.' || cp == ':' || cp == '!' || cp == '|') ? 0.46f : 0.72f;
        atlas.glyphs[cp] = gi;
    }

    for (uint32_t c = 'a'; c <= 'z'; ++c) atlas.glyphs[c] = atlas.glyphs[c - 'a' + 'A'];
    atlas.glyphs[0x2013u] = atlas.glyphs['-'];
    return atlas;
}

MaterialTextureSet genAsphalt() {
    constexpr int S = 512;
    MaterialTextureSet m;
    m.albedo = makeImage(S, S, true);
    m.orm = makeImage(S, S, false);
    std::vector<float> h(S * S);

    for (int y = 0; y < S; ++y) {
        float v = static_cast<float>(y) / S;
        for (int x = 0; x < S; ++x) {
            float u = static_cast<float>(x) / S;
            float coarse = noise::fbmTile2D(u, v, 6, 4, 101u);
            float fine   = noise::fbmTile2D(u, v, 32, 3, 202u);
            float pebble = noise::worleyTile2D(u, v, 64, 303u);
            float micro  = noise::worleyTile2D(u, v, 128, 353u);
            float crackW = noise::worleyTile2D(u + coarse * 0.04f, v + fine * 0.04f, 6, 404u);
            float crack = smoothstep(0.020f, 0.005f, std::fabs(crackW - 0.34f)) * smoothstep(0.60f, 0.78f, coarse) * 0.48f;
            float patch = smoothstep(0.66f, 0.76f, noise::fbmTile2D(u, v, 3, 3, 505u));

            // Fine mineral aggregate stone feel inspired by realistic weathered tarmac
            float grain = (1.0f - pebble) * 0.45f + (1.0f - micro) * 0.25f + fine * 0.30f;
            float baseTone = lerpf(0.18f, 0.285f, coarse * 0.48f + grain * 0.52f);
            baseTone = lerpf(baseTone, baseTone * 0.87f, patch * 0.45f);
            baseTone *= (1.0f - crack * 0.42f);

            float speckle = smoothstep(0.76f, 0.94f, (1.0f - micro) * 0.6f + fine * 0.4f) * 0.075f;
            float r = baseTone * 1.03f + speckle;
            float g = baseTone * 1.01f + speckle;
            float b = baseTone * 0.99f + speckle;

            setPixel(m.albedo, x, y, toByte(r), toByte(g), toByte(b), 255);
            float ao = 1.0f - crack * 0.28f - (1.0f - grain) * 0.14f;
            float rough = clampf(0.86f - grain * 0.11f + patch * 0.05f - crack * 0.22f, 0.52f, 0.96f);
            setPixel(m.orm, x, y, toByte(ao), toByte(rough), 0, 255);
            h[static_cast<size_t>(y) * S + x] = grain * 0.34f + coarse * 0.14f - crack * 0.30f;
        }
    }
    m.normal = heightToNormal(h, S, S, 2.7f);
    return m;
}

MaterialTextureSet genCurb() {
    constexpr int S = 256;
    MaterialTextureSet m;
    m.albedo = makeImage(S, S, true);
    m.orm = makeImage(S, S, false);
    std::vector<float> h(S * S);

    for (int y = 0; y < S; ++y) {
        float v = static_cast<float>(y) / S;
        bool isRed = (std::fmod(v * 2.0f, 2.0f) < 1.0f);
        float ridgePhase = std::fmod(v * 8.0f, 1.0f);
        float ridgeH = smoothstep(0.05f, 0.25f, ridgePhase) * (1.0f - smoothstep(0.75f, 0.95f, ridgePhase));
        for (int x = 0; x < S; ++x) {
            float u = static_cast<float>(x) / S;
            float wear = noise::fbmTile2D(u, v, 8, 4, 611u);
            float scuff = smoothstep(0.55f, 0.85f, noise::fbmTile2D(u, v, 16, 3, 711u)) * smoothstep(0.15f, 0.75f, u);
            Vec3 col = isRed ? Vec3(0.76f, 0.13f, 0.11f) : Vec3(0.86f, 0.84f, 0.78f);
            col = lerp(col, Vec3(0.45f, 0.43f, 0.40f), wear * 0.25f);
            col = lerp(col, Vec3(0.10f, 0.10f, 0.11f), scuff * 0.42f);
            setPixel(m.albedo, x, y, toByte(col.x), toByte(col.y), toByte(col.z), 255);
            setPixel(m.orm, x, y, toByte(0.85f + 0.15f * ridgeH), toByte(0.72f + 0.16f * wear), 0, 255);
            h[static_cast<size_t>(y) * S + x] = ridgeH * 0.75f + wear * 0.2f;
        }
    }
    m.normal = heightToNormal(h, S, S, 5.5f);
    return m;
}

MaterialTextureSet genTerrainGrass() {
    constexpr int S = 512;
    MaterialTextureSet m;
    m.albedo = makeImage(S, S, true);
    m.orm = makeImage(S, S, false);
    std::vector<float> h(S * S);

    for (int y = 0; y < S; ++y) {
        float v = static_cast<float>(y) / S;
        for (int x = 0; x < S; ++x) {
            float u = static_cast<float>(x) / S;
            float macro = noise::fbmTile2D(u, v, 5, 4, 801u);
            float detail = noise::fbmTile2D(u, v, 24, 3, 809u);
            float blade = noise::worleyTile2D(u, v, 48, 811u);
            Vec3 lushGrass(0.22f, 0.35f, 0.13f);
            Vec3 dryGrass(0.42f, 0.37f, 0.19f);
            Vec3 gravelDirt(0.48f, 0.41f, 0.32f);
            Vec3 col = lerp(lushGrass, dryGrass, smoothstep(0.32f, 0.72f, macro));
            col = lerp(col, gravelDirt, smoothstep(0.68f, 0.90f, detail) * 0.45f);
            col *= (0.84f + 0.32f * (1.0f - blade));
            setPixel(m.albedo, x, y, toByte(col.x), toByte(col.y), toByte(col.z), 255);
            setPixel(m.orm, x, y, toByte(0.74f + 0.26f * detail), toByte(0.88f + 0.08f * macro), 0, 255);
            h[static_cast<size_t>(y) * S + x] = detail * 0.6f + (1.0f - blade) * 0.4f;
        }
    }
    m.normal = heightToNormal(h, S, S, 4.2f);
    return m;
}

MaterialTextureSet genCliffRock() {
    constexpr int S = 512;
    MaterialTextureSet m;
    m.albedo = makeImage(S, S, true);
    m.orm = makeImage(S, S, false);
    std::vector<float> h(S * S);

    for (int y = 0; y < S; ++y) {
        float v = static_cast<float>(y) / S;
        for (int x = 0; x < S; ++x) {
            float u = static_cast<float>(x) / S;
            float warp = noise::fbmTile2D(u, v, 4, 3, 901u) * 0.14f;
            float strata = std::sin((v + warp) * TWO_PI * 7.0f) * 0.5f + 0.5f;
            float block = noise::worleyTile2D(u, v, 10, 911u);
            float grit  = noise::fbmTile2D(u, v, 20, 4, 921u);
            float crevice = smoothstep(0.18f, 0.03f, block);

            Vec3 paleStone(0.74f, 0.68f, 0.57f);
            Vec3 warmOchre(0.58f, 0.51f, 0.40f);
            Vec3 shadowCrevice(0.26f, 0.23f, 0.20f);
            Vec3 col = lerp(warmOchre, paleStone, strata * 0.65f + grit * 0.35f);
            col = lerp(col, shadowCrevice, crevice * 0.68f);

            setPixel(m.albedo, x, y, toByte(col.x), toByte(col.y), toByte(col.z), 255);
            setPixel(m.orm, x, y, toByte(1.0f - crevice * 0.55f), toByte(0.84f + 0.12f * grit), 0, 255);
            h[static_cast<size_t>(y) * S + x] = strata * 0.45f + grit * 0.35f - crevice * 0.8f;
        }
    }
    m.normal = heightToNormal(h, S, S, 6.2f);
    return m;
}

MaterialTextureSet genGuardrail() {
    constexpr int S = 256;
    MaterialTextureSet m;
    m.albedo = makeImage(S, S, true);
    m.orm = makeImage(S, S, false);
    std::vector<float> h(S * S);

    for (int y = 0; y < S; ++y) {
        float v = static_cast<float>(y) / S;
        float wWave = std::sin(v * TWO_PI * 2.0f);
        for (int x = 0; x < S; ++x) {
            float u = static_cast<float>(x) / S;
            float grime = noise::fbmTile2D(u, v, 8, 3, 1001u);
            float brushed = noise::fbmTile2D(u * 0.5f, v * 4.0f, 16, 2, 1009u);
            float base = lerpf(0.56f, 0.72f, brushed * 0.5f + 0.5f * (wWave * 0.5f + 0.5f));
            base *= (0.88f + 0.14f * grime);
            setPixel(m.albedo, x, y, toByte(base * 1.01f), toByte(base), toByte(base * 0.99f), 255);
            setPixel(m.orm, x, y, toByte(0.85f + 0.15f * (wWave * 0.5f + 0.5f)), toByte(0.34f + 0.24f * grime), toByte(0.82f), 255);
            h[static_cast<size_t>(y) * S + x] = wWave * 0.65f + brushed * 0.08f;
        }
    }
    m.normal = heightToNormal(h, S, S, 4.5f);
    return m;
}

MaterialTextureSet genConcrete() {
    constexpr int S = 512;
    MaterialTextureSet m;
    m.albedo = makeImage(S, S, true);
    m.orm = makeImage(S, S, false);
    std::vector<float> h(S * S);

    for (int y = 0; y < S; ++y) {
        float v = static_cast<float>(y) / S;
        for (int x = 0; x < S; ++x) {
            float u = static_cast<float>(x) / S;
            float n1 = noise::fbmTile2D(u, v, 6, 4, 1101u);
            float n2 = noise::fbmTile2D(u, v, 24, 3, 1109u);
            float seamU = smoothstep(0.014f, 0.002f, std::fabs(std::fmod(u * 2.0f, 1.0f) - 0.5f));
            float seamV = smoothstep(0.014f, 0.002f, std::fabs(std::fmod(v * 2.0f, 1.0f) - 0.5f));
            float seam = std::max(seamU, seamV);
            float streak = noise::fbmTile2D(u * 4.0f, v * 0.5f, 8, 3, 1121u);

            float c = lerpf(0.52f, 0.64f, n1 * 0.65f + n2 * 0.35f) * (0.90f + 0.12f * streak);
            c *= (1.0f - seam * 0.35f);
            setPixel(m.albedo, x, y, toByte(c * 1.02f), toByte(c * 1.00f), toByte(c * 0.96f), 255);
            setPixel(m.orm, x, y, toByte(1.0f - seam * 0.4f), toByte(0.78f + 0.14f * n2), 0, 255);
            h[static_cast<size_t>(y) * S + x] = n2 * 0.3f - seam * 0.7f;
        }
    }
    m.normal = heightToNormal(h, S, S, 3.5f);
    return m;
}

MaterialTextureSet genBark() {
    constexpr int S = 256;
    MaterialTextureSet m;
    m.albedo = makeImage(S, S, true);
    m.orm = makeImage(S, S, false);
    std::vector<float> h(S * S);

    for (int y = 0; y < S; ++y) {
        float v = static_cast<float>(y) / S;
        for (int x = 0; x < S; ++x) {
            float u = static_cast<float>(x) / S;
            float ridge = noise::fbmTile2D(u * 2.0f, v * 0.5f, 8, 4, 1201u);
            float crack = smoothstep(0.32f, 0.18f, ridge);
            Vec3 barkLight(0.34f, 0.23f, 0.16f);
            Vec3 barkDark(0.14f, 0.10f, 0.08f);
            Vec3 col = lerp(barkLight, barkDark, crack * 0.8f);
            setPixel(m.albedo, x, y, toByte(col.x), toByte(col.y), toByte(col.z), 255);
            setPixel(m.orm, x, y, toByte(1.0f - crack * 0.5f), toByte(0.90f), 0, 255);
            h[static_cast<size_t>(y) * S + x] = ridge;
        }
    }
    m.normal = heightToNormal(h, S, S, 5.5f);
    return m;
}

MaterialTextureSet genPineFoliage() {
    constexpr int S = 256;
    MaterialTextureSet m;
    m.albedo = makeImage(S, S, true);
    m.orm = makeImage(S, S, false);
    std::vector<float> h(S * S, 0.0f);

    Rng rng(0x72EE52026ULL);
    for (int y = 0; y < S; ++y) {
        for (int x = 0; x < S; ++x) {
            setPixel(m.albedo, x, y, 26, 54, 24, 0);
            setPixel(m.orm, x, y, 210, 200, 0, 255);
        }
    }

    auto paintNeedle = [&](float x0, float y0, float x1, float y1, float rad, Vec3 col) {
        int minX = std::max(0, static_cast<int>(std::floor(std::min(x0, x1) - rad - 1)));
        int maxX = std::min(S - 1, static_cast<int>(std::ceil(std::max(x0, x1) + rad + 1)));
        int minY = std::max(0, static_cast<int>(std::floor(std::min(y0, y1) - rad - 1)));
        int maxY = std::min(S - 1, static_cast<int>(std::ceil(std::max(y0, y1) + rad + 1)));
        for (int y = minY; y <= maxY; ++y) {
            for (int x = minX; x <= maxX; ++x) {
                float d = distToSegment2D({static_cast<float>(x), static_cast<float>(y)}, {x0, y0}, {x1, y1});
                if (d < rad) {
                    float a = 1.0f - smoothstep(rad * 0.45f, rad, d);
                    size_t o = (static_cast<size_t>(y) * S + x) * 4;
                    uint8_t curA = m.albedo.pixels[o + 3];
                    uint8_t newA = static_cast<uint8_t>(std::min(255.0f, static_cast<float>(curA) + a * 255.0f));
                    m.albedo.pixels[o + 0] = static_cast<uint8_t>(lerpf(m.albedo.pixels[o + 0], col.x * 255.0f, a));
                    m.albedo.pixels[o + 1] = static_cast<uint8_t>(lerpf(m.albedo.pixels[o + 1], col.y * 255.0f, a));
                    m.albedo.pixels[o + 2] = static_cast<uint8_t>(lerpf(m.albedo.pixels[o + 2], col.z * 255.0f, a));
                    m.albedo.pixels[o + 3] = newA;
                    h[static_cast<size_t>(y) * S + x] = std::max(h[static_cast<size_t>(y) * S + x], a);
                }
            }
        }
    };

    // Richer fuller Mediterranean stone pine needle clusters
    for (int c = 0; c < 24; ++c) {
        float ang = rng.range(0.0f, TWO_PI);
        float rad = (c < 6) ? rng.range(0.0f, 36.0f) : rng.range(32.0f, 86.0f);
        float cx = 128.0f + std::cos(ang) * rad;
        float cy = 128.0f + std::sin(ang) * rad;
        int needles = rng.rangeInt(24, 36);
        float tint = rng.range(0.80f, 1.18f);
        for (int k = 0; k < needles; ++k) {
            float na = (static_cast<float>(k) / needles) * TWO_PI + rng.range(-0.15f, 0.15f);
            float nl = rng.range(20.0f, 40.0f);
            Vec3 col(0.11f * tint, 0.27f * tint, 0.10f * tint);
            if (k % 3 == 0) col = Vec3(0.17f * tint, 0.35f * tint, 0.13f * tint);
            paintNeedle(cx, cy, cx + std::cos(na) * nl, cy + std::sin(na) * nl, rng.range(2.4f, 4.0f), col);
        }
    }
    m.normal = heightToNormal(h, S, S, 2.5f);
    return m;
}

MaterialTextureSet genSignAtlas() {
    constexpr int W = 1024, H = 512;
    MaterialTextureSet m;
    m.albedo = makeImage(W, H, true);
    m.orm = makeImage(W, H, false);
    m.normal = makeImage(W, H, false);

    for (int y = 0; y < H; ++y) {
        for (int x = 0; x < W; ++x) {
            setPixel(m.albedo, x, y, 240, 240, 240, 255);
            setPixel(m.normal, x, y, 128, 128, 255, 255);
            setPixel(m.orm, x, y, 255, 90, 20, 255);
        }
    }

    auto fillRect = [&](int x0, int y0, int rw, int rh, uint8_t r, uint8_t g, uint8_t b) {
        for (int y = y0; y < y0 + rh && y < H; ++y)
            for (int x = x0; x < x0 + rw && x < W; ++x)
                setPixel(m.albedo, x, y, r, g, b, 255);
    };

    // Top row: 150m, 100m, 50m braking boards & yellow/black chevron sign
    const char* labels[3] = {"150", "100", "50"};
    for (int i = 0; i < 3; ++i) {
        int ox = i * 256;
        fillRect(ox, 0, 256, 256, 244, 244, 240);
        fillRect(ox, 0, 256, 16, 200, 28, 24);
        fillRect(ox, 240, 256, 16, 200, 28, 24);
        fillRect(ox, 16, 10, 224, 24, 24, 28);
        fillRect(ox + 246, 16, 10, 224, 24, 24, 28);
        int bars = 3 - i;
        for (int bIdx = 0; bIdx < bars; ++bIdx) {
            fillRect(ox + 28, 198 - bIdx * 20, 200, 11, 200, 28, 24);
        }
        int len = static_cast<int>(std::strlen(labels[i]));
        int cw = (len == 3) ? 62 : 78;
        int startX = ox + (256 - len * cw - (len - 1) * 6) / 2;
        rasterizeStringIntoRGBA(m.albedo, startX, 34, cw, 102, 6, labels[i], 18, 20, 24, 0.095f);
    }

    // Quadrant [768..1024, 0..256]: Yellow/Black directional chevron sign
    fillRect(768, 0, 256, 256, 246, 192, 18);
    for (int y = 0; y < 256; ++y) {
        float dy = std::fabs(static_cast<float>(y) - 128.0f);
        for (int x = 0; x < 256; ++x) {
            float shift = static_cast<float>(x) + dy * 0.95f;
            bool stripe = (std::fmod(shift, 128.0f) < 62.0f);
            if (stripe) setPixel(m.albedo, 768 + x, y, 20, 22, 26, 255);
        }
    }

    // Banner [0..512, 256..384]: "SOLARIS CORSA" Start/Finish Arch Banner
    fillRect(0, 256, 512, 128, 16, 24, 42);
    fillRect(0, 256, 512, 10, 205, 32, 38);
    fillRect(0, 374, 512, 10, 232, 182, 54);
    rasterizeStringIntoRGBA(m.albedo, 24, 284, 33, 66, 3, "SOLARIS CORSA", 246, 248, 252, 0.09f);

    // 4 Custom License Plates stacked in [512..768, 256..512] (each 256 x 64 -> crisp 4:1 ratio!):
    //   Slot 0 (Player Red):        v in [0.500..0.625] -> "SOL-26G"
    //   Slot 1 (Blue Expert):       v in [0.625..0.750] -> "APX-01B"
    //   Slot 2 (Green Intermed.):   v in [0.750..0.875] -> "VRD-02G"
    //   Slot 3 (Yellow Rookie):     v in [0.875..1.000] -> "VLT-03Y"
    struct PlateSpec { const char* code; uint8_t br, bg, bb; };
    const PlateSpec plates[4] = {
        {"SOL-26G", 205, 26, 30},
        {"APX-01B", 24, 88, 215},
        {"VRD-02G", 18, 138, 68},
        {"VLT-03Y", 228, 175, 18},
    };
    for (int p = 0; p < 4; ++p) {
        int py = 256 + p * 64;
        fillRect(512, py, 256, 64, 238, 240, 242);
        fillRect(512, py, 256, 4, 20, 20, 24);
        fillRect(512, py + 60, 256, 4, 20, 20, 24);
        fillRect(512, py + 4, 30, 56, plates[p].br, plates[p].bg, plates[p].bb);
        fillRect(522, py + 14, 10, 10, 245, 245, 245);
        rasterizeStringIntoRGBA(m.albedo, 550, py + 11, 27, 42, 3, plates[p].code, 18, 20, 24, 0.095f);
    }

    // Checkered flag pattern [768..1024, 256..384]
    for (int y = 256; y < 384; ++y) {
        for (int x = 768; x < 1024; ++x) {
            bool w = (((x / 32) + (y / 32)) % 2) == 0;
            uint8_t c = w ? 242 : 20;
            setPixel(m.albedo, x, y, c, c, c, 255);
        }
    }

    // Gallery interior safety chevron strip [0..512, 384..512]
    fillRect(0, 384, 512, 128, 228, 138, 24);
    for (int y = 384; y < 512; ++y) {
        for (int x = 0; x < 512; ++x) {
            if (((x + y) / 48) % 2 == 0) setPixel(m.albedo, x, y, 28, 26, 24, 255);
        }
    }

    return m;
}

MaterialTextureSet genTireTread() {
    constexpr int S = 256;
    MaterialTextureSet m;
    m.albedo = makeImage(S, S, true);
    m.orm = makeImage(S, S, false);
    std::vector<float> h(S * S);

    for (int y = 0; y < S; ++y) {
        float v = static_cast<float>(y) / S;
        for (int x = 0; x < S; ++x) {
            float u = static_cast<float>(x) / S;
            float groove = 0.0f;
            const float chPos[4] = {0.22f, 0.41f, 0.59f, 0.78f};
            for (float cp : chPos) {
                groove = std::max(groove, 1.0f - smoothstep(0.015f, 0.032f, std::fabs(u - cp)));
            }
            float sipePhase = std::fmod(v * 14.0f + std::fabs(u - 0.5f) * 2.4f, 1.0f);
            float sipe = (1.0f - smoothstep(0.04f, 0.11f, std::fabs(sipePhase - 0.5f))) * smoothstep(0.08f, 0.16f, std::fabs(u - 0.5f));
            float cut = std::max(groove, sipe * 0.75f);
            float grain = noise::fbmTile2D(u, v, 16, 3, 1401u);

            float rubber = lerpf(0.085f, 0.035f, cut) * (0.90f + 0.16f * grain);
            setPixel(m.albedo, x, y, toByte(rubber), toByte(rubber), toByte(rubber * 1.02f), 255);
            setPixel(m.orm, x, y, toByte(1.0f - cut * 0.6f), toByte(0.76f + 0.14f * cut), 0, 255);
            h[static_cast<size_t>(y) * S + x] = 1.0f - cut * 0.85f + grain * 0.06f;
        }
    }
    m.normal = heightToNormal(h, S, S, 4.5f);
    return m;
}

MaterialTextureSet genBrakeRotor() {
    constexpr int S = 256;
    MaterialTextureSet m;
    m.albedo = makeImage(S, S, true);
    m.orm = makeImage(S, S, false);
    std::vector<float> h(S * S);

    for (int y = 0; y < S; ++y) {
        for (int x = 0; x < S; ++x) {
            float dx = (static_cast<float>(x) / S - 0.5f) * 2.0f;
            float dy = (static_cast<float>(y) / S - 0.5f) * 2.0f;
            float r = std::sqrt(dx * dx + dy * dy);
            float a = std::atan2(dy, dx);
            float brush = std::sin(r * 160.0f) * 0.5f + 0.5f;
            float slotPhase = std::fmod((a + PI) / TWO_PI * 8.0f + r * 0.45f, 1.0f);
            float slot = (r > 0.45f && r < 0.94f) ? (1.0f - smoothstep(0.015f, 0.035f, std::fabs(slotPhase - 0.5f))) : 0.0f;
            float col = lerpf(0.55f, 0.68f, brush) * (1.0f - slot * 0.65f);
            if (r < 0.42f) col = 0.22f;
            setPixel(m.albedo, x, y, toByte(col), toByte(col * 0.99f), toByte(col * 0.98f), 255);
            setPixel(m.orm, x, y, toByte(1.0f - slot * 0.6f), toByte(0.28f + slot * 0.4f), toByte(0.92f), 255);
            h[static_cast<size_t>(y) * S + x] = brush * 0.25f - slot * 0.8f;
        }
    }
    m.normal = heightToNormal(h, S, S, 3.0f);
    return m;
}

ImageData genParticleAtlas() {
    // 512x512 2x2 procedural sprite atlas:
    //   (0,0) = Soft wispy fBM tire smoke / wake mist (feathered, never cotton-ball circles!)
    //   (1,0) = Crisp multi-droplet breaking water spray cluster
    //   (0,1) = Concentric ground water wake ripple ring
    //   (1,1) = Bright compact spark / pebble core
    constexpr int S = 512;
    constexpr int H = 256;
    ImageData img = makeImage(S, S, false);

    // Quadrant (0,0): Wispy multi-octave smoke & mist plume
    for (int y = 0; y < H; ++y) {
        for (int x = 0; x < H; ++x) {
            float u = (static_cast<float>(x) + 0.5f) / H * 2.0f - 1.0f;
            float v = (static_cast<float>(y) + 0.5f) / H * 2.0f - 1.0f;
            float r = std::sqrt(u * u + v * v);
            float n1 = noise::fbm2D(u * 2.2f + 4.1f, v * 2.2f - 2.3f, 4, 1777u);
            float n2 = noise::fbm2D(u * 5.0f - 1.7f, v * 5.0f + 3.4f, 3, 2917u);
            // Very soft feathered radial falloff broken up by wispy curls
            float radial = 1.0f - smoothstep(0.05f, 0.96f, r + (n1 - 0.5f) * 0.46f);
            float wisp = radial * radial * clampf(0.45f + 0.80f * n2, 0.0f, 1.0f);
            float lit = clampf(0.84f + (-v * 0.12f) + (n1 - 0.5f) * 0.16f, 0.62f, 1.0f);
            setPixel(img, x, y, toByte(lit), toByte(lit), toByte(lit), toByte(wisp));
        }
    }

    // Quadrant (1,0): Breaking water spray droplets + fine translucent splash core
    Rng rng(0x5B2A912026ULL);
    std::vector<float> dropA(static_cast<size_t>(H) * H, 0.0f);
    for (int d = 0; d < 64; ++d) {
        float ang = rng.range(0.0f, TWO_PI);
        float dist = std::pow(rng.nextFloat(), 0.72f) * 0.84f;
        float cx = std::cos(ang) * dist;
        float cy = std::sin(ang) * dist;
        float rad = rng.range(0.025f, 0.085f) * (1.15f - dist * 0.45f);
        float strength = rng.range(0.55f, 1.0f);
        int minX = std::max(0, static_cast<int>((cx - rad) * 0.5f * H + H * 0.5f) - 1);
        int maxX = std::min(H - 1, static_cast<int>((cx + rad) * 0.5f * H + H * 0.5f) + 1);
        int minY = std::max(0, static_cast<int>((cy - rad) * 0.5f * H + H * 0.5f) - 1);
        int maxY = std::min(H - 1, static_cast<int>((cy + rad) * 0.5f * H + H * 0.5f) + 1);
        for (int y = minY; y <= maxY; ++y) {
            float v = (static_cast<float>(y) + 0.5f) / H * 2.0f - 1.0f;
            for (int x = minX; x <= maxX; ++x) {
                float u = (static_cast<float>(x) + 0.5f) / H * 2.0f - 1.0f;
                float dd = std::sqrt((u - cx) * (u - cx) + (v - cy) * (v - cy));
                float cov = (1.0f - smoothstep(rad * 0.25f, rad, dd)) * strength;
                dropA[static_cast<size_t>(y) * H + x] = std::max(dropA[static_cast<size_t>(y) * H + x], cov);
            }
        }
    }
    for (int y = 0; y < H; ++y) {
        float v = (static_cast<float>(y) + 0.5f) / H * 2.0f - 1.0f;
        for (int x = 0; x < H; ++x) {
            float u = (static_cast<float>(x) + 0.5f) / H * 2.0f - 1.0f;
            float r = std::sqrt(u * u + v * v);
            float n = noise::fbm2D(u * 4.5f + 7.2f, v * 4.5f - 3.1f, 3, 5511u);
            float coreMist = (1.0f - smoothstep(0.10f, 0.85f, r)) * n * 0.38f;
            float a = clampf(dropA[static_cast<size_t>(y) * H + x] * 0.92f + coreMist, 0.0f, 1.0f);
            float lit = clampf(0.88f + dropA[static_cast<size_t>(y) * H + x] * 0.12f, 0.78f, 1.0f);
            setPixel(img, H + x, y, toByte(lit), toByte(lit), toByte(lit), toByte(a));
        }
    }

    // Quadrant (0,1): Concentric water surface wake ripple ring
    for (int y = 0; y < H; ++y) {
        float v = (static_cast<float>(y) + 0.5f) / H * 2.0f - 1.0f;
        for (int x = 0; x < H; ++x) {
            float u = (static_cast<float>(x) + 0.5f) / H * 2.0f - 1.0f;
            float r = std::sqrt(u * u + v * v);
            float n = noise::fbm2D(u * 4.0f + 1.3f, v * 4.0f + 8.1f, 3, 6611u);
            float ring1 = std::exp(-std::pow((r - 0.72f) / 0.10f, 2.0f));
            float ring2 = std::exp(-std::pow((r - 0.44f) / 0.09f, 2.0f)) * 0.60f;
            float mask = (1.0f - smoothstep(0.86f, 0.98f, r));
            float a = clampf((ring1 + ring2) * (0.55f + 0.65f * n) * mask, 0.0f, 1.0f);
            setPixel(img, x, H + y, 235, 244, 255, toByte(a));
        }
    }

    // Quadrant (1,1): Crisp spark / pebble core
    for (int y = 0; y < H; ++y) {
        float v = (static_cast<float>(y) + 0.5f) / H * 2.0f - 1.0f;
        for (int x = 0; x < H; ++x) {
            float u = (static_cast<float>(x) + 0.5f) / H * 2.0f - 1.0f;
            float r = std::sqrt(u * u + v * v);
            float core = 1.0f - smoothstep(0.08f, 0.82f, r);
            float a = core * core;
            setPixel(img, H + x, H + y, 255, 255, 255, toByte(a));
        }
    }

    return img;
}

ImageData genContactShadow() {
    constexpr int S = 256;
    ImageData img = makeImage(S, S, false);
    for (int y = 0; y < S; ++y) {
        float v = (static_cast<float>(y) + 0.5f) / S * 2.0f - 1.0f;
        for (int x = 0; x < S; ++x) {
            float u = (static_cast<float>(x) + 0.5f) / S * 2.0f - 1.0f;
            float rx = std::max(0.0f, std::fabs(u) - 0.42f) / 0.58f;
            float ry = std::max(0.0f, std::fabs(v) - 0.56f) / 0.44f;
            float d = std::sqrt(rx * rx + ry * ry);
            float alpha = (1.0f - smoothstep(0.0f, 1.0f, d));
            alpha = std::pow(alpha, 1.45f) * 0.86f;
            setPixel(img, x, y, 8, 10, 14, toByte(alpha));
        }
    }
    return img;
}

} // namespace

uint32_t nextUtf8Codepoint(const std::string& s, size_t& index) {
    if (index >= s.size()) return 0;
    uint8_t c0 = static_cast<uint8_t>(s[index++]);
    if ((c0 & 0x80u) == 0) return c0;
    if ((c0 & 0xE0u) == 0xC0u && index < s.size()) {
        uint8_t c1 = static_cast<uint8_t>(s[index++]);
        return ((c0 & 0x1Fu) << 6) | (c1 & 0x3Fu);
    }
    if ((c0 & 0xF0u) == 0xE0u && index + 1 < s.size()) {
        uint8_t c1 = static_cast<uint8_t>(s[index++]);
        uint8_t c2 = static_cast<uint8_t>(s[index++]);
        return ((c0 & 0x0Fu) << 12) | ((c1 & 0x3Fu) << 6) | (c2 & 0x3Fu);
    }
    if ((c0 & 0xF8u) == 0xF0u && index + 2 < s.size()) {
        uint8_t c1 = static_cast<uint8_t>(s[index++]);
        uint8_t c2 = static_cast<uint8_t>(s[index++]);
        uint8_t c3 = static_cast<uint8_t>(s[index++]);
        return ((c0 & 0x07u) << 18) | ((c1 & 0x3Fu) << 12) | ((c2 & 0x3Fu) << 6) | (c3 & 0x3Fu);
    }
    return '?';
}

ProceduralAssetTextures generateAllProceduralTextures(uint64_t /*seed*/) {
    ProceduralAssetTextures tex;
    tex.asphalt       = genAsphalt();
    tex.curb          = genCurb();
    tex.terrainGrass  = genTerrainGrass();
    tex.cliffRock     = genCliffRock();
    tex.guardrail     = genGuardrail();
    tex.concrete      = genConcrete();
    tex.bark          = genBark();
    tex.pineFoliage   = genPineFoliage();
    tex.signAtlas     = genSignAtlas();
    tex.tireTread     = genTireTread();
    tex.brakeRotor    = genBrakeRotor();
    tex.particleAtlas = genParticleAtlas();
    tex.contactShadow = genContactShadow();
    tex.font          = generateFontAtlas();
    return tex;
}

} // namespace sc
