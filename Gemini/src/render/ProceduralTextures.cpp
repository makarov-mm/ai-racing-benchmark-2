#include "render/ProceduralTextures.h"
#include <cmath>
#include <algorithm>

namespace cv {

namespace {

float periodicHash(int ix, int iy, int period, uint32_t seed) {
    int wx = ((ix % period) + period) % period;
    int wy = ((iy % period) + period) % period;
    return hash2D(wx, wy, seed);
}

float tileNoise(float u, float v, int period, uint32_t seed) {
    float x = u * static_cast<float>(period);
    float y = v * static_cast<float>(period);
    int ix = static_cast<int>(std::floor(x));
    int iy = static_cast<int>(std::floor(y));
    float fx = x - std::floor(x);
    float fy = y - std::floor(y);
    // Quintic C2-continuous curve eliminates grid derivatives in normal maps
    float ux = fx * fx * fx * (fx * (fx * 6.0f - 15.0f) + 10.0f);
    float uy = fy * fy * fy * (fy * (fy * 6.0f - 15.0f) + 10.0f);

    float n00 = periodicHash(ix,     iy,     period, seed);
    float n10 = periodicHash(ix + 1, iy,     period, seed);
    float n01 = periodicHash(ix,     iy + 1, period, seed);
    float n11 = periodicHash(ix + 1, iy + 1, period, seed);
    return lerpf(lerpf(n00, n10, ux), lerpf(n01, n11, ux), uy);
}

float tileFbm(float u, float v, int basePeriod, int octaves, uint32_t seed) {
    float sum = 0.0f, amp = 0.5f, norm = 0.0f;
    int per = basePeriod;
    for (int i = 0; i < octaves; ++i) {
        sum += amp * tileNoise(u, v, per, seed + static_cast<uint32_t>(i) * 131u);
        norm += amp;
        per *= 2;
        amp *= 0.5f;
    }
    return sum / std::max(norm, 1e-6f);
}

uint8_t toU8(float v01) {
    return static_cast<uint8_t>(clampf(v01 * 255.0f + 0.5f, 0.0f, 255.0f));
}

float srgbToLin(uint8_t b) {
    float c = static_cast<float>(b) / 255.0f;
    return (c <= 0.04045f) ? (c / 12.92f) : std::pow((c + 0.055f) / 1.055f, 2.4f);
}

uint8_t linToSrgb(float l) {
    l = saturate(l);
    float s = (l <= 0.0031308f) ? (l * 12.92f) : (1.055f * std::pow(l, 1.0f / 2.4f) - 0.055f);
    return toU8(s);
}

void buildMipChain(ProceduralTexture2D& tex, bool isNormalRoughnessMap) {
    if (tex.mips.empty()) return;
    while (tex.mips.back().width > 1 || tex.mips.back().height > 1) {
        const MipLevelData& prev = tex.mips.back();
        MipLevelData next;
        next.width  = std::max(1u, prev.width  / 2u);
        next.height = std::max(1u, prev.height / 2u);
        next.pixelsRGBA8.resize(static_cast<size_t>(next.width * next.height * 4));

        for (uint32_t y = 0; y < next.height; ++y) {
            for (uint32_t x = 0; x < next.width; ++x) {
                uint32_t sx0 = std::min(prev.width  - 1u, x * 2u);
                uint32_t sx1 = std::min(prev.width  - 1u, x * 2u + 1u);
                uint32_t sy0 = std::min(prev.height - 1u, y * 2u);
                uint32_t sy1 = std::min(prev.height - 1u, y * 2u + 1u);
                const uint32_t coords[4][2] = {{sx0, sy0}, {sx1, sy0}, {sx0, sy1}, {sx1, sy1}};

                size_t dst = static_cast<size_t>((y * next.width + x) * 4);
                if (isNormalRoughnessMap) {
                    Vec3 avgN(0.0f, 0.0f, 0.0f);
                    float avgRough = 0.0f, avgAo = 0.0f;
                    for (int k = 0; k < 4; ++k) {
                        size_t s = static_cast<size_t>((coords[k][1] * prev.width + coords[k][0]) * 4);
                        float nx = (prev.pixelsRGBA8[s + 0] / 255.0f) * 2.0f - 1.0f;
                        float ny = (prev.pixelsRGBA8[s + 1] / 255.0f) * 2.0f - 1.0f;
                        float nz = std::sqrt(std::max(0.0f, 1.0f - nx * nx - ny * ny));
                        avgN += Vec3(nx, ny, nz) * 0.25f;
                        avgRough += (prev.pixelsRGBA8[s + 2] / 255.0f) * 0.25f;
                        avgAo    += (prev.pixelsRGBA8[s + 3] / 255.0f) * 0.25f;
                    }
                    float nLen = avgN.length();
                    float varianceRoughBoost = std::sqrt(std::max(0.0f, 1.0f - nLen));
                    Vec3 nNorm = avgN.normalized(Vec3(0.0f, 0.0f, 1.0f));
                    next.pixelsRGBA8[dst + 0] = toU8(nNorm.x * 0.5f + 0.5f);
                    next.pixelsRGBA8[dst + 1] = toU8(nNorm.y * 0.5f + 0.5f);
                    next.pixelsRGBA8[dst + 2] = toU8(saturate(avgRough + varianceRoughBoost * 0.35f));
                    next.pixelsRGBA8[dst + 3] = toU8(avgAo);
                } else if (tex.isSrgb) {
                    float r = 0, g = 0, b = 0, a = 0;
                    for (int k = 0; k < 4; ++k) {
                        size_t s = static_cast<size_t>((coords[k][1] * prev.width + coords[k][0]) * 4);
                        r += srgbToLin(prev.pixelsRGBA8[s + 0]) * 0.25f;
                        g += srgbToLin(prev.pixelsRGBA8[s + 1]) * 0.25f;
                        b += srgbToLin(prev.pixelsRGBA8[s + 2]) * 0.25f;
                        a += (prev.pixelsRGBA8[s + 3] / 255.0f) * 0.25f;
                    }
                    next.pixelsRGBA8[dst + 0] = linToSrgb(r);
                    next.pixelsRGBA8[dst + 1] = linToSrgb(g);
                    next.pixelsRGBA8[dst + 2] = linToSrgb(b);
                    next.pixelsRGBA8[dst + 3] = toU8(a);
                } else {
                    float c0 = 0, c1 = 0, c2 = 0, c3 = 0;
                    for (int k = 0; k < 4; ++k) {
                        size_t s = static_cast<size_t>((coords[k][1] * prev.width + coords[k][0]) * 4);
                        c0 += prev.pixelsRGBA8[s + 0] * 0.25f;
                        c1 += prev.pixelsRGBA8[s + 1] * 0.25f;
                        c2 += prev.pixelsRGBA8[s + 2] * 0.25f;
                        c3 += prev.pixelsRGBA8[s + 3] * 0.25f;
                    }
                    next.pixelsRGBA8[dst + 0] = static_cast<uint8_t>(c0 + 0.5f);
                    next.pixelsRGBA8[dst + 1] = static_cast<uint8_t>(c1 + 0.5f);
                    next.pixelsRGBA8[dst + 2] = static_cast<uint8_t>(c2 + 0.5f);
                    next.pixelsRGBA8[dst + 3] = static_cast<uint8_t>(c3 + 0.5f);
                }
            }
        }
        tex.mips.push_back(std::move(next));
    }
}

void buildNormalRoughFromHeight(
    const std::vector<float>& heightField, const std::vector<float>& roughField,
    uint32_t size, float normalStrength, ProceduralTexture2D& outTex)
{
    outTex.isSrgb = false;
    outTex.mips.clear();
    MipLevelData m0;
    m0.width = size;
    m0.height = size;
    m0.pixelsRGBA8.resize(static_cast<size_t>(size * size * 4));

    for (uint32_t y = 0; y < size; ++y) {
        uint32_t ym = (y + size - 1u) % size;
        uint32_t yp = (y + 1u) % size;
        for (uint32_t x = 0; x < size; ++x) {
            uint32_t xm = (x + size - 1u) % size;
            uint32_t xp = (x + 1u) % size;
            float dx = (heightField[y * size + xm] - heightField[y * size + xp]) * normalStrength;
            float dy = (heightField[ym * size + x] - heightField[yp * size + x]) * normalStrength;
            Vec3 n = Vec3(dx, dy, 1.0f).normalized();
            float h = heightField[y * size + x];
            float ao = clampf(0.80f + 0.28f * h, 0.62f, 1.0f);

            size_t dst = static_cast<size_t>((y * size + x) * 4);
            m0.pixelsRGBA8[dst + 0] = toU8(n.x * 0.5f + 0.5f);
            m0.pixelsRGBA8[dst + 1] = toU8(n.y * 0.5f + 0.5f);
            m0.pixelsRGBA8[dst + 2] = toU8(roughField[y * size + x]);
            m0.pixelsRGBA8[dst + 3] = toU8(ao);
        }
    }
    outTex.mips.push_back(std::move(m0));
    buildMipChain(outTex, true);
}

} // namespace

GeneratedTextureSet ProceduralTextures::generateAll(const VectorFont& font, uint32_t seed) {
    GeneratedTextureSet set;
    const uint32_t kAsphaltSize = 512; // Upgraded 512x512 fine millimeter-scale asphalt aggregate!
    const uint32_t kSize        = 256;

    // ------------------------------------------------------------------------
    // 1. Fine-Grain Crushed Aggregate Asphalt (Fixes Round 1 coarse relief!)
    // ------------------------------------------------------------------------
    {
        set.asphaltAlbedo.isSrgb = true;
        MipLevelData alb; alb.width = kAsphaltSize; alb.height = kAsphaltSize;
        alb.pixelsRGBA8.resize(kAsphaltSize * kAsphaltSize * 4);
        std::vector<float> hgt(kAsphaltSize * kAsphaltSize);
        std::vector<float> rgh(kAsphaltSize * kAsphaltSize);

        for (uint32_t y = 0; y < kAsphaltSize; ++y) {
            float v = static_cast<float>(y) / kAsphaltSize;
            for (uint32_t x = 0; x < kAsphaltSize; ++x) {
                float u = static_cast<float>(x) / kAsphaltSize;
                // High-frequency crushed basalt/granite aggregate chips + subtle macro wear
                float chipFine = tileNoise(u, v, 256, seed + 11u);
                float chipMed  = tileNoise(u, v, 128, seed + 23u);
                float binder   = tileNoise(u, v,  64, seed + 31u);
                float macro    = tileFbm(u, v, 10, 3, seed + 37u);

                // Subtle sealed hairline crack network (gated softly so cracks aren't repetitive trenches)
                float ridge = std::fabs(tileFbm(u, v, 7, 3, seed + 59u) - 0.5f) * 2.0f;
                float crackGate = smoothstepf(0.52f, 0.72f, tileNoise(u, v, 5, seed + 71u));
                float crack = (1.0f - smoothstepf(0.0f, 0.028f, ridge)) * crackGate;

                // Crisp mineral aggregate sparkle specks
                float mineralSpeck = smoothstepf(0.76f, 0.96f, chipFine) * 0.08f;

                float height = 0.48f * chipFine + 0.30f * chipMed + 0.14f * binder + 0.08f * macro - 0.32f * crack;
                hgt[y * kAsphaltSize + x] = height;
                rgh[y * kAsphaltSize + x] = clampf(0.80f + 0.11f * (1.0f - chipFine) - 0.10f * crack, 0.58f, 0.94f);

                float lum = clampf(0.245f + 0.055f * (macro - 0.5f) + 0.055f * (chipMed - 0.5f)
                                 + 0.050f * (chipFine - 0.5f) + mineralSpeck - 0.085f * crack,
                                   0.11f, 0.44f);
                size_t dst = static_cast<size_t>((y * kAsphaltSize + x) * 4);
                alb.pixelsRGBA8[dst + 0] = toU8(lum * 1.01f);
                alb.pixelsRGBA8[dst + 1] = toU8(lum * 1.00f);
                alb.pixelsRGBA8[dst + 2] = toU8(lum * 1.03f);
                alb.pixelsRGBA8[dst + 3] = 255;
            }
        }
        set.asphaltAlbedo.mips.push_back(std::move(alb));
        buildMipChain(set.asphaltAlbedo, false);
        buildNormalRoughFromHeight(hgt, rgh, kAsphaltSize, 1.35f, set.asphaltNormRough);
    }

    // ------------------------------------------------------------------------
    // 2. Coastal Limestone Rock & Concrete Strata
    // ------------------------------------------------------------------------
    {
        set.rockAlbedo.isSrgb = true;
        MipLevelData alb; alb.width = kSize; alb.height = kSize;
        alb.pixelsRGBA8.resize(kSize * kSize * 4);
        std::vector<float> hgt(kSize * kSize);
        std::vector<float> rgh(kSize * kSize);

        for (uint32_t y = 0; y < kSize; ++y) {
            float v = static_cast<float>(y) / kSize;
            for (uint32_t x = 0; x < kSize; ++x) {
                float u = static_cast<float>(x) / kSize;
                float warp   = tileFbm(u, v, 6, 3, seed + 101u) * 0.15f;
                float strata = tileFbm(u * 0.5f, v + warp, 16, 4, seed + 113u);
                float grain  = tileFbm(u, v, 48, 3, seed + 127u);
                float crevice= 1.0f - smoothstepf(0.0f, 0.05f, std::fabs(tileFbm(u, v, 9, 3, seed + 139u) - 0.5f) * 2.0f);
                float h = 0.60f * strata + 0.34f * grain - 0.22f * crevice;
                hgt[y * kSize + x] = h;
                rgh[y * kSize + x] = clampf(0.70f + 0.20f * (1.0f - h), 0.52f, 0.94f);

                Vec3 warmStone = lerp(Vec3(0.54f, 0.50f, 0.44f), Vec3(0.86f, 0.81f, 0.72f), saturate(h * 1.15f));
                warmStone *= (1.0f - 0.20f * crevice);
                size_t dst = static_cast<size_t>((y * kSize + x) * 4);
                alb.pixelsRGBA8[dst + 0] = toU8(warmStone.x);
                alb.pixelsRGBA8[dst + 1] = toU8(warmStone.y);
                alb.pixelsRGBA8[dst + 2] = toU8(warmStone.z);
                alb.pixelsRGBA8[dst + 3] = 255;
            }
        }
        set.rockAlbedo.mips.push_back(std::move(alb));
        buildMipChain(set.rockAlbedo, false);
        buildNormalRoughFromHeight(hgt, rgh, kSize, 3.1f, set.rockNormRough);
    }

    // ------------------------------------------------------------------------
    // 3. Mediterranean Grass, Scrub & Gravel
    // ------------------------------------------------------------------------
    {
        set.grassGravelAlbedo.isSrgb = true;
        MipLevelData alb; alb.width = kSize; alb.height = kSize;
        alb.pixelsRGBA8.resize(kSize * kSize * 4);
        std::vector<float> hgt(kSize * kSize);
        std::vector<float> rgh(kSize * kSize);

        for (uint32_t y = 0; y < kSize; ++y) {
            float v = static_cast<float>(y) / kSize;
            for (uint32_t x = 0; x < kSize; ++x) {
                float u = static_cast<float>(x) / kSize;
                float patch = tileFbm(u, v, 10, 4, seed + 211u);
                float tuft  = tileNoise(u, v, 64, seed + 223u);
                float fine  = tileNoise(u, v, 128, seed + 239u);
                float h = 0.45f * patch + 0.35f * tuft + 0.20f * fine;
                hgt[y * kSize + x] = h;
                rgh[y * kSize + x] = clampf(0.82f + 0.12f * (1.0f - tuft), 0.70f, 0.96f);

                Vec3 col = lerp(Vec3(0.42f, 0.38f, 0.25f), Vec3(0.30f, 0.47f, 0.20f), saturate(patch * 1.12f));
                col *= (0.84f + 0.32f * (0.6f * tuft + 0.4f * fine));
                size_t dst = static_cast<size_t>((y * kSize + x) * 4);
                alb.pixelsRGBA8[dst + 0] = toU8(col.x);
                alb.pixelsRGBA8[dst + 1] = toU8(col.y);
                alb.pixelsRGBA8[dst + 2] = toU8(col.z);
                alb.pixelsRGBA8[dst + 3] = 255;
            }
        }
        set.grassGravelAlbedo.mips.push_back(std::move(alb));
        buildMipChain(set.grassGravelAlbedo, false);
        buildNormalRoughFromHeight(hgt, rgh, kSize, 2.2f, set.grassNormRough);
    }

    // ------------------------------------------------------------------------
    // 4. Stacked 4-Car License Plate Atlas (256x256 = 4 rows of 256x64)
    //    Row 0: CV-26RS (Player Aurelia V6RS)
    //    Row 1: MR-01EX (Blue Tempesta MR-X)
    //    Row 2: GT-02EM (Green Maranello GT4)
    //    Row 3: RS-03YL (Yellow Fulmine RS3)
    // ------------------------------------------------------------------------
    {
        const uint32_t pw = 256, rowH = 64, ph = 256;
        set.licensePlateAlbedo.isSrgb = true;
        MipLevelData alb; alb.width = pw; alb.height = ph;
        alb.pixelsRGBA8.resize(pw * ph * 4);

        const char* kPlates[4] = {"CV-26RS", "MR-01EX", "GT-02EM", "RS-03YL"};
        const Vec3  kBandCols[4] = {
            Vec3(0.06f, 0.24f, 0.68f),
            Vec3(0.05f, 0.32f, 0.86f),
            Vec3(0.05f, 0.46f, 0.24f),
            Vec3(0.84f, 0.56f, 0.04f)
        };
        const auto& fontData = font.atlasPixelsRG8();

        for (uint32_t row = 0; row < 4; ++row) {
            uint32_t yBase = row * rowH;
            for (uint32_t y = 0; y < rowH; ++y) {
                for (uint32_t x = 0; x < pw; ++x) {
                    bool border = (x < 3 || x >= pw - 3 || y < 3 || y >= rowH - 3);
                    bool leftStrip = (!border && x < 28);
                    Vec3 c = border ? Vec3(0.10f, 0.11f, 0.13f)
                           : (leftStrip ? kBandCols[row] : Vec3(0.95f, 0.95f, 0.93f));
                    size_t dst = static_cast<size_t>(((yBase + y) * pw + x) * 4);
                    alb.pixelsRGBA8[dst + 0] = toU8(c.x);
                    alb.pixelsRGBA8[dst + 1] = toU8(c.y);
                    alb.pixelsRGBA8[dst + 2] = toU8(c.z);
                    alb.pixelsRGBA8[dst + 3] = 255;
                }
            }

            float penX = 40.0f;
            for (const char* p = kPlates[row]; *p != '\0'; ++p) {
                const GlyphMetric& gm = font.lookupGlyph(static_cast<uint32_t>(*p));
                int gw = 30, gh = 46, gy0 = 9;
                for (int py = 0; py < gh; ++py) {
                    float fv = lerpf(gm.v0, gm.v1, (py + 0.5f) / gh);
                    int ay = std::clamp(static_cast<int>(fv * VectorFont::kAtlasHeight), 0, VectorFont::kAtlasHeight - 1);
                    for (int px = 0; px < gw; ++px) {
                        int dstX = static_cast<int>(penX) + px;
                        int dstY = gy0 + py;
                        if (dstX < 30 || dstX >= static_cast<int>(pw) - 4 || dstY < 4 || dstY >= static_cast<int>(rowH) - 4) continue;
                        float fu = lerpf(gm.u0, gm.u1, (px + 0.5f) / gw);
                        int ax = std::clamp(static_cast<int>(fu * VectorFont::kAtlasWidth), 0, VectorFont::kAtlasWidth - 1);
                        float fill = fontData[static_cast<size_t>((ay * VectorFont::kAtlasWidth + ax) * 2)] / 255.0f;
                        if (fill > 0.05f) {
                            size_t dst = static_cast<size_t>(((yBase + static_cast<uint32_t>(dstY)) * pw + static_cast<uint32_t>(dstX)) * 4);
                            Vec3 ink = lerp(Vec3(0.95f, 0.95f, 0.93f), Vec3(0.08f, 0.09f, 0.11f), fill);
                            alb.pixelsRGBA8[dst + 0] = toU8(ink.x);
                            alb.pixelsRGBA8[dst + 1] = toU8(ink.y);
                            alb.pixelsRGBA8[dst + 2] = toU8(ink.z);
                        }
                    }
                }
                penX += 29.0f;
            }
        }
        set.licensePlateAlbedo.mips.push_back(std::move(alb));
        buildMipChain(set.licensePlateAlbedo, false);
    }

    // ------------------------------------------------------------------------
    // 5. Tire Skid Mark Groove & Marbling Mask (256x256 Linear RGBA8)
    // ------------------------------------------------------------------------
    {
        set.skidDecalMask.isSrgb = false;
        MipLevelData m; m.width = kSize; m.height = kSize;
        m.pixelsRGBA8.resize(kSize * kSize * 4);

        for (uint32_t y = 0; y < kSize; ++y) {
            float v = static_cast<float>(y) / kSize;
            for (uint32_t x = 0; x < kSize; ++x) {
                float u = static_cast<float>(x) / kSize;
                float edgeSoft = smoothstepf(0.0f, 0.14f, u) * (1.0f - smoothstepf(0.86f, 1.0f, u));
                float shoulderLoad = 0.78f + 0.25f * std::pow(std::fabs(u - 0.5f) * 2.0f, 1.4f);
                float g1 = smoothstepf(0.015f, 0.042f, std::fabs(u - 0.26f));
                float g2 = smoothstepf(0.015f, 0.042f, std::fabs(u - 0.50f));
                float g3 = smoothstepf(0.015f, 0.042f, std::fabs(u - 0.74f));
                float grooves = (0.38f + 0.62f * g1) * (0.38f + 0.62f * g2) * (0.38f + 0.62f * g3);

                float streak = 0.72f + 0.36f * tileFbm(u * 2.0f, v * 0.5f, 12, 3, seed + 307u);
                float mask = saturate(edgeSoft * shoulderLoad * grooves * streak);

                size_t dst = static_cast<size_t>((y * kSize + x) * 4);
                m.pixelsRGBA8[dst + 0] = toU8(mask);
                m.pixelsRGBA8[dst + 1] = toU8(grooves);
                m.pixelsRGBA8[dst + 2] = toU8(streak);
                m.pixelsRGBA8[dst + 3] = toU8(mask);
            }
        }
        set.skidDecalMask.mips.push_back(std::move(m));
        buildMipChain(set.skidDecalMask, false);
    }

    return set;
}

} // namespace cv
