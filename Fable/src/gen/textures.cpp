#include "textures.h"

#include <cmath>
#include <thread>

#include "../core/math.h"
#include "mesh.h"

namespace hr {
namespace {

struct Texel {
    float r, g, b;      // linear-ish albedo in sRGB space 0..1
    float rough;
    float height;       // 0..1
    float ao;
};

// Tileable cellular noise: returns F1 (distance to the nearest feature point, in cells) and the cell id.
float cellular(float x, float y, int period, uint32_t seed, uint32_t* idOut = nullptr, float* f2Out = nullptr) {
    float fx = std::floor(x), fy = std::floor(y);
    int ix = static_cast<int>(fx), iy = static_cast<int>(fy);
    float best = 9.0f, second = 9.0f;
    uint32_t bestId = 0;
    for (int dy = -1; dy <= 1; ++dy)
        for (int dx = -1; dx <= 1; ++dx) {
            int cx = ix + dx, cy = iy + dy;
            int wx = ((cx % period) + period) % period, wy = ((cy % period) + period) % period;
            uint32_t h = hash2(wx, wy, seed);
            float px = static_cast<float>(cx) + hashToFloat(h), py = static_cast<float>(cy) + hashToFloat(hashU32(h + 0x9E3779B9u));
            float d = (px - x) * (px - x) + (py - y) * (py - y);
            if (d < best) { second = best; best = d; bestId = h; }
            else if (d < second) second = d;
        }
    if (idOut) *idOut = bestId;
    if (f2Out) *f2Out = std::sqrt(second);
    return std::sqrt(best);
}

float ridged(float x, float y, int oct, uint32_t seed, int period) {
    float sum = 0.0f, amp = 0.5f, norm = 0.0f;
    for (int i = 0; i < oct; ++i) {
        float n = valueNoise(x, y, seed + static_cast<uint32_t>(i) * 31u, period);
        n = 1.0f - std::fabs(n * 2.0f - 1.0f);
        sum += n * n * amp;
        norm += amp;
        x *= 2.0f; y *= 2.0f; amp *= 0.5f; period *= 2;
    }
    return sum / norm;
}

// u,v in [0,1) across one tile.
Texel shade(int layer, float u, float v, uint32_t seed) {
    Texel t{0.5f, 0.5f, 0.5f, 0.8f, 0.5f, 1.0f};
    uint32_t s = seed + static_cast<uint32_t>(layer) * 1013u;
    switch (layer) {
        case kTexAsphalt: {   // 4 m tile: bitumen with stone aggregate
            uint32_t id;
            float f2;
            float f1 = cellular(u * 220.0f, v * 220.0f, 220, s, &id, &f2);
            float stone = smoothstep(0.02f, 0.22f, f2 - f1);
            float tone = hashToFloat(id);
            float big = fbm(u * 6.0f, v * 6.0f, 4, s + 5, 6);
            float grain = valueNoise(u * 512.0f, v * 512.0f, s + 9, 512);
            float base = 0.185f + 0.05f * (big - 0.5f);
            float stoneCol = base + 0.03f + 0.11f * tone * tone;
            float c = lerpf(base * 0.72f, stoneCol, stone) + 0.02f * (grain - 0.5f);
            t.r = c * 1.02f; t.g = c; t.b = c * 0.98f + 0.004f;
            t.height = 0.25f + 0.55f * stone * (0.6f + 0.4f * tone) + 0.1f * grain;
            t.rough = 0.93f - 0.12f * stone * tone;
            t.ao = 0.75f + 0.25f * stone;
            break;
        }
        case kTexConcrete: {  // 3 m tile
            float big = fbm(u * 5.0f, v * 5.0f, 5, s + 1, 5);
            float pores = cellular(u * 160.0f, v * 160.0f, 160, s + 2);
            float pit = 1.0f - smoothstep(0.05f, 0.16f, pores);
            float streak = fbm(u * 24.0f, v * 2.0f, 3, s + 3, 2);   // vertical run-off stains
            float grain = valueNoise(u * 400.0f, v * 400.0f, s + 4, 400);
            float c = 0.55f + 0.10f * (big - 0.5f) - 0.07f * streak * streak - 0.10f * pit + 0.03f * (grain - 0.5f);
            t.r = c * 1.01f; t.g = c; t.b = c * 0.965f;
            t.height = 0.5f + 0.15f * (big - 0.5f) - 0.35f * pit + 0.06f * grain;
            t.rough = 0.86f + 0.08f * (grain - 0.5f);
            t.ao = 1.0f - 0.4f * pit;
            break;
        }
        case kTexRock: {      // 6 m tile: pale layered limestone
            float warp = fbm(u * 3.0f, v * 3.0f, 4, s + 1, 3);
            float strata = fbm(u * 2.0f + warp * 0.6f, (v + warp * 0.35f) * 22.0f, 4, s + 2, 2);
            float cracks = ridged(u * 7.0f, v * 7.0f, 5, s + 3, 7);
            float crack = smoothstep(0.80f, 0.97f, cracks);
            float fine = fbm(u * 48.0f, v * 48.0f, 3, s + 4, 48);
            float lum = 0.50f + 0.22f * (strata - 0.5f) + 0.10f * (warp - 0.5f) - 0.22f * crack + 0.07f * (fine - 0.5f);
            t.r = lum * 1.07f; t.g = lum * 1.0f; t.b = lum * 0.88f;
            t.height = 0.45f + 0.35f * (strata - 0.5f) + 0.2f * (warp - 0.5f) - 0.4f * crack + 0.1f * (fine - 0.5f);
            t.rough = 0.90f;
            t.ao = 1.0f - 0.55f * crack;
            break;
        }
        case kTexGrass: {     // 3 m tile: dry Mediterranean grass
            float big = fbm(u * 5.0f, v * 5.0f, 4, s + 1, 5);
            float blades = fbm(u * 90.0f, v * 34.0f, 3, s + 2, 34);
            float blades2 = fbm(u * 40.0f, v * 110.0f, 3, s + 3, 40);
            float tuft = cellular(u * 26.0f, v * 26.0f, 26, s + 4);
            float dry = smoothstep(0.35f, 0.75f, big);
            float g = 0.30f + 0.16f * (blades - 0.5f) + 0.14f * (blades2 - 0.5f) - 0.08f * smoothstep(0.3f, 0.7f, tuft);
            t.r = g * lerpf(0.62f, 1.05f, dry); t.g = g * lerpf(1.0f, 0.98f, dry); t.b = g * lerpf(0.36f, 0.52f, dry);
            t.height = 0.3f + 0.5f * blades * blades2 + 0.2f * (1.0f - tuft);
            t.rough = 0.92f;
            t.ao = 0.7f + 0.3f * blades;
            break;
        }
        case kTexGravel: {    // 2 m tile
            uint32_t id;
            float f2;
            float f1 = cellular(u * 56.0f, v * 56.0f, 56, s + 1, &id, &f2);
            float stone = smoothstep(0.03f, 0.30f, f2 - f1);
            float dome = saturate(1.0f - f1 * 1.5f);
            float tone = hashToFloat(id), hue = hashToFloat(hashU32(id + 7u));
            uint32_t id2;
            float f1b = cellular(u * 150.0f, v * 150.0f, 150, s + 2, &id2);
            float small = (1.0f - f1b) * 0.5f;
            float lum = lerpf(0.22f + 0.1f * small, 0.36f + 0.26f * tone, stone);
            t.r = lum * (1.02f + 0.08f * hue); t.g = lum * 1.0f; t.b = lum * (0.94f - 0.1f * hue);
            t.height = lerpf(0.15f + 0.2f * small, 0.4f + 0.55f * dome, stone);
            t.rough = 0.9f;
            t.ao = 0.55f + 0.45f * stone;
            break;
        }
        case kTexSand: {      // 3 m tile: dry earth / sand with small stones
            float big = fbm(u * 4.0f, v * 4.0f, 5, s + 1, 4);
            float ripple = fbm(u * 10.0f + big, v * 46.0f, 3, s + 2, 2);
            float grain = valueNoise(u * 380.0f, v * 380.0f, s + 3, 380);
            float peb = cellular(u * 34.0f, v * 34.0f, 34, s + 4);
            float pebble = 1.0f - smoothstep(0.10f, 0.22f, peb);
            float lum = 0.50f + 0.10f * (big - 0.5f) + 0.05f * (ripple - 0.5f) + 0.05f * (grain - 0.5f) - 0.12f * pebble;
            t.r = lum * 1.10f; t.g = lum * 0.99f; t.b = lum * 0.80f;
            t.height = 0.4f + 0.2f * (ripple - 0.5f) + 0.1f * grain + 0.35f * pebble;
            t.rough = 0.95f;
            t.ao = 1.0f - 0.2f * pebble;
            break;
        }
        case kTexPlaster: {   // 3 m tile: whitewashed wall
            float big = fbm(u * 4.0f, v * 4.0f, 5, s + 1, 4);
            float trowel = fbm(u * 30.0f, v * 30.0f, 3, s + 2, 30);
            float streak = fbm(u * 30.0f, v * 2.0f, 3, s + 3, 2);
            float lum = 0.80f + 0.06f * (big - 0.5f) + 0.04f * (trowel - 0.5f) - 0.07f * streak * streak;
            t.r = lum * 1.0f; t.g = lum * 0.985f; t.b = lum * 0.94f;
            t.height = 0.5f + 0.3f * (trowel - 0.5f) + 0.1f * (big - 0.5f);
            t.rough = 0.9f;
            break;
        }
        default: {            // kTexRoof, 2 m tile: terracotta pan tiles, 8 rows x 10 columns
            float row = v * 8.0f;
            float rf = row - std::floor(row);
            int ri = static_cast<int>(std::floor(row));
            float col = u * 10.0f + ((ri & 1) ? 0.5f : 0.0f);
            float cf = col - std::floor(col);
            int ci = static_cast<int>(std::floor(col)) % 10;
            float barrel = std::sin(cf * kPi);
            float lip = smoothstep(0.0f, 0.12f, rf);
            float tone = hashToFloat(hash2(ci, ri, s));
            float stain = fbm(u * 9.0f, v * 9.0f, 4, s + 1, 9);
            float lum = (0.46f + 0.16f * tone) * (0.72f + 0.28f * barrel) * (0.6f + 0.4f * lip) * (0.85f + 0.3f * (stain - 0.5f));
            t.r = lum * 1.25f; t.g = lum * 0.62f; t.b = lum * 0.40f;
            t.height = 0.25f + 0.5f * barrel * (0.5f + 0.5f * (1.0f - rf)) + 0.2f * (1.0f - lip) * 0.0f;
            t.rough = 0.88f;
            t.ao = 0.55f + 0.45f * barrel * lip;
            break;
        }
    }
    return t;
}

float normalStrength(int layer) {
    switch (layer) {
        case kTexAsphalt: return 2.2f;
        case kTexConcrete: return 2.0f;
        case kTexRock: return 7.0f;
        case kTexGrass: return 3.0f;
        case kTexGravel: return 5.0f;
        case kTexSand: return 2.5f;
        case kTexPlaster: return 1.5f;
        default: return 5.0f;
    }
}

uint8_t q8(float v) { return static_cast<uint8_t>(clampf(v, 0.0f, 1.0f) * 255.0f + 0.5f); }

void genLayer(int layer, int size, uint32_t seed, uint8_t* albedo, uint8_t* normal) {
    std::vector<float> height(static_cast<size_t>(size * size));
    float inv = 1.0f / static_cast<float>(size);
    for (int y = 0; y < size; ++y)
        for (int x = 0; x < size; ++x) {
            Texel t = shade(layer, (static_cast<float>(x) + 0.5f) * inv, (static_cast<float>(y) + 0.5f) * inv, seed);
            size_t i = static_cast<size_t>(y * size + x);
            albedo[i * 4 + 0] = q8(t.r); albedo[i * 4 + 1] = q8(t.g); albedo[i * 4 + 2] = q8(t.b); albedo[i * 4 + 3] = q8(t.rough);
            height[i] = t.height;
            normal[i * 4 + 2] = q8(t.height);
            normal[i * 4 + 3] = q8(t.ao);
        }
    float k = normalStrength(layer) * static_cast<float>(size) / 1024.0f;
    for (int y = 0; y < size; ++y)
        for (int x = 0; x < size; ++x) {
            auto H = [&](int xx, int yy) { return height[static_cast<size_t>(((yy + size) % size) * size + ((xx + size) % size))]; };
            float dx = (H(x + 1, y) - H(x - 1, y)) * k, dy = (H(x, y + 1) - H(x, y - 1)) * k;
            float l = 1.0f / std::sqrt(dx * dx + dy * dy + 1.0f);
            size_t i = static_cast<size_t>(y * size + x);
            normal[i * 4 + 0] = q8(-dx * l * 0.5f + 0.5f);
            normal[i * 4 + 1] = q8(-dy * l * 0.5f + 0.5f);
        }
}

// 2x2 box filter. Colour channels are averaged in linear light; alpha / data channels linearly.
void downsample(const uint8_t* src, int size, uint8_t* dst, bool srgb, bool normalMap) {
    static float toLin[256];
    static bool init = false;
    if (!init) {
        for (int i = 0; i < 256; ++i) toLin[i] = std::pow(static_cast<float>(i) / 255.0f, 2.2f);
        init = true;
    }
    int half = size / 2;
    for (int y = 0; y < half; ++y)
        for (int x = 0; x < half; ++x) {
            const uint8_t* p[4] = {src + (static_cast<size_t>(2 * y) * size + 2 * x) * 4, src + (static_cast<size_t>(2 * y) * size + 2 * x + 1) * 4,
                                   src + (static_cast<size_t>(2 * y + 1) * size + 2 * x) * 4, src + (static_cast<size_t>(2 * y + 1) * size + 2 * x + 1) * 4};
            uint8_t* d = dst + (static_cast<size_t>(y) * half + x) * 4;
            for (int c = 0; c < 4; ++c) {
                if (srgb && c < 3) {
                    float a = (toLin[p[0][c]] + toLin[p[1][c]] + toLin[p[2][c]] + toLin[p[3][c]]) * 0.25f;
                    d[c] = q8(std::pow(a, 1.0f / 2.2f));
                } else {
                    d[c] = static_cast<uint8_t>((p[0][c] + p[1][c] + p[2][c] + p[3][c] + 2) / 4);
                }
            }
            if (normalMap) {   // keep the averaged slope, no renormalisation needed for RG-only storage
                (void)d;
            }
        }
}

}  // namespace

void generateTextures(TextureSet& out, int size, uint32_t seed) {
    out.size = size;
    out.layers = kTexCount;
    out.mips = 1;
    for (int s = size; s > 1; s >>= 1) out.mips++;
    out.albedo.assign(static_cast<size_t>(out.mips), {});
    out.normal.assign(static_cast<size_t>(out.mips), {});
    size_t layerBytes = static_cast<size_t>(size) * size * 4;
    out.albedo[0].resize(layerBytes * kTexCount);
    out.normal[0].resize(layerBytes * kTexCount);
    {
        std::vector<std::thread> pool;
        for (int l = 0; l < kTexCount; ++l)
            pool.emplace_back([&out, l, size, seed, layerBytes]() { genLayer(l, size, seed, out.albedo[0].data() + layerBytes * static_cast<size_t>(l), out.normal[0].data() + layerBytes * static_cast<size_t>(l)); });
        for (auto& th : pool) th.join();
    }
    for (int m = 1, s = size; m < out.mips; ++m, s >>= 1) {
        int half = s / 2;
        size_t srcL = static_cast<size_t>(s) * s * 4, dstL = static_cast<size_t>(half) * half * 4;
        out.albedo[static_cast<size_t>(m)].resize(dstL * kTexCount);
        out.normal[static_cast<size_t>(m)].resize(dstL * kTexCount);
        for (int l = 0; l < kTexCount; ++l) {
            downsample(out.albedo[static_cast<size_t>(m - 1)].data() + srcL * static_cast<size_t>(l), s, out.albedo[static_cast<size_t>(m)].data() + dstL * static_cast<size_t>(l), true, false);
            downsample(out.normal[static_cast<size_t>(m - 1)].data() + srcL * static_cast<size_t>(l), s, out.normal[static_cast<size_t>(m)].data() + dstL * static_cast<size_t>(l), false, true);
        }
    }
    // tileable noise atlas
    const int ns = 256;
    out.noiseSize = ns;
    out.noiseMips = 9;
    out.noise.assign(static_cast<size_t>(out.noiseMips), {});
    out.noise[0].resize(static_cast<size_t>(ns) * ns * 4);
    for (int y = 0; y < ns; ++y)
        for (int x = 0; x < ns; ++x) {
            float u = (static_cast<float>(x) + 0.5f) / ns, v = (static_cast<float>(y) + 0.5f) / ns;
            uint8_t* d = out.noise[0].data() + (static_cast<size_t>(y) * ns + x) * 4;
            d[0] = q8(fbm(u * 8.0f, v * 8.0f, 5, seed + 101, 8));
            d[1] = q8(fbm(u * 8.0f, v * 8.0f, 5, seed + 202, 8));
            d[2] = q8(cellular(u * 16.0f, v * 16.0f, 16, seed + 303));
            d[3] = q8(hashToFloat(hash2(x, y, seed + 404)));
        }
    for (int m = 1, s = ns; m < out.noiseMips; ++m, s >>= 1) {
        out.noise[static_cast<size_t>(m)].resize(static_cast<size_t>(s / 2) * (s / 2) * 4);
        downsample(out.noise[static_cast<size_t>(m - 1)].data(), s, out.noise[static_cast<size_t>(m)].data(), false, false);
    }
}

}  // namespace hr
