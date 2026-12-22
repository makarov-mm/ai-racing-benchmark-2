// Deterministic random numbers and noise: the same seed always gives the same world.
#pragma once

#include "core/math.hpp"

namespace kromka {

inline constexpr std::uint32_t kWorldSeed = 20261221u;

constexpr std::uint32_t hash32(std::uint32_t v) {
    v ^= v >> 16; v *= 0x7feb352du;
    v ^= v >> 15; v *= 0x846ca68bu;
    v ^= v >> 16;
    return v;
}
constexpr std::uint32_t hash32(std::int32_t x, std::int32_t y, std::uint32_t seed = 0) {
    return hash32(std::uint32_t(x) * 0x9e3779b1u ^ hash32(std::uint32_t(y) * 0x85ebca77u ^ (seed + kWorldSeed)));
}
constexpr float unitFloat(std::uint32_t h) { return float(h >> 8) * (1.0f / 16777216.0f); }

// PCG32 generator.
class Rng {
public:
    explicit constexpr Rng(std::uint64_t seed) : state_(seed * 6364136223846793005ull + kWorldSeed) { next(); }

    constexpr std::uint32_t next() {
        const std::uint64_t old = state_;
        state_ = old * 6364136223846793005ull + 1442695040888963407ull;
        const auto xorshifted = std::uint32_t(((old >> 18u) ^ old) >> 27u);
        const auto rot = std::uint32_t(old >> 59u);
        return (xorshifted >> rot) | (xorshifted << ((32u - rot) & 31u));
    }
    constexpr float unit() { return unitFloat(next()); }
    constexpr float range(float lo, float hi) { return lo + (hi - lo) * unit(); }
    constexpr int index(int count) { return int(next() % std::uint32_t(count)); }
    constexpr bool chance(float probability) { return unit() < probability; }

private:
    std::uint64_t state_;
};

// Gradient noise in the range of about [-1, 1].
inline float gradientNoise(float x, float y, std::uint32_t seed = 0) {
    const float fx = std::floor(x), fy = std::floor(y);
    const int ix = int(fx), iy = int(fy);
    const float tx = x - fx, ty = y - fy;
    const auto corner = [&](int cx, int cy) {
        const float a = unitFloat(hash32(ix + cx, iy + cy, seed)) * 2.0f * kPi<float>;
        return std::cos(a) * (tx - float(cx)) + std::sin(a) * (ty - float(cy));
    };
    const float u = tx * tx * tx * (tx * (tx * 6 - 15) + 10), v = ty * ty * ty * (ty * (ty * 6 - 15) + 10);
    return lerp(lerp(corner(0, 0), corner(1, 0), u), lerp(corner(0, 1), corner(1, 1), u), v) * 1.414f;
}

inline float fbm(float x, float y, int octaves, std::uint32_t seed = 0, float gain = 0.5f) {
    float sum = 0, amp = 0.5f;
    for (int i = 0; i < octaves; ++i) {
        sum += amp * gradientNoise(x, y, seed + std::uint32_t(i) * 101u);
        // Rotation between octaves hides the lattice direction.
        const float nx = 1.6f * x - 1.2f * y + 17.3f, ny = 1.2f * x + 1.6f * y - 9.1f;
        x = nx; y = ny;
        amp *= gain;
    }
    return sum;
}

// Ridged noise for mountain ranges, [0, 1].
inline float ridged(float x, float y, int octaves, std::uint32_t seed = 0) {
    float sum = 0, amp = 0.5f, prev = 1;
    for (int i = 0; i < octaves; ++i) {
        const float n = 1.0f - std::abs(gradientNoise(x, y, seed + std::uint32_t(i) * 131u));
        sum += n * n * amp * prev;
        prev = n;
        const float nx = 1.6f * x - 1.2f * y + 5.7f, ny = 1.2f * x + 1.6f * y + 3.9f;
        x = nx; y = ny;
        amp *= 0.5f;
    }
    return sum;
}

}  // namespace kromka
