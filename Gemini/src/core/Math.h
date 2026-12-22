#pragma once
// ============================================================================
// Costa Veloce — Custom 3D Math, Transform & Intersection Library
//
// CONVENTIONS (fixed across physics, track, camera, and Vulkan renderer):
// - Coordinate System : Right-handed world & local coordinates:
//                       +X = Right / East, +Y = Up (vertical), -Z = Forward
//                       (+Z = Rear / Toward viewer).
// - Physical Units    : Meters (m), Seconds (s), Kilograms (kg), Radians (rad),
//                       Newtons (N), Newton-meters (N*m).
// - Matrix Layout     : Column-major (m[col][row]), matching GLSL mat4/mat3.
// - Multiplication    : Column vectors on the right: v_clip = P * V * M * v_local.
// - Vulkan NDC/Depth  : X in [-1, 1] (left->right), Y in [-1, 1] (top->bottom,
//                       flipped via P[1][1] < 0 for standard camera),
//                       Depth Z in [0, 1] (0 = near plane, 1 = far plane,
//                       VK_COMPARE_OP_LESS_OR_EQUAL).
// ============================================================================

#include <cmath>
#include <cstdint>
#include <algorithm>
#include <limits>

namespace cv {

inline constexpr float kPi      = 3.14159265358979323846f;
inline constexpr float kTwoPi   = 6.28318530717958647692f;
inline constexpr float kHalfPi  = 1.57079632679489661923f;
inline constexpr float kDeg2Rad = kPi / 180.0f;
inline constexpr float kRad2Deg = 180.0f / kPi;
inline constexpr float kEps     = 1e-6f;

inline float clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

inline float saturate(float v) {
    return clampf(v, 0.0f, 1.0f);
}

inline float lerpf(float a, float b, float t) {
    return a + (b - a) * t;
}

inline float smoothstepf(float e0, float e1, float x) {
    if (std::fabs(e1 - e0) < 1e-8f) return x >= e1 ? 1.0f : 0.0f;
    float t = saturate((x - e0) / (e1 - e0));
    return t * t * (3.0f - 2.0f * t);
}

inline float signf(float x) {
    return (x > 0.0f) ? 1.0f : ((x < 0.0f) ? -1.0f : 0.0f);
}

inline float wrapPeriodic(float x, float period) {
    if (period <= 0.0f) return 0.0f;
    float r = std::fmod(x, period);
    if (r < 0.0f) r += period;
    return r;
}

inline bool isFiniteFloat(float x) {
    return std::isfinite(x);
}

// Deterministic PCG-style 32-bit PRNG for 100% reproducible procedural world
struct DeterministicRng {
    uint64_t state = 0x853c49e6748fea9bULL;
    uint64_t inc   = 0xda3e39cb94b95bdbULL;

    constexpr explicit DeterministicRng(uint64_t seed = 20261221ULL, uint64_t seq = 1ULL) {
        state = 0ULL;
        inc = (seq << 1u) | 1ULL;
        nextU32();
        state += seed;
        nextU32();
    }

    constexpr uint32_t nextU32() {
        uint64_t old = state;
        state = old * 6364136223846793005ULL + inc;
        uint32_t xorshifted = static_cast<uint32_t>(((old >> 18u) ^ old) >> 27u);
        uint32_t rot = static_cast<uint32_t>(old >> 59u);
        return (xorshifted >> rot) | (xorshifted << ((0u - rot) & 31u));
    }

    float nextFloat01() {
        return static_cast<float>(nextU32() >> 8u) * (1.0f / 16777216.0f);
    }

    float range(float lo, float hi) {
        return lo + (hi - lo) * nextFloat01();
    }
};

// Hash & 2D/3D Value + Gradient Noise for deterministic procedural generation
inline uint32_t hashU32(uint32_t x) {
    x ^= x >> 16;
    x *= 0x7feb352du;
    x ^= x >> 15;
    x *= 0x846ca68bu;
    x ^= x >> 16;
    return x;
}

inline float hash2D(int ix, int iy, uint32_t seed = 1337u) {
    uint32_t h = hashU32(static_cast<uint32_t>(ix) * 374761393u ^
                         static_cast<uint32_t>(iy) * 668265263u ^
                         (seed * 2246822519u));
    return static_cast<float>(h >> 8u) * (1.0f / 16777216.0f);
}

inline float valueNoise2D(float x, float y, uint32_t seed = 1337u) {
    int ix = static_cast<int>(std::floor(x));
    int iy = static_cast<int>(std::floor(y));
    float fx = x - static_cast<float>(ix);
    float fy = y - static_cast<float>(iy);
    float ux = fx * fx * (3.0f - 2.0f * fx);
    float uy = fy * fy * (3.0f - 2.0f * fy);

    float n00 = hash2D(ix,     iy,     seed);
    float n10 = hash2D(ix + 1, iy,     seed);
    float n01 = hash2D(ix,     iy + 1, seed);
    float n11 = hash2D(ix + 1, iy + 1, seed);
    return lerpf(lerpf(n00, n10, ux), lerpf(n01, n11, ux), uy);
}

inline float fbm2D(float x, float y, int octaves = 4, uint32_t seed = 1337u) {
    float sum = 0.0f;
    float amp = 0.5f;
    float freq = 1.0f;
    float norm = 0.0f;
    for (int i = 0; i < octaves; ++i) {
        sum += amp * valueNoise2D(x * freq, y * freq, seed + static_cast<uint32_t>(i) * 97u);
        norm += amp;
        freq *= 2.03f;
        amp *= 0.5f;
    }
    return norm > 0.0f ? (sum / norm) : 0.0f;
}

struct Vec2 {
    float x = 0.0f;
    float y = 0.0f;

    constexpr Vec2() = default;
    constexpr Vec2(float x_, float y_) : x(x_), y(y_) {}

    constexpr Vec2 operator+(const Vec2& r) const { return {x + r.x, y + r.y}; }
    constexpr Vec2 operator-(const Vec2& r) const { return {x - r.x, y - r.y}; }
    constexpr Vec2 operator*(float s) const { return {x * s, y * s}; }
    constexpr Vec2 operator/(float s) const { return {x / s, y / s}; }
    constexpr Vec2 operator-() const { return {-x, -y}; }

    Vec2& operator+=(const Vec2& r) { x += r.x; y += r.y; return *this; }
    Vec2& operator-=(const Vec2& r) { x -= r.x; y -= r.y; return *this; }
    Vec2& operator*=(float s) { x *= s; y *= s; return *this; }

    float lengthSq() const { return x * x + y * y; }
    float length() const { return std::sqrt(lengthSq()); }
    Vec2 normalized() const {
        float l = length();
        return l > kEps ? (*this / l) : Vec2(0.0f, 0.0f);
    }
};

inline constexpr float dot(const Vec2& a, const Vec2& b) {
    return a.x * b.x + a.y * b.y;
}

inline constexpr float cross2D(const Vec2& a, const Vec2& b) {
    return a.x * b.y - a.y * b.x;
}

inline Vec2 lerp(const Vec2& a, const Vec2& b, float t) {
    return a + (b - a) * t;
}

struct Vec3 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;

    constexpr Vec3() = default;
    constexpr Vec3(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}

    float& operator[](int i) { return (&x)[i]; }
    const float& operator[](int i) const { return (&x)[i]; }

    constexpr Vec3 operator+(const Vec3& r) const { return {x + r.x, y + r.y, z + r.z}; }
    constexpr Vec3 operator-(const Vec3& r) const { return {x - r.x, y - r.y, z - r.z}; }
    constexpr Vec3 operator*(float s) const { return {x * s, y * s, z * s}; }
    constexpr Vec3 operator*(const Vec3& r) const { return {x * r.x, y * r.y, z * r.z}; }
    constexpr Vec3 operator/(float s) const { return {x / s, y / s, z / s}; }
    constexpr Vec3 operator-() const { return {-x, -y, -z}; }

    Vec3& operator+=(const Vec3& r) { x += r.x; y += r.y; z += r.z; return *this; }
    Vec3& operator-=(const Vec3& r) { x -= r.x; y -= r.y; z -= r.z; return *this; }
    Vec3& operator*=(float s) { x *= s; y *= s; z *= s; return *this; }
    Vec3& operator/=(float s) { x /= s; y /= s; z /= s; return *this; }

    float lengthSq() const { return x * x + y * y + z * z; }
    float length() const { return std::sqrt(lengthSq()); }
    Vec3 normalized(const Vec3& fallback = Vec3(0.0f, 1.0f, 0.0f)) const {
        float l = length();
        return l > 1e-7f ? (*this / l) : fallback;
    }
    bool isFinite() const {
        return std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
    }
};

inline constexpr Vec3 operator*(float s, const Vec3& v) { return v * s; }

inline constexpr float dot(const Vec3& a, const Vec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline constexpr Vec3 cross(const Vec3& a, const Vec3& b) {
    return {
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    };
}

inline Vec3 lerp(const Vec3& a, const Vec3& b, float t) {
    return a + (b - a) * t;
}

inline Vec3 minVec3(const Vec3& a, const Vec3& b) {
    return {std::min(a.x, b.x), std::min(a.y, b.y), std::min(a.z, b.z)};
}

inline Vec3 maxVec3(const Vec3& a, const Vec3& b) {
    return {std::max(a.x, b.x), std::max(a.y, b.y), std::max(a.z, b.z)};
}

struct Vec4 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float w = 0.0f;

    constexpr Vec4() = default;
    constexpr Vec4(float x_, float y_, float z_, float w_) : x(x_), y(y_), z(z_), w(w_) {}
    constexpr Vec4(const Vec3& v, float w_) : x(v.x), y(v.y), z(v.z), w(w_) {}

    Vec3 xyz() const { return {x, y, z}; }
    constexpr Vec4 operator+(const Vec4& r) const { return {x + r.x, y + r.y, z + r.z, w + r.w}; }
    constexpr Vec4 operator-(const Vec4& r) const { return {x - r.x, y - r.y, z - r.z, w - r.w}; }
    constexpr Vec4 operator*(float s) const { return {x * s, y * s, z * s, w * s}; }
};

inline constexpr float dot(const Vec4& a, const Vec4& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
}

// Column-major 3x3 matrix (c[col][row])
struct Mat3 {
    float c[3][3] = {
        {1.0f, 0.0f, 0.0f},
        {0.0f, 1.0f, 0.0f},
        {0.0f, 0.0f, 1.0f}
    };

    static Mat3 identity() { return Mat3{}; }

    static Mat3 diagonal(float x, float y, float z) {
        Mat3 m{};
        m.c[0][0] = x;
        m.c[1][1] = y;
        m.c[2][2] = z;
        return m;
    }

    static Mat3 fromColumns(const Vec3& c0, const Vec3& c1, const Vec3& c2) {
        Mat3 m;
        m.c[0][0] = c0.x; m.c[0][1] = c0.y; m.c[0][2] = c0.z;
        m.c[1][0] = c1.x; m.c[1][1] = c1.y; m.c[1][2] = c1.z;
        m.c[2][0] = c2.x; m.c[2][1] = c2.y; m.c[2][2] = c2.z;
        return m;
    }

    Vec3 col(int idx) const { return {c[idx][0], c[idx][1], c[idx][2]}; }

    Mat3 transposed() const {
        Mat3 r;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                r.c[i][j] = c[j][i];
        return r;
    }

    Vec3 operator*(const Vec3& v) const {
        return {
            c[0][0] * v.x + c[1][0] * v.y + c[2][0] * v.z,
            c[0][1] * v.x + c[1][1] * v.y + c[2][1] * v.z,
            c[0][2] * v.x + c[1][2] * v.y + c[2][2] * v.z
        };
    }

    Mat3 operator*(const Mat3& r) const {
        Mat3 out{};
        for (int colIdx = 0; colIdx < 3; ++colIdx) {
            for (int rowIdx = 0; rowIdx < 3; ++rowIdx) {
                out.c[colIdx][rowIdx] =
                    c[0][rowIdx] * r.c[colIdx][0] +
                    c[1][rowIdx] * r.c[colIdx][1] +
                    c[2][rowIdx] * r.c[colIdx][2];
            }
        }
        return out;
    }
};

// Column-major 4x4 matrix (c[col][row])
struct Mat4 {
    float c[4][4] = {
        {1.0f, 0.0f, 0.0f, 0.0f},
        {0.0f, 1.0f, 0.0f, 0.0f},
        {0.0f, 0.0f, 1.0f, 0.0f},
        {0.0f, 0.0f, 0.0f, 1.0f}
    };

    static Mat4 identity() { return Mat4{}; }

    static Mat4 translation(const Vec3& t) {
        Mat4 m = identity();
        m.c[3][0] = t.x;
        m.c[3][1] = t.y;
        m.c[3][2] = t.z;
        return m;
    }

    static Mat4 scale(const Vec3& s) {
        Mat4 m = identity();
        m.c[0][0] = s.x;
        m.c[1][1] = s.y;
        m.c[2][2] = s.z;
        return m;
    }

    static Mat4 fromBasisTranslation(const Vec3& right, const Vec3& up, const Vec3& back, const Vec3& pos) {
        Mat4 m = identity();
        m.c[0][0] = right.x; m.c[0][1] = right.y; m.c[0][2] = right.z;
        m.c[1][0] = up.x;    m.c[1][1] = up.y;    m.c[1][2] = up.z;
        m.c[2][0] = back.x;  m.c[2][1] = back.y;  m.c[2][2] = back.z;
        m.c[3][0] = pos.x;   m.c[3][1] = pos.y;   m.c[3][2] = pos.z;
        return m;
    }

    static Mat4 fromMat3Translation(const Mat3& r, const Vec3& pos) {
        return fromBasisTranslation(r.col(0), r.col(1), r.col(2), pos);
    }

    // Right-handed lookAt: camera looks from eye toward target (-Z in view space)
    static Mat4 lookAtRH(const Vec3& eye, const Vec3& target, const Vec3& worldUp) {
        Vec3 f = (target - eye).normalized(Vec3(0.0f, 0.0f, -1.0f));
        Vec3 s = cross(f, worldUp).normalized(Vec3(1.0f, 0.0f, 0.0f));
        Vec3 u = cross(s, f);

        Mat4 m = identity();
        m.c[0][0] =  s.x; m.c[1][0] =  s.y; m.c[2][0] =  s.z; m.c[3][0] = -dot(s, eye);
        m.c[0][1] =  u.x; m.c[1][1] =  u.y; m.c[2][1] =  u.z; m.c[3][1] = -dot(u, eye);
        m.c[0][2] = -f.x; m.c[1][2] = -f.y; m.c[2][2] = -f.z; m.c[3][2] =  dot(f, eye);
        return m;
    }

    // Right-handed perspective for Vulkan clip space: depth [0, 1], optional Y flip (true for screen/planar, false when matching cubemap face UV convention)
    static Mat4 perspectiveVulkan(float fovYRadians, float aspect, float zNear, float zFar, bool flipY = true) {
        float tanHalf = std::tan(fovYRadians * 0.5f);
        Mat4 m{};
        m.c[0][0] = 1.0f / ( std::max(aspect, 0.01f) * tanHalf );
        m.c[1][1] = (flipY ? -1.0f : 1.0f) / tanHalf;
        m.c[2][2] = zFar / (zNear - zFar);
        m.c[2][3] = -1.0f;
        m.c[3][2] = -(zFar * zNear) / (zFar - zNear);
        m.c[3][3] = 0.0f;
        return m;
    }

    // Right-handed orthographic for Vulkan depth [0, 1] (CSM shadows & UI)
    static Mat4 orthoVulkan(float left, float right, float bottom, float top, float zNear, float zFar, bool flipY = true) {
        Mat4 m = identity();
        m.c[0][0] = 2.0f / (right - left);
        m.c[1][1] = (flipY ? -2.0f : 2.0f) / (top - bottom);
        m.c[2][2] = -1.0f / (zFar - zNear);
        m.c[3][0] = -(right + left) / (right - left);
        m.c[3][1] = (flipY ? 1.0f : -1.0f) * (top + bottom) / (top - bottom);
        m.c[3][2] = -zNear / (zFar - zNear);
        return m;
    }

    // Reflection across plane dot(n, X) + d = 0 (n unit normal)
    static Mat4 reflection(const Vec3& n, float d) {
        Mat4 m = identity();
        m.c[0][0] = 1.0f - 2.0f * n.x * n.x;
        m.c[0][1] =      - 2.0f * n.x * n.y;
        m.c[0][2] =      - 2.0f * n.x * n.z;

        m.c[1][0] =      - 2.0f * n.y * n.x;
        m.c[1][1] = 1.0f - 2.0f * n.y * n.y;
        m.c[1][2] =      - 2.0f * n.y * n.z;

        m.c[2][0] =      - 2.0f * n.z * n.x;
        m.c[2][1] =      - 2.0f * n.z * n.y;
        m.c[2][2] = 1.0f - 2.0f * n.z * n.z;

        m.c[3][0] =      - 2.0f * d * n.x;
        m.c[3][1] =      - 2.0f * d * n.y;
        m.c[3][2] =      - 2.0f * d * n.z;
        return m;
    }

    Vec4 operator*(const Vec4& v) const {
        return {
            c[0][0] * v.x + c[1][0] * v.y + c[2][0] * v.z + c[3][0] * v.w,
            c[0][1] * v.x + c[1][1] * v.y + c[2][1] * v.z + c[3][1] * v.w,
            c[0][2] * v.x + c[1][2] * v.y + c[2][2] * v.z + c[3][2] * v.w,
            c[0][3] * v.x + c[1][3] * v.y + c[2][3] * v.z + c[3][3] * v.w
        };
    }

    Vec3 transformPoint(const Vec3& p) const {
        return (*this * Vec4(p, 1.0f)).xyz();
    }

    Vec3 transformDir(const Vec3& d) const {
        return (*this * Vec4(d, 0.0f)).xyz();
    }

    Mat4 operator*(const Mat4& r) const {
        Mat4 out{};
        for (int colIdx = 0; colIdx < 4; ++colIdx) {
            for (int rowIdx = 0; rowIdx < 4; ++rowIdx) {
                out.c[colIdx][rowIdx] =
                    c[0][rowIdx] * r.c[colIdx][0] +
                    c[1][rowIdx] * r.c[colIdx][1] +
                    c[2][rowIdx] * r.c[colIdx][2] +
                    c[3][rowIdx] * r.c[colIdx][3];
            }
        }
        return out;
    }

    Mat4 inverted() const {
        const float* m = &c[0][0];
        float inv[16];
        inv[0] = m[5]  * m[10] * m[15] - m[5]  * m[11] * m[14] - m[9]  * m[6]  * m[15] +
                 m[9]  * m[7]  * m[14] + m[13] * m[6]  * m[11] - m[13] * m[7]  * m[10];
        inv[4] = -m[4]  * m[10] * m[15] + m[4]  * m[11] * m[14] + m[8]  * m[6]  * m[15] -
                  m[8]  * m[7]  * m[14] - m[12] * m[6]  * m[11] + m[12] * m[7]  * m[10];
        inv[8] = m[4]  * m[9] * m[15] - m[4]  * m[11] * m[13] - m[8]  * m[5] * m[15] +
                 m[8]  * m[7] * m[13] + m[12] * m[5] * m[11] - m[12] * m[7] * m[9];
        inv[12] = -m[4]  * m[9] * m[14] + m[4]  * m[10] * m[13] + m[8]  * m[5] * m[14] -
                   m[8]  * m[6] * m[13] - m[12] * m[5] * m[10] + m[12] * m[6] * m[9];
        inv[1] = -m[1]  * m[10] * m[15] + m[1]  * m[11] * m[14] + m[9]  * m[2] * m[15] -
                  m[9]  * m[3] * m[14] - m[13] * m[2] * m[11] + m[13] * m[3] * m[10];
        inv[5] = m[0]  * m[10] * m[15] - m[0]  * m[11] * m[14] - m[8]  * m[2] * m[15] +
                 m[8]  * m[3] * m[14] + m[12] * m[2] * m[11] - m[12] * m[3] * m[10];
        inv[9] = -m[0]  * m[9] * m[15] + m[0]  * m[11] * m[13] + m[8]  * m[1] * m[15] -
                  m[8]  * m[3] * m[13] - m[12] * m[1] * m[11] + m[12] * m[3] * m[9];
        inv[13] = m[0]  * m[9] * m[14] - m[0]  * m[10] * m[13] - m[8]  * m[1] * m[14] +
                  m[8]  * m[2] * m[13] + m[12] * m[1] * m[10] - m[12] * m[2] * m[9];
        inv[2] = m[1]  * m[6] * m[15] - m[1]  * m[7] * m[14] - m[5]  * m[2] * m[15] +
                 m[5]  * m[3] * m[14] + m[13] * m[2] * m[7] - m[13] * m[3] * m[6];
        inv[6] = -m[0]  * m[6] * m[15] + m[0]  * m[7] * m[14] + m[4]  * m[2] * m[15] -
                  m[4]  * m[3] * m[14] - m[12] * m[2] * m[7] + m[12] * m[3] * m[6];
        inv[10] = m[0]  * m[5] * m[15] - m[0]  * m[7] * m[13] - m[4]  * m[1] * m[15] +
                  m[4]  * m[3] * m[13] + m[12] * m[1] * m[7] - m[12] * m[3] * m[5];
        inv[14] = -m[0]  * m[5] * m[14] + m[0]  * m[6] * m[13] + m[4]  * m[1] * m[14] -
                   m[4]  * m[2] * m[13] - m[12] * m[1] * m[6] + m[12] * m[2] * m[5];
        inv[3] = -m[1] * m[6] * m[11] + m[1] * m[7] * m[10] + m[5] * m[2] * m[11] -
                  m[5] * m[3] * m[10] - m[9] * m[2] * m[7] + m[9] * m[3] * m[6];
        inv[7] = m[0] * m[6] * m[11] - m[0] * m[7] * m[10] - m[4] * m[2] * m[11] +
                 m[4] * m[3] * m[10] + m[8] * m[2] * m[7] - m[8] * m[3] * m[6];
        inv[11] = -m[0] * m[5] * m[11] + m[0] * m[7] * m[9] + m[4] * m[1] * m[11] -
                   m[4] * m[3] * m[9] - m[8] * m[1] * m[7] + m[8] * m[3] * m[5];
        inv[15] = m[0] * m[5] * m[10] - m[0] * m[6] * m[9] - m[4] * m[1] * m[10] +
                  m[4] * m[2] * m[9] + m[8] * m[1] * m[6] - m[8] * m[2] * m[5];

        float det = m[0] * inv[0] + m[1] * inv[4] + m[2] * inv[8] + m[3] * inv[12];
        if (std::fabs(det) < 1e-12f) return identity();
        float invDet = 1.0f / det;
        Mat4 out;
        float* dst = &out.c[0][0];
        for (int i = 0; i < 16; ++i) dst[i] = inv[i] * invDet;
        return out;
    }
};

struct Quat {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float w = 1.0f;

    constexpr Quat() = default;
    constexpr Quat(float x_, float y_, float z_, float w_) : x(x_), y(y_), z(z_), w(w_) {}

    static Quat identity() { return {0.0f, 0.0f, 0.0f, 1.0f}; }

    static Quat fromAxisAngle(const Vec3& axis, float angleRad) {
        Vec3 a = axis.normalized();
        float h = angleRad * 0.5f;
        float s = std::sin(h);
        return {a.x * s, a.y * s, a.z * s, std::cos(h)};
    }

    // Builds orientation from orthonormal right (+X), up (+Y), forward (-Z => back = -forward = +Z)
    static Quat fromBasis(const Vec3& right, const Vec3& up, const Vec3& back) {
        float m00 = right.x, m01 = up.x, m02 = back.x;
        float m10 = right.y, m11 = up.y, m12 = back.y;
        float m20 = right.z, m21 = up.z, m22 = back.z;
        float trace = m00 + m11 + m22;
        Quat q;
        if (trace > 0.0f) {
            float s = std::sqrt(trace + 1.0f) * 2.0f;
            q.w = 0.25f * s;
            q.x = (m21 - m12) / s;
            q.y = (m02 - m20) / s;
            q.z = (m10 - m01) / s;
        } else if (m00 > m11 && m00 > m22) {
            float s = std::sqrt(1.0f + m00 - m11 - m22) * 2.0f;
            q.w = (m21 - m12) / s;
            q.x = 0.25f * s;
            q.y = (m01 + m10) / s;
            q.z = (m02 + m20) / s;
        } else if (m11 > m22) {
            float s = std::sqrt(1.0f + m11 - m00 - m22) * 2.0f;
            q.w = (m02 - m20) / s;
            q.x = (m01 + m10) / s;
            q.y = 0.25f * s;
            q.z = (m12 + m21) / s;
        } else {
            float s = std::sqrt(1.0f + m22 - m00 - m11) * 2.0f;
            q.w = (m10 - m01) / s;
            q.x = (m02 + m20) / s;
            q.y = (m12 + m21) / s;
            q.z = 0.25f * s;
        }
        return q.normalized();
    }

    Quat normalized() const {
        float l = std::sqrt(x * x + y * y + z * z + w * w);
        return l > 1e-8f ? Quat(x / l, y / l, z / l, w / l) : identity();
    }

    Quat conjugate() const { return {-x, -y, -z, w}; }

    Quat operator*(const Quat& r) const {
        return {
            w * r.x + x * r.w + y * r.z - z * r.y,
            w * r.y - x * r.z + y * r.w + z * r.x,
            w * r.z + x * r.y - y * r.x + z * r.w,
            w * r.w - x * r.x - y * r.y - z * r.z
        };
    }

    Vec3 rotate(const Vec3& v) const {
        Vec3 u(x, y, z);
        Vec3 t = 2.0f * cross(u, v);
        return v + w * t + cross(u, t);
    }

    Mat3 toMat3() const {
        float xx = x * x, yy = y * y, zz = z * z;
        float xy = x * y, xz = x * z, yz = y * z;
        float wx = w * x, wy = w * y, wz = w * z;

        Mat3 m;
        m.c[0][0] = 1.0f - 2.0f * (yy + zz);
        m.c[0][1] = 2.0f * (xy + wz);
        m.c[0][2] = 2.0f * (xz - wy);

        m.c[1][0] = 2.0f * (xy - wz);
        m.c[1][1] = 1.0f - 2.0f * (xx + zz);
        m.c[1][2] = 2.0f * (yz + wx);

        m.c[2][0] = 2.0f * (xz + wy);
        m.c[2][1] = 2.0f * (yz - wx);
        m.c[2][2] = 1.0f - 2.0f * (xx + yy);
        return m;
    }

    bool isFinite() const {
        return std::isfinite(x) && std::isfinite(y) && std::isfinite(z) && std::isfinite(w);
    }
};

inline Quat slerp(const Quat& a, const Quat& b, float t) {
    Quat b2 = b;
    float cosTheta = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
    if (cosTheta < 0.0f) {
        b2 = {-b.x, -b.y, -b.z, -b.w};
        cosTheta = -cosTheta;
    }
    if (cosTheta > 0.9995f) {
        return Quat(
            lerpf(a.x, b2.x, t),
            lerpf(a.y, b2.y, t),
            lerpf(a.z, b2.z, t),
            lerpf(a.w, b2.w, t)
        ).normalized();
    }
    float theta = std::acos(clampf(cosTheta, -1.0f, 1.0f));
    float sinTheta = std::sin(theta);
    float wa = std::sin((1.0f - t) * theta) / sinTheta;
    float wb = std::sin(t * theta) / sinTheta;
    return Quat(
        a.x * wa + b2.x * wb,
        a.y * wa + b2.y * wb,
        a.z * wa + b2.z * wb,
        a.w * wa + b2.w * wb
    ).normalized();
}

struct AABB {
    Vec3 min{ 1e30f,  1e30f,  1e30f};
    Vec3 max{-1e30f, -1e30f, -1e30f};

    void expand(const Vec3& p) {
        min = minVec3(min, p);
        max = maxVec3(max, p);
    }

    void expand(const AABB& b) {
        min = minVec3(min, b.min);
        max = maxVec3(max, b.max);
    }

    Vec3 center() const { return (min + max) * 0.5f; }
    Vec3 extents() const { return (max - min) * 0.5f; }
};

// View Frustum for section/object culling (Vulkan clip space: Z in [0, w])
struct Frustum {
    Vec4 planes[6]; // nx, ny, nz, d  (inside when dot(n, p) + d >= 0)

    static Frustum fromViewProj(const Mat4& vp) {
        // Row extraction from column-major Mat4
        auto row = [&](int r) -> Vec4 {
            return {vp.c[0][r], vp.c[1][r], vp.c[2][r], vp.c[3][r]};
        };
        Vec4 r0 = row(0), r1 = row(1), r2 = row(2), r3 = row(3);
        Frustum f;
        f.planes[0] = r3 + r0; // Left   : x >= -w
        f.planes[1] = r3 - r0; // Right  : x <=  w
        f.planes[2] = r3 + r1; // Top    : y >= -w
        f.planes[3] = r3 - r1; // Bottom : y <=  w
        f.planes[4] = r2;      // Near   : z >=  0 (Vulkan [0,1] depth!)
        f.planes[5] = r3 - r2; // Far    : z <=  w

        for (int i = 0; i < 6; ++i) {
            float len = Vec3(f.planes[i].x, f.planes[i].y, f.planes[i].z).length();
            if (len > 1e-8f) f.planes[i] = f.planes[i] * (1.0f / len);
        }
        return f;
    }

    bool intersectsAABB(const AABB& box) const {
        for (int i = 0; i < 6; ++i) {
            const Vec4& p = planes[i];
            Vec3 pv(
                p.x >= 0.0f ? box.max.x : box.min.x,
                p.y >= 0.0f ? box.max.y : box.min.y,
                p.z >= 0.0f ? box.max.z : box.min.z
            );
            if (p.x * pv.x + p.y * pv.y + p.z * pv.z + p.w < 0.0f) {
                return false;
            }
        }
        return true;
    }

    bool intersectsSphere(const Vec3& center, float radius) const {
        for (int i = 0; i < 6; ++i) {
            const Vec4& p = planes[i];
            if (p.x * center.x + p.y * center.y + p.z * center.z + p.w < -radius) {
                return false;
            }
        }
        return true;
    }
};

// Möller–Trumbore ray-triangle intersection (ray: origin + t * dir, t in [0, maxDist])
inline bool intersectRayTriangle(
    const Vec3& orig, const Vec3& dir,
    const Vec3& v0, const Vec3& v1, const Vec3& v2,
    float maxDist, float& outT, float& outU, float& outV)
{
    Vec3 e1 = v1 - v0;
    Vec3 e2 = v2 - v0;
    Vec3 pvec = cross(dir, e2);
    float det = dot(e1, pvec);
    if (std::fabs(det) < 1e-8f) return false;
    float invDet = 1.0f / det;
    Vec3 tvec = orig - v0;
    float u = dot(tvec, pvec) * invDet;
    if (u < -1e-4f || u > 1.0001f) return false;
    Vec3 qvec = cross(tvec, e1);
    float v = dot(dir, qvec) * invDet;
    if (v < -1e-4f || u + v > 1.0001f) return false;
    float t = dot(e2, qvec) * invDet;
    if (t < 0.0f || t > maxDist) return false;
    outT = t;
    outU = saturate(u);
    outV = saturate(v);
    return true;
}

// 2D segment-segment intersection in XZ plane (for track self-intersection & barrier sweep tests)
inline bool intersectSegments2D(
    const Vec2& a0, const Vec2& a1,
    const Vec2& b0, const Vec2& b1,
    float& outTa, float& outTb)
{
    Vec2 r = a1 - a0;
    Vec2 s = b1 - b0;
    float rxs = cross2D(r, s);
    if (std::fabs(rxs) < 1e-8f) return false;
    Vec2 qp = b0 - a0;
    float t = cross2D(qp, s) / rxs;
    float u = cross2D(qp, r) / rxs;
    if (t >= 0.0f && t <= 1.0f && u >= 0.0f && u <= 1.0f) {
        outTa = t;
        outTb = u;
        return true;
    }
    return false;
}

// Closest point on 3D segment AB to query point P
inline Vec3 closestPointOnSegment(const Vec3& a, const Vec3& b, const Vec3& p, float* outT = nullptr) {
    Vec3 ab = b - a;
    float lenSq = ab.lengthSq();
    float t = lenSq > 1e-10f ? clampf(dot(p - a, ab) / lenSq, 0.0f, 1.0f) : 0.0f;
    if (outT) *outT = t;
    return a + ab * t;
}

} // namespace cv
