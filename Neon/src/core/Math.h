#pragma once
#include <cmath>
#include <cstdint>
#include <algorithm>
#include <array>

namespace sc {

// ============================================================================
// Solaris Corsa Math Library
// ----------------------------------------------------------------------------
// Coordinate System & Conventions:
//   - Right-handed, Y-up world space (+X Right, +Y Up, +Z Forward)
//   - Vehicle local space: +X Right, +Y Up, +Z Forward
//     (cross(Up, Forward) = Right; cross(Forward, Right) = Up; cross(Right, Up) = Forward)
//   - Units: meters (m), seconds (s), kilograms (kg), radians (rad), N, N*m
//   - Matrices: Column-major 4x4 (matches GLSL mat4 directly without transpose)
//   - Vector transformation: column vector v' = M * v, composition M = T * R * S
//   - Vulkan Clip Space: X in [-1, 1], Y in [-1, 1] (top=-1, bottom=+1; proj[1][1] < 0),
//     Depth Z in [0, 1] using Reverse-Z (near = 1.0, far = 0.0, compare GREATER_OR_EQUAL)
// ============================================================================

inline constexpr float PI = 3.14159265358979323846f;
inline constexpr float TWO_PI = 6.28318530717958647692f;
inline constexpr float HALF_PI = 1.57079632679489661923f;
inline constexpr float DEG2RAD = PI / 180.0f;
inline constexpr float RAD2DEG = 180.0f / PI;

inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline float saturate(float v) { return clampf(v, 0.0f, 1.0f); }
inline float lerpf(float a, float b, float t) { return a + (b - a) * t; }
inline float smoothstep(float e0, float e1, float x) {
    float t = saturate((x - e0) / (e1 - e0));
    return t * t * (3.0f - 2.0f * t);
}
inline float signf(float x) { return x > 0.0f ? 1.0f : (x < 0.0f ? -1.0f : 0.0f); }
inline bool isFiniteF(float x) { return std::isfinite(x); }

struct Vec2 {
    float x = 0.0f, y = 0.0f;
    constexpr Vec2() = default;
    constexpr Vec2(float x_, float y_) : x(x_), y(y_) {}
    constexpr explicit Vec2(float s) : x(s), y(s) {}

    Vec2 operator+(const Vec2& o) const { return {x + o.x, y + o.y}; }
    Vec2 operator-(const Vec2& o) const { return {x - o.x, y - o.y}; }
    Vec2 operator-() const { return {-x, -y}; }
    Vec2 operator*(float s) const { return {x * s, y * s}; }
    Vec2 operator/(float s) const { return {x / s, y / s}; }
    Vec2& operator+=(const Vec2& o) { x += o.x; y += o.y; return *this; }
    Vec2& operator-=(const Vec2& o) { x -= o.x; y -= o.y; return *this; }
    Vec2& operator*=(float s) { x *= s; y *= s; return *this; }
};

inline Vec2 operator*(float s, const Vec2& v) { return {v.x * s, v.y * s}; }
inline float dot(const Vec2& a, const Vec2& b) { return a.x * b.x + a.y * b.y; }
inline float lengthSq(const Vec2& v) { return dot(v, v); }
inline float length(const Vec2& v) { return std::sqrt(lengthSq(v)); }
inline Vec2 normalize(const Vec2& v) {
    float l = length(v);
    return l > 1e-8f ? v / l : Vec2(0.0f, 0.0f);
}
inline Vec2 lerp(const Vec2& a, const Vec2& b, float t) { return a + (b - a) * t; }

struct Vec3 {
    float x = 0.0f, y = 0.0f, z = 0.0f;
    constexpr Vec3() = default;
    constexpr Vec3(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}
    constexpr explicit Vec3(float s) : x(s), y(s), z(s) {}

    float& operator[](int i) { return (&x)[i]; }
    const float& operator[](int i) const { return (&x)[i]; }

    Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator-() const { return {-x, -y, -z}; }
    Vec3 operator*(float s) const { return {x * s, y * s, z * s}; }
    Vec3 operator*(const Vec3& o) const { return {x * o.x, y * o.y, z * o.z}; }
    Vec3 operator/(float s) const { return {x / s, y / s, z / s}; }
    Vec3& operator+=(const Vec3& o) { x += o.x; y += o.y; z += o.z; return *this; }
    Vec3& operator-=(const Vec3& o) { x -= o.x; y -= o.y; z -= o.z; return *this; }
    Vec3& operator*=(float s) { x *= s; y *= s; z *= s; return *this; }
    Vec3& operator/=(float s) { x /= s; y /= s; z /= s; return *this; }
};

inline Vec3 operator*(float s, const Vec3& v) { return {v.x * s, v.y * s, v.z * s}; }
inline float dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 cross(const Vec3& a, const Vec3& b) {
    return {
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    };
}
inline float lengthSq(const Vec3& v) { return dot(v, v); }
inline float length(const Vec3& v) { return std::sqrt(lengthSq(v)); }
inline Vec3 normalize(const Vec3& v) {
    float l = length(v);
    return l > 1e-8f ? v / l : Vec3(0.0f, 1.0f, 0.0f);
}
inline Vec3 normalizeSafe(const Vec3& v, const Vec3& fallback = Vec3(0.0f, 0.0f, 1.0f)) {
    float l = length(v);
    return l > 1e-7f ? v / l : fallback;
}
inline Vec3 lerp(const Vec3& a, const Vec3& b, float t) { return a + (b - a) * t; }
inline Vec3 minVec(const Vec3& a, const Vec3& b) { return {std::min(a.x, b.x), std::min(a.y, b.y), std::min(a.z, b.z)}; }
inline Vec3 maxVec(const Vec3& a, const Vec3& b) { return {std::max(a.x, b.x), std::max(a.y, b.y), std::max(a.z, b.z)}; }
inline Vec3 clampVec(const Vec3& v, const Vec3& lo, const Vec3& hi) {
    return {clampf(v.x, lo.x, hi.x), clampf(v.y, lo.y, hi.y), clampf(v.z, lo.z, hi.z)};
}
inline bool isFiniteV3(const Vec3& v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }

struct Vec4 {
    float x = 0.0f, y = 0.0f, z = 0.0f, w = 0.0f;
    constexpr Vec4() = default;
    constexpr Vec4(float x_, float y_, float z_, float w_) : x(x_), y(y_), z(z_), w(w_) {}
    constexpr Vec4(const Vec3& v, float w_) : x(v.x), y(v.y), z(v.z), w(w_) {}

    Vec3 xyz() const { return {x, y, z}; }
    float& operator[](int i) { return (&x)[i]; }
    const float& operator[](int i) const { return (&x)[i]; }

    Vec4 operator+(const Vec4& o) const { return {x + o.x, y + o.y, z + o.z, w + o.w}; }
    Vec4 operator-(const Vec4& o) const { return {x - o.x, y - o.y, z - o.z, w - o.w}; }
    Vec4 operator*(float s) const { return {x * s, y * s, z * s, w * s}; }
};

inline float dot(const Vec4& a, const Vec4& b) { return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w; }

struct Quat {
    float x = 0.0f, y = 0.0f, z = 0.0f, w = 1.0f;
    constexpr Quat() = default;
    constexpr Quat(float x_, float y_, float z_, float w_) : x(x_), y(y_), z(z_), w(w_) {}

    static Quat identity() { return {0.0f, 0.0f, 0.0f, 1.0f}; }

    static Quat fromAxisAngle(const Vec3& axis, float radians) {
        Vec3 a = sc::normalize(axis);
        float half = radians * 0.5f;
        float s = std::sin(half);
        return {a.x * s, a.y * s, a.z * s, std::cos(half)};
    }

    // Build orientation quaternion from orthonormal basis (+X right, +Y up, +Z forward)
    static Quat fromBasis(const Vec3& right, const Vec3& up, const Vec3& fwd) {
        float m00 = right.x, m01 = up.x, m02 = fwd.x;
        float m10 = right.y, m11 = up.y, m12 = fwd.y;
        float m20 = right.z, m21 = up.z, m22 = fwd.z;
        float trace = m00 + m11 + m22;
        Quat q;
        if (trace > 0.0f) {
            float s = 0.5f / std::sqrt(trace + 1.0f);
            q.w = 0.25f / s;
            q.x = (m21 - m12) * s;
            q.y = (m02 - m20) * s;
            q.z = (m10 - m01) * s;
        } else if (m00 > m11 && m00 > m22) {
            float s = 2.0f * std::sqrt(1.0f + m00 - m11 - m22);
            q.w = (m21 - m12) / s;
            q.x = 0.25f * s;
            q.y = (m01 + m10) / s;
            q.z = (m02 + m20) / s;
        } else if (m11 > m22) {
            float s = 2.0f * std::sqrt(1.0f + m11 - m00 - m22);
            q.w = (m02 - m20) / s;
            q.x = (m01 + m10) / s;
            q.y = 0.25f * s;
            q.z = (m12 + m21) / s;
        } else {
            float s = 2.0f * std::sqrt(1.0f + m22 - m00 - m11);
            q.w = (m10 - m01) / s;
            q.x = (m02 + m20) / s;
            q.y = (m12 + m21) / s;
            q.z = 0.25f * s;
        }
        return normalize(q);
    }

    static Quat normalize(const Quat& q) {
        float l = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
        if (l < 1e-8f) return identity();
        float inv = 1.0f / l;
        return {q.x * inv, q.y * inv, q.z * inv, q.w * inv};
    }

    Quat conjugate() const { return {-x, -y, -z, w}; }

    Quat operator*(const Quat& b) const {
        return {
            w * b.x + x * b.w + y * b.z - z * b.y,
            w * b.y - x * b.z + y * b.w + z * b.x,
            w * b.z + x * b.y - y * b.x + z * b.w,
            w * b.w - x * b.x - y * b.y - z * b.z
        };
    }

    Vec3 rotate(const Vec3& v) const {
        Vec3 qv(x, y, z);
        Vec3 t = 2.0f * cross(qv, v);
        return v + w * t + cross(qv, t);
    }

    Vec3 invRotate(const Vec3& v) const {
        return conjugate().rotate(v);
    }

    Vec3 right() const { return rotate({1.0f, 0.0f, 0.0f}); }
    Vec3 up() const { return rotate({0.0f, 1.0f, 0.0f}); }
    Vec3 forward() const { return rotate({0.0f, 0.0f, 1.0f}); }
};

inline bool isFiniteQ(const Quat& q) {
    return std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) && std::isfinite(q.w);
}

inline Quat slerp(const Quat& a, const Quat& bIn, float t) {
    Quat b = bIn;
    float d = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
    if (d < 0.0f) {
        d = -d;
        b = {-b.x, -b.y, -b.z, -b.w};
    }
    if (d > 0.9995f) {
        return Quat::normalize({
            lerpf(a.x, b.x, t), lerpf(a.y, b.y, t),
            lerpf(a.z, b.z, t), lerpf(a.w, b.w, t)
        });
    }
    float theta = std::acos(clampf(d, -1.0f, 1.0f));
    float sinT = std::sin(theta);
    float wa = std::sin((1.0f - t) * theta) / sinT;
    float wb = std::sin(t * theta) / sinT;
    return Quat::normalize({
        wa * a.x + wb * b.x, wa * a.y + wb * b.y,
        wa * a.z + wb * b.z, wa * a.w + wb * b.w
    });
}

// Column-major 4x4 Matrix (col[c] is column c)
struct Mat4 {
    Vec4 col[4];

    constexpr Mat4() : col{
        Vec4(1, 0, 0, 0),
        Vec4(0, 1, 0, 0),
        Vec4(0, 0, 1, 0),
        Vec4(0, 0, 0, 1)
    } {}

    static Mat4 identity() { return Mat4(); }

    static Mat4 translation(const Vec3& t) {
        Mat4 m;
        m.col[3] = Vec4(t, 1.0f);
        return m;
    }

    static Mat4 scale(const Vec3& s) {
        Mat4 m;
        m.col[0].x = s.x;
        m.col[1].y = s.y;
        m.col[2].z = s.z;
        return m;
    }

    static Mat4 fromQuat(const Quat& q) {
        Mat4 m;
        Vec3 r = q.right();
        Vec3 u = q.up();
        Vec3 f = q.forward();
        m.col[0] = Vec4(r, 0.0f);
        m.col[1] = Vec4(u, 0.0f);
        m.col[2] = Vec4(f, 0.0f);
        m.col[3] = Vec4(0.0f, 0.0f, 0.0f, 1.0f);
        return m;
    }

    static Mat4 fromTRS(const Vec3& pos, const Quat& rot, const Vec3& sc = Vec3(1.0f)) {
        Mat4 m;
        Vec3 r = rot.right() * sc.x;
        Vec3 u = rot.up() * sc.y;
        Vec3 f = rot.forward() * sc.z;
        m.col[0] = Vec4(r, 0.0f);
        m.col[1] = Vec4(u, 0.0f);
        m.col[2] = Vec4(f, 0.0f);
        m.col[3] = Vec4(pos, 1.0f);
        return m;
    }

    // Standard right-handed lookAt: view looks down -Z_view, +X_view right, +Y_view up
    static Mat4 lookAt(const Vec3& eye, const Vec3& target, const Vec3& worldUp) {
        Vec3 f = normalizeSafe(target - eye, Vec3(0, 0, 1)); // forward
        Vec3 r = normalizeSafe(cross(f, worldUp), Vec3(1, 0, 0)); // right
        Vec3 u = cross(r, f); // true up
        Mat4 m;
        m.col[0] = Vec4(r.x, u.x, -f.x, 0.0f);
        m.col[1] = Vec4(r.y, u.y, -f.y, 0.0f);
        m.col[2] = Vec4(r.z, u.z, -f.z, 0.0f);
        m.col[3] = Vec4(-dot(r, eye), -dot(u, eye), dot(f, eye), 1.0f);
        return m;
    }

    // Vulkan perspective projection with Reverse-Z (near -> 1.0, far -> 0.0) and flipped Y
    static Mat4 perspectiveReverseZ(float fovYRad, float aspect, float zNear, float zFar) {
        float f = 1.0f / std::tan(fovYRad * 0.5f);
        Mat4 m;
        m.col[0] = Vec4(f / aspect, 0.0f, 0.0f, 0.0f);
        m.col[1] = Vec4(0.0f, -f, 0.0f, 0.0f); // Vulkan clip Y down
        float denom = zNear - zFar;
        m.col[2] = Vec4(0.0f, 0.0f, -zNear / denom, -1.0f);
        m.col[3] = Vec4(0.0f, 0.0f, -(zNear * zFar) / denom, 0.0f);
        return m;
    }

    // Standard Vulkan perspective (near -> 0.0, far -> 1.0), flipped Y (for cubemap/planar if needed)
    static Mat4 perspectiveStandardZ(float fovYRad, float aspect, float zNear, float zFar) {
        float f = 1.0f / std::tan(fovYRad * 0.5f);
        Mat4 m;
        m.col[0] = Vec4(f / aspect, 0.0f, 0.0f, 0.0f);
        m.col[1] = Vec4(0.0f, -f, 0.0f, 0.0f);
        m.col[2] = Vec4(0.0f, 0.0f, zFar / (zNear - zFar), -1.0f);
        m.col[3] = Vec4(0.0f, 0.0f, (zNear * zFar) / (zNear - zFar), 0.0f);
        return m;
    }

    // Vulkan orthographic projection (standard Z in [0, 1], flipped Y) for shadow cascades
    static Mat4 orthoVulkan(float left, float right, float bottom, float top, float zNear, float zFar) {
        Mat4 m;
        m.col[0] = Vec4(2.0f / (right - left), 0.0f, 0.0f, 0.0f);
        m.col[1] = Vec4(0.0f, -2.0f / (top - bottom), 0.0f, 0.0f);
        m.col[2] = Vec4(0.0f, 0.0f, -1.0f / (zFar - zNear), 0.0f);
        m.col[3] = Vec4(
            -(right + left) / (right - left),
            (top + bottom) / (top - bottom),
            -zNear / (zFar - zNear),
            1.0f
        );
        return m;
    }

    Vec4 operator*(const Vec4& v) const {
        return col[0] * v.x + col[1] * v.y + col[2] * v.z + col[3] * v.w;
    }

    Vec3 transformPoint(const Vec3& p) const {
        Vec4 r = (*this) * Vec4(p, 1.0f);
        return r.xyz();
    }

    Vec3 transformDir(const Vec3& d) const {
        Vec4 r = (*this) * Vec4(d, 0.0f);
        return r.xyz();
    }

    Mat4 operator*(const Mat4& b) const {
        Mat4 r;
        for (int c = 0; c < 4; ++c) {
            r.col[c] = (*this) * b.col[c];
        }
        return r;
    }

    Mat4 transpose() const {
        Mat4 r;
        for (int c = 0; c < 4; ++c)
            for (int row = 0; row < 4; ++row)
                r.col[c][row] = col[row][c];
        return r;
    }

    Mat4 inverse() const {
        const float* m = &col[0].x;
        float inv[16];

        inv[0] = m[5]*m[10]*m[15] - m[5]*m[11]*m[14] - m[9]*m[6]*m[15] + m[9]*m[7]*m[14] + m[13]*m[6]*m[11] - m[13]*m[7]*m[10];
        inv[4] = -m[4]*m[10]*m[15] + m[4]*m[11]*m[14] + m[8]*m[6]*m[15] - m[8]*m[7]*m[14] - m[12]*m[6]*m[11] + m[12]*m[7]*m[10];
        inv[8] = m[4]*m[9]*m[15] - m[4]*m[11]*m[13] - m[8]*m[5]*m[15] + m[8]*m[7]*m[13] + m[12]*m[5]*m[11] - m[12]*m[7]*m[9];
        inv[12] = -m[4]*m[9]*m[14] + m[4]*m[10]*m[13] + m[8]*m[5]*m[14] - m[8]*m[6]*m[13] - m[12]*m[5]*m[10] + m[12]*m[6]*m[9];

        inv[1] = -m[1]*m[10]*m[15] + m[1]*m[11]*m[14] + m[9]*m[2]*m[15] - m[9]*m[3]*m[14] - m[13]*m[2]*m[11] + m[13]*m[3]*m[10];
        inv[5] = m[0]*m[10]*m[15] - m[0]*m[11]*m[14] - m[8]*m[2]*m[15] + m[8]*m[3]*m[14] + m[12]*m[2]*m[11] - m[12]*m[3]*m[10];
        inv[9] = -m[0]*m[9]*m[15] + m[0]*m[11]*m[13] + m[8]*m[1]*m[15] - m[8]*m[3]*m[13] - m[12]*m[1]*m[11] + m[12]*m[3]*m[9];
        inv[13] = m[0]*m[9]*m[14] - m[0]*m[10]*m[13] - m[8]*m[1]*m[14] + m[8]*m[2]*m[13] + m[12]*m[1]*m[10] - m[12]*m[2]*m[9];

        inv[2] = m[1]*m[6]*m[15] - m[1]*m[7]*m[14] - m[5]*m[2]*m[15] + m[5]*m[3]*m[14] + m[13]*m[2]*m[7] - m[13]*m[3]*m[6];
        inv[6] = -m[0]*m[6]*m[15] + m[0]*m[7]*m[14] + m[4]*m[2]*m[15] - m[4]*m[3]*m[14] - m[12]*m[2]*m[7] + m[12]*m[3]*m[6];
        inv[10] = m[0]*m[5]*m[15] - m[0]*m[7]*m[13] - m[4]*m[1]*m[15] + m[4]*m[3]*m[13] + m[12]*m[1]*m[7] - m[12]*m[3]*m[5];
        inv[14] = -m[0]*m[5]*m[14] + m[0]*m[6]*m[13] + m[4]*m[1]*m[14] - m[4]*m[2]*m[13] - m[12]*m[1]*m[6] + m[12]*m[2]*m[5];

        inv[3] = -m[1]*m[6]*m[11] + m[1]*m[7]*m[10] + m[5]*m[2]*m[11] - m[5]*m[3]*m[10] - m[9]*m[2]*m[7] + m[9]*m[3]*m[6];
        inv[7] = m[0]*m[6]*m[11] - m[0]*m[7]*m[10] - m[4]*m[2]*m[11] + m[4]*m[3]*m[10] + m[8]*m[2]*m[7] - m[8]*m[3]*m[6];
        inv[11] = -m[0]*m[5]*m[11] + m[0]*m[7]*m[9] + m[4]*m[1]*m[11] - m[4]*m[3]*m[9] - m[8]*m[1]*m[7] + m[8]*m[3]*m[5];
        inv[15] = m[0]*m[5]*m[10] - m[0]*m[6]*m[9] - m[4]*m[1]*m[10] + m[4]*m[2]*m[9] + m[8]*m[1]*m[6] - m[8]*m[2]*m[5];

        float det = m[0]*inv[0] + m[1]*inv[4] + m[2]*inv[8] + m[3]*inv[12];
        if (std::fabs(det) < 1e-12f) return identity();
        float invDet = 1.0f / det;
        Mat4 out;
        float* dst = &out.col[0].x;
        for (int i = 0; i < 16; ++i) dst[i] = inv[i] * invDet;
        return out;
    }
};

struct AABB {
    Vec3 minP{1e30f, 1e30f, 1e30f};
    Vec3 maxP{-1e30f, -1e30f, -1e30f};

    void expand(const Vec3& p) {
        minP = minVec(minP, p);
        maxP = maxVec(maxP, p);
    }
    void expand(const AABB& b) {
        minP = minVec(minP, b.minP);
        maxP = maxVec(maxP, b.maxP);
    }
    Vec3 center() const { return (minP + maxP) * 0.5f; }
    Vec3 extents() const { return (maxP - minP) * 0.5f; }
    bool valid() const { return minP.x <= maxP.x; }
};

struct Frustum {
    Vec4 planes[6]; // inward-facing plane normals: dot(n, p) + d >= 0

    // Extract from combined view-projection matrix (works for Reverse-Z Vulkan: 0 <= z <= w)
    static Frustum fromViewProjReverseZ(const Mat4& vp) {
        Mat4 m = vp.transpose(); // rows of VP
        Frustum f;
        f.planes[0] = m.col[3] + m.col[0]; // Left:   x + w >= 0
        f.planes[1] = m.col[3] - m.col[0]; // Right:  w - x >= 0
        f.planes[2] = m.col[3] + m.col[1]; // Top:    y + w >= 0 (Vulkan Y)
        f.planes[3] = m.col[3] - m.col[1]; // Bottom: w - y >= 0
        f.planes[4] = m.col[2];            // Far:    z >= 0 (Reverse-Z)
        f.planes[5] = m.col[3] - m.col[2]; // Near:   w - z >= 0 (Reverse-Z)
        for (int i = 0; i < 6; ++i) {
            float l = length(f.planes[i].xyz());
            if (l > 1e-8f) f.planes[i] = f.planes[i] * (1.0f / l);
        }
        return f;
    }

    bool intersects(const AABB& box) const {
        if (!box.valid()) return false;
        Vec3 c = box.center();
        Vec3 e = box.extents();
        for (int i = 0; i < 6; ++i) {
            const Vec4& p = planes[i];
            float dist = p.x * c.x + p.y * c.y + p.z * c.z + p.w;
            float r = std::fabs(p.x) * e.x + std::fabs(p.y) * e.y + std::fabs(p.z) * e.z;
            if (dist + r < 0.0f) return false;
        }
        return true;
    }
};

// Moller-Trumbore ray/segment vs triangle intersection
inline bool intersectSegmentTriangle(
    const Vec3& orig, const Vec3& dir, float maxT,
    const Vec3& v0, const Vec3& v1, const Vec3& v2,
    float& outT, Vec3& outNormal)
{
    Vec3 e1 = v1 - v0;
    Vec3 e2 = v2 - v0;
    Vec3 h = cross(dir, e2);
    float a = dot(e1, h);
    if (std::fabs(a) < 1e-8f) return false;
    float f = 1.0f / a;
    Vec3 s = orig - v0;
    float u = f * dot(s, h);
    if (u < -1e-5f || u > 1.0f + 1e-5f) return false;
    Vec3 q = cross(s, e1);
    float v = f * dot(dir, q);
    if (v < -1e-5f || u + v > 1.0f + 1e-5f) return false;
    float t = f * dot(e2, q);
    if (t < 0.0f || t > maxT) return false;
    outT = t;
    outNormal = normalize(cross(e1, e2));
    if (dot(outNormal, dir) > 0.0f) outNormal = -outNormal;
    return true;
}

// Oriented 3D gate intersection (segment p0 -> p1 vs plane centered at center with forward/right/up)
// Returns: +1 if crossed forward, -1 if crossed backward, 0 if no crossing
inline int intersectSegmentGate(
    const Vec3& p0, const Vec3& p1,
    const Vec3& gateCenter, const Vec3& gateRight, const Vec3& gateUp, const Vec3& gateFwd,
    float halfWidth, float minUp, float maxUp, float* outT = nullptr)
{
    float d0 = dot(p0 - gateCenter, gateFwd);
    float d1 = dot(p1 - gateCenter, gateFwd);
    if ((d0 < 0.0f && d1 < 0.0f) || (d0 > 0.0f && d1 > 0.0f)) return 0;
    float denom = d1 - d0;
    if (std::fabs(denom) < 1e-8f) return 0;
    float t = -d0 / denom;
    if (t < 0.0f || t > 1.0f) return 0;

    Vec3 hit = lerp(p0, p1, t);
    Vec3 rel = hit - gateCenter;
    float x = dot(rel, gateRight);
    float y = dot(rel, gateUp);
    if (std::fabs(x) <= halfWidth && y >= minUp && y <= maxUp) {
        if (outT) *outT = t;
        return denom > 0.0f ? 1 : -1;
    }
    return 0;
}

// Deterministic PRNG & Procedural Noise (zero external dependencies)
class Rng {
public:
    explicit Rng(uint64_t seed = 0x501A215C025AULL) : state_(seed ? seed : 1ULL) {}

    uint32_t nextU32() {
        uint64_t x = state_;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        state_ = x;
        return static_cast<uint32_t>(x >> 32);
    }

    float nextFloat() { return static_cast<float>(nextU32() & 0x00FFFFFFu) / 16777216.0f; }
    float range(float lo, float hi) { return lo + (hi - lo) * nextFloat(); }
    int rangeInt(int lo, int hiInclusive) {
        return lo + static_cast<int>(nextU32() % static_cast<uint32_t>(hiInclusive - lo + 1));
    }

private:
    uint64_t state_;
};

namespace noise {

inline uint32_t hash2D(int x, int y, uint32_t seed) {
    uint32_t h = static_cast<uint32_t>(x) * 374761393u + static_cast<uint32_t>(y) * 668265263u + seed * 1442695041u;
    h = (h ^ (h >> 13)) * 1274126177u;
    return h ^ (h >> 16);
}

inline float value2D(float x, float y, uint32_t seed = 1337u) {
    int ix = static_cast<int>(std::floor(x));
    int iy = static_cast<int>(std::floor(y));
    float fx = x - static_cast<float>(ix);
    float fy = y - static_cast<float>(iy);
    float u = fx * fx * (3.0f - 2.0f * fx);
    float v = fy * fy * (3.0f - 2.0f * fy);

    auto h = [&](int px, int py) {
        return static_cast<float>(hash2D(px, py, seed) & 0xFFFFu) / 65535.0f;
    };

    float a = h(ix, iy);
    float b = h(ix + 1, iy);
    float c = h(ix, iy + 1);
    float d = h(ix + 1, iy + 1);
    return lerpf(lerpf(a, b, u), lerpf(c, d, u), v);
}

// Tileable 2D value noise with integer period (for seamless textures!)
inline float valueTile2D(float x, float y, int periodX, int periodY, uint32_t seed = 1337u) {
    int ix = static_cast<int>(std::floor(x));
    int iy = static_cast<int>(std::floor(y));
    float fx = x - static_cast<float>(ix);
    float fy = y - static_cast<float>(iy);
    float u = fx * fx * (3.0f - 2.0f * fx);
    float v = fy * fy * (3.0f - 2.0f * fy);

    auto mod = [](int a, int m) { int r = a % m; return r < 0 ? r + m : r; };
    auto h = [&](int px, int py) {
        return static_cast<float>(hash2D(mod(px, periodX), mod(py, periodY), seed) & 0xFFFFu) / 65535.0f;
    };

    float a = h(ix, iy);
    float b = h(ix + 1, iy);
    float c = h(ix, iy + 1);
    float d = h(ix + 1, iy + 1);
    return lerpf(lerpf(a, b, u), lerpf(c, d, u), v);
}

inline float fbm2D(float x, float y, int octaves = 5, uint32_t seed = 1337u) {
    float sum = 0.0f;
    float amp = 0.5f;
    float freq = 1.0f;
    float norm = 0.0f;
    for (int i = 0; i < octaves; ++i) {
        sum += amp * value2D(x * freq, y * freq, seed + static_cast<uint32_t>(i) * 97u);
        norm += amp;
        amp *= 0.5f;
        freq *= 2.03f;
    }
    return sum / norm;
}

inline float fbmTile2D(float u, float v, int baseFreq, int octaves = 5, uint32_t seed = 1337u) {
    float sum = 0.0f;
    float amp = 0.5f;
    int freq = baseFreq;
    float norm = 0.0f;
    for (int i = 0; i < octaves; ++i) {
        sum += amp * valueTile2D(u * static_cast<float>(freq), v * static_cast<float>(freq),
                                 freq, freq, seed + static_cast<uint32_t>(i) * 131u);
        norm += amp;
        amp *= 0.5f;
        freq *= 2;
    }
    return sum / norm;
}

// Tileable cellular / Worley distance (for asphalt cracks, stone blocks, aggregate)
inline float worleyTile2D(float u, float v, int cells, uint32_t seed = 4242u) {
    float x = u * static_cast<float>(cells);
    float y = v * static_cast<float>(cells);
    int ix = static_cast<int>(std::floor(x));
    int iy = static_cast<int>(std::floor(y));
    float minD2 = 1e9f;
    auto mod = [](int a, int m) { int r = a % m; return r < 0 ? r + m : r; };

    for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
            int cx = mod(ix + dx, cells);
            int cy = mod(iy + dy, cells);
            uint32_t h1 = hash2D(cx, cy, seed);
            uint32_t h2 = hash2D(cx, cy, seed + 7919u);
            float px = static_cast<float>(ix + dx) + static_cast<float>(h1 & 0xFFFFu) / 65535.0f;
            float py = static_cast<float>(iy + dy) + static_cast<float>(h2 & 0xFFFFu) / 65535.0f;
            float ddx = px - x;
            float ddy = py - y;
            minD2 = std::min(minD2, ddx * ddx + ddy * ddy);
        }
    }
    return std::sqrt(minD2);
}

} // namespace noise
} // namespace sc
