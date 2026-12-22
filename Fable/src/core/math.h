// Halcyon Ridge — own math library (no third-party code).
//
// CONVENTIONS (used by the whole project)
//   Units ............ metres, seconds, kilograms, radians (physics); km/h only in the HUD.
//   World frame ...... right-handed, +Y up.  +X = east, +Z = south.
//   Vehicle frame .... +X forward, +Y up, +Z right   (forward x up = right).
//   Vectors .......... column vectors; a point is transformed as  p' = M * p.
//   Matrices ......... column-major storage (m[col*4+row]), same layout as GLSL mat4.
//   Composition ...... clip = Proj * View * Model * p ;  model = T * R * S.
//   Rotations ........ quaternion (x,y,z,w), right-hand rule; rotate(q,v) = q v q*.
//   View space ....... camera looks down -Z, +X right, +Y up.
//   Vulkan clip ...... Y flipped inside the projection matrix (image stays upright,
//                      front faces stay counter-clockwise); depth range [0,1],
//                      REVERSED-Z with an infinite far plane for the main views
//                      (near plane -> 1, infinity -> 0, depth test GREATER_OR_EQUAL);
//                      shadow maps use a normal [0,1] orthographic depth (LESS_OR_EQUAL).
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

namespace hr {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kTwoPi = 6.28318530717958647692f;
constexpr float kHalfPi = 1.57079632679489661923f;
constexpr float kDeg2Rad = kPi / 180.0f;
constexpr float kRad2Deg = 180.0f / kPi;

inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline float saturate(float v) { return clampf(v, 0.0f, 1.0f); }
inline float lerpf(float a, float b, float t) { return a + (b - a) * t; }
inline float smoothstep(float e0, float e1, float x) {
    float t = saturate((x - e0) / (e1 - e0));
    return t * t * (3.0f - 2.0f * t);
}
inline float signf(float v) { return v > 0.0f ? 1.0f : (v < 0.0f ? -1.0f : 0.0f); }
inline float sqr(float v) { return v * v; }
inline float wrapAngle(float a) {  // -> (-pi, pi]
    a = std::fmod(a + kPi, kTwoPi);
    if (a <= 0.0f) a += kTwoPi;
    return a - kPi;
}
// Frame-rate independent exponential approach: returns the blend factor for a time step.
inline float expBlend(float rate, float dt) { return 1.0f - std::exp(-rate * dt); }
inline float moveToward(float cur, float target, float maxDelta) {
    float d = target - cur;
    if (std::fabs(d) <= maxDelta) return target;
    return cur + (d > 0.0f ? maxDelta : -maxDelta);
}

// ---------------------------------------------------------------- Vec2
struct Vec2 {
    float x = 0.0f, y = 0.0f;
    constexpr Vec2() = default;
    constexpr Vec2(float x_, float y_) : x(x_), y(y_) {}
};
inline Vec2 operator+(Vec2 a, Vec2 b) { return {a.x + b.x, a.y + b.y}; }
inline Vec2 operator-(Vec2 a, Vec2 b) { return {a.x - b.x, a.y - b.y}; }
inline Vec2 operator*(Vec2 a, float s) { return {a.x * s, a.y * s}; }
inline Vec2 operator*(float s, Vec2 a) { return {a.x * s, a.y * s}; }
inline Vec2 operator-(Vec2 a) { return {-a.x, -a.y}; }
inline float dot(Vec2 a, Vec2 b) { return a.x * b.x + a.y * b.y; }
inline float cross(Vec2 a, Vec2 b) { return a.x * b.y - a.y * b.x; }
inline float length(Vec2 a) { return std::sqrt(dot(a, a)); }
inline Vec2 normalize(Vec2 a) {
    float l = length(a);
    return l > 1e-12f ? a * (1.0f / l) : Vec2{1.0f, 0.0f};
}
inline Vec2 lerp(Vec2 a, Vec2 b, float t) { return a + (b - a) * t; }

// ---------------------------------------------------------------- Vec3
struct Vec3 {
    float x = 0.0f, y = 0.0f, z = 0.0f;
    constexpr Vec3() = default;
    constexpr Vec3(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}
    constexpr explicit Vec3(float s) : x(s), y(s), z(s) {}
    float& operator[](int i) { return i == 0 ? x : (i == 1 ? y : z); }
    float operator[](int i) const { return i == 0 ? x : (i == 1 ? y : z); }
};
inline Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator*(Vec3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
inline Vec3 operator*(float s, Vec3 a) { return {a.x * s, a.y * s, a.z * s}; }
inline Vec3 operator*(Vec3 a, Vec3 b) { return {a.x * b.x, a.y * b.y, a.z * b.z}; }
inline Vec3 operator/(Vec3 a, float s) { float i = 1.0f / s; return {a.x * i, a.y * i, a.z * i}; }
inline Vec3 operator-(Vec3 a) { return {-a.x, -a.y, -a.z}; }
inline Vec3& operator+=(Vec3& a, Vec3 b) { a.x += b.x; a.y += b.y; a.z += b.z; return a; }
inline Vec3& operator-=(Vec3& a, Vec3 b) { a.x -= b.x; a.y -= b.y; a.z -= b.z; return a; }
inline Vec3& operator*=(Vec3& a, float s) { a.x *= s; a.y *= s; a.z *= s; return a; }
inline float dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 cross(Vec3 a, Vec3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline float lengthSq(Vec3 a) { return dot(a, a); }
inline float length(Vec3 a) { return std::sqrt(dot(a, a)); }
inline Vec3 normalize(Vec3 a, Vec3 fallback = Vec3{0.0f, 1.0f, 0.0f}) {
    float l = length(a);
    return l > 1e-12f ? a * (1.0f / l) : fallback;
}
inline Vec3 lerp(Vec3 a, Vec3 b, float t) { return a + (b - a) * t; }
inline Vec3 vmin(Vec3 a, Vec3 b) { return {std::min(a.x, b.x), std::min(a.y, b.y), std::min(a.z, b.z)}; }
inline Vec3 vmax(Vec3 a, Vec3 b) { return {std::max(a.x, b.x), std::max(a.y, b.y), std::max(a.z, b.z)}; }
inline bool isFinite(Vec3 a) { return std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z); }
inline Vec3 reflect(Vec3 v, Vec3 n) { return v - n * (2.0f * dot(v, n)); }
// Any unit vector perpendicular to n.
inline Vec3 anyPerp(Vec3 n) {
    Vec3 a = std::fabs(n.x) < 0.8f ? Vec3{1, 0, 0} : Vec3{0, 0, 1};
    return normalize(cross(n, a));
}

// ---------------------------------------------------------------- Vec4
struct Vec4 {
    float x = 0.0f, y = 0.0f, z = 0.0f, w = 0.0f;
    constexpr Vec4() = default;
    constexpr Vec4(float x_, float y_, float z_, float w_) : x(x_), y(y_), z(z_), w(w_) {}
    constexpr Vec4(Vec3 v, float w_) : x(v.x), y(v.y), z(v.z), w(w_) {}
    Vec3 xyz() const { return {x, y, z}; }
};
inline Vec4 operator+(Vec4 a, Vec4 b) { return {a.x + b.x, a.y + b.y, a.z + b.z, a.w + b.w}; }
inline Vec4 operator*(Vec4 a, float s) { return {a.x * s, a.y * s, a.z * s, a.w * s}; }
inline float dot(Vec4 a, Vec4 b) { return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w; }

// ---------------------------------------------------------------- Mat3 (column-major)
struct Mat3 {
    float m[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    float& at(int row, int col) { return m[col * 3 + row]; }
    float at(int row, int col) const { return m[col * 3 + row]; }
    Vec3 col(int c) const { return {m[c * 3], m[c * 3 + 1], m[c * 3 + 2]}; }
    void setCol(int c, Vec3 v) { m[c * 3] = v.x; m[c * 3 + 1] = v.y; m[c * 3 + 2] = v.z; }
    static Mat3 fromCols(Vec3 a, Vec3 b, Vec3 c) { Mat3 r; r.setCol(0, a); r.setCol(1, b); r.setCol(2, c); return r; }
    static Mat3 diag(float a, float b, float c) { Mat3 r; r.m[0] = a; r.m[4] = b; r.m[8] = c; return r; }
};
inline Vec3 operator*(const Mat3& a, Vec3 v) {
    return {a.m[0] * v.x + a.m[3] * v.y + a.m[6] * v.z,
            a.m[1] * v.x + a.m[4] * v.y + a.m[7] * v.z,
            a.m[2] * v.x + a.m[5] * v.y + a.m[8] * v.z};
}
inline Mat3 operator*(const Mat3& a, const Mat3& b) {
    Mat3 r;
    for (int c = 0; c < 3; ++c) r.setCol(c, a * b.col(c));
    return r;
}
inline Mat3 transpose(const Mat3& a) {
    Mat3 r;
    for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) r.at(i, j) = a.at(j, i);
    return r;
}
inline Mat3 inverse(const Mat3& a) {
    Vec3 c0 = a.col(0), c1 = a.col(1), c2 = a.col(2);
    Vec3 r0 = cross(c1, c2), r1 = cross(c2, c0), r2 = cross(c0, c1);
    float det = dot(c0, r0);
    float inv = std::fabs(det) > 1e-20f ? 1.0f / det : 0.0f;
    Mat3 r;  // rows of the inverse are r0,r1,r2 scaled
    r.at(0, 0) = r0.x * inv; r.at(0, 1) = r0.y * inv; r.at(0, 2) = r0.z * inv;
    r.at(1, 0) = r1.x * inv; r.at(1, 1) = r1.y * inv; r.at(1, 2) = r1.z * inv;
    r.at(2, 0) = r2.x * inv; r.at(2, 1) = r2.y * inv; r.at(2, 2) = r2.z * inv;
    return r;
}

// ---------------------------------------------------------------- Quat
struct Quat {
    float x = 0.0f, y = 0.0f, z = 0.0f, w = 1.0f;
    constexpr Quat() = default;
    constexpr Quat(float x_, float y_, float z_, float w_) : x(x_), y(y_), z(z_), w(w_) {}
};
inline Quat operator*(Quat a, Quat b) {
    return {a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
            a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
}
inline Quat conjugate(Quat q) { return {-q.x, -q.y, -q.z, q.w}; }
inline Quat normalize(Quat q) {
    float l = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    if (l < 1e-12f) return Quat{};
    float i = 1.0f / l;
    return {q.x * i, q.y * i, q.z * i, q.w * i};
}
inline Quat quatAxisAngle(Vec3 axis, float angle) {
    float s = std::sin(angle * 0.5f);
    return {axis.x * s, axis.y * s, axis.z * s, std::cos(angle * 0.5f)};
}
inline Vec3 rotate(Quat q, Vec3 v) {
    Vec3 u{q.x, q.y, q.z};
    Vec3 t = cross(u, v) * 2.0f;
    return v + t * q.w + cross(u, t);
}
inline Vec3 rotateInv(Quat q, Vec3 v) { return rotate(conjugate(q), v); }
inline Mat3 toMat3(Quat q) {
    return Mat3::fromCols(rotate(q, {1, 0, 0}), rotate(q, {0, 1, 0}), rotate(q, {0, 0, 1}));
}
inline Quat quatFromMat3(const Mat3& m) {
    float tr = m.at(0, 0) + m.at(1, 1) + m.at(2, 2);
    Quat q;
    if (tr > 0.0f) {
        float s = std::sqrt(tr + 1.0f) * 2.0f;
        q.w = 0.25f * s;
        q.x = (m.at(2, 1) - m.at(1, 2)) / s;
        q.y = (m.at(0, 2) - m.at(2, 0)) / s;
        q.z = (m.at(1, 0) - m.at(0, 1)) / s;
    } else if (m.at(0, 0) > m.at(1, 1) && m.at(0, 0) > m.at(2, 2)) {
        float s = std::sqrt(1.0f + m.at(0, 0) - m.at(1, 1) - m.at(2, 2)) * 2.0f;
        q.w = (m.at(2, 1) - m.at(1, 2)) / s;
        q.x = 0.25f * s;
        q.y = (m.at(0, 1) + m.at(1, 0)) / s;
        q.z = (m.at(0, 2) + m.at(2, 0)) / s;
    } else if (m.at(1, 1) > m.at(2, 2)) {
        float s = std::sqrt(1.0f + m.at(1, 1) - m.at(0, 0) - m.at(2, 2)) * 2.0f;
        q.w = (m.at(0, 2) - m.at(2, 0)) / s;
        q.x = (m.at(0, 1) + m.at(1, 0)) / s;
        q.y = 0.25f * s;
        q.z = (m.at(1, 2) + m.at(2, 1)) / s;
    } else {
        float s = std::sqrt(1.0f + m.at(2, 2) - m.at(0, 0) - m.at(1, 1)) * 2.0f;
        q.w = (m.at(1, 0) - m.at(0, 1)) / s;
        q.x = (m.at(0, 2) + m.at(2, 0)) / s;
        q.y = (m.at(1, 2) + m.at(2, 1)) / s;
        q.z = 0.25f * s;
    }
    return normalize(q);
}
// Orientation from a forward (+X) and an approximate up (+Y) direction.
inline Quat quatFromBasis(Vec3 forward, Vec3 up) {
    Vec3 f = normalize(forward, {1, 0, 0});
    Vec3 r = normalize(cross(f, up), {0, 0, 1});
    Vec3 u = cross(r, f);
    return quatFromMat3(Mat3::fromCols(f, u, r));
}
inline Quat nlerp(Quat a, Quat b, float t) {
    float d = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
    float s = d < 0.0f ? -1.0f : 1.0f;
    return normalize(Quat{a.x + (b.x * s - a.x) * t, a.y + (b.y * s - a.y) * t,
                          a.z + (b.z * s - a.z) * t, a.w + (b.w * s - a.w) * t});
}
// q' = q + 0.5 * dt * (omega_world) * q
inline Quat integrate(Quat q, Vec3 omegaWorld, float dt) {
    Quat dq{omegaWorld.x * dt * 0.5f, omegaWorld.y * dt * 0.5f, omegaWorld.z * dt * 0.5f, 0.0f};
    Quat r = dq * q;
    return normalize(Quat{q.x + r.x, q.y + r.y, q.z + r.z, q.w + r.w});
}

// ---------------------------------------------------------------- Mat4 (column-major)
struct Mat4 {
    float m[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    float& at(int row, int col) { return m[col * 4 + row]; }
    float at(int row, int col) const { return m[col * 4 + row]; }
    Vec4 col(int c) const { return {m[c * 4], m[c * 4 + 1], m[c * 4 + 2], m[c * 4 + 3]}; }
    Vec4 row(int r) const { return {m[r], m[4 + r], m[8 + r], m[12 + r]}; }
    void setCol(int c, Vec4 v) { m[c * 4] = v.x; m[c * 4 + 1] = v.y; m[c * 4 + 2] = v.z; m[c * 4 + 3] = v.w; }
};
inline Vec4 operator*(const Mat4& a, Vec4 v) {
    return {a.m[0] * v.x + a.m[4] * v.y + a.m[8] * v.z + a.m[12] * v.w,
            a.m[1] * v.x + a.m[5] * v.y + a.m[9] * v.z + a.m[13] * v.w,
            a.m[2] * v.x + a.m[6] * v.y + a.m[10] * v.z + a.m[14] * v.w,
            a.m[3] * v.x + a.m[7] * v.y + a.m[11] * v.z + a.m[15] * v.w};
}
inline Mat4 operator*(const Mat4& a, const Mat4& b) {
    Mat4 r;
    for (int c = 0; c < 4; ++c) r.setCol(c, a * b.col(c));
    return r;
}
inline Vec3 transformPoint(const Mat4& a, Vec3 p) { return (a * Vec4{p, 1.0f}).xyz(); }
inline Vec3 transformDir(const Mat4& a, Vec3 d) { return (a * Vec4{d, 0.0f}).xyz(); }
inline Mat4 translation(Vec3 t) { Mat4 r; r.m[12] = t.x; r.m[13] = t.y; r.m[14] = t.z; return r; }
inline Mat4 scaling(Vec3 s) { Mat4 r; r.m[0] = s.x; r.m[5] = s.y; r.m[10] = s.z; return r; }
inline Mat4 fromRotTrans(const Mat3& R, Vec3 t) {
    Mat4 r;
    for (int c = 0; c < 3; ++c) { Vec3 v = R.col(c); r.setCol(c, Vec4{v, 0.0f}); }
    r.setCol(3, Vec4{t, 1.0f});
    return r;
}
inline Mat4 fromQuatTrans(Quat q, Vec3 t) { return fromRotTrans(toMat3(q), t); }
inline Mat4 rotationAxis(Vec3 axis, float angle) { return fromQuatTrans(quatAxisAngle(axis, angle), Vec3{}); }
inline Mat4 transpose(const Mat4& a) {
    Mat4 r;
    for (int i = 0; i < 4; ++i) for (int j = 0; j < 4; ++j) r.at(i, j) = a.at(j, i);
    return r;
}
// Inverse of a rigid transform (rotation + translation only).
inline Mat4 inverseRigid(const Mat4& a) {
    Mat3 R;
    for (int c = 0; c < 3; ++c) R.setCol(c, a.col(c).xyz());
    Mat3 Rt = transpose(R);
    Vec3 t = a.col(3).xyz();
    return fromRotTrans(Rt, -(Rt * t));
}
// General 4x4 inverse (cofactor expansion).
inline Mat4 inverse(const Mat4& a) {
    const float* m = a.m;
    float inv[16];
    inv[0] = m[5] * m[10] * m[15] - m[5] * m[11] * m[14] - m[9] * m[6] * m[15] + m[9] * m[7] * m[14] + m[13] * m[6] * m[11] - m[13] * m[7] * m[10];
    inv[4] = -m[4] * m[10] * m[15] + m[4] * m[11] * m[14] + m[8] * m[6] * m[15] - m[8] * m[7] * m[14] - m[12] * m[6] * m[11] + m[12] * m[7] * m[10];
    inv[8] = m[4] * m[9] * m[15] - m[4] * m[11] * m[13] - m[8] * m[5] * m[15] + m[8] * m[7] * m[13] + m[12] * m[5] * m[11] - m[12] * m[7] * m[9];
    inv[12] = -m[4] * m[9] * m[14] + m[4] * m[10] * m[13] + m[8] * m[5] * m[14] - m[8] * m[6] * m[13] - m[12] * m[5] * m[10] + m[12] * m[6] * m[9];
    inv[1] = -m[1] * m[10] * m[15] + m[1] * m[11] * m[14] + m[9] * m[2] * m[15] - m[9] * m[3] * m[14] - m[13] * m[2] * m[11] + m[13] * m[3] * m[10];
    inv[5] = m[0] * m[10] * m[15] - m[0] * m[11] * m[14] - m[8] * m[2] * m[15] + m[8] * m[3] * m[14] + m[12] * m[2] * m[11] - m[12] * m[3] * m[10];
    inv[9] = -m[0] * m[9] * m[15] + m[0] * m[11] * m[13] + m[8] * m[1] * m[15] - m[8] * m[3] * m[13] - m[12] * m[1] * m[11] + m[12] * m[3] * m[9];
    inv[13] = m[0] * m[9] * m[14] - m[0] * m[10] * m[13] - m[8] * m[1] * m[14] + m[8] * m[2] * m[13] + m[12] * m[1] * m[10] - m[12] * m[2] * m[9];
    inv[2] = m[1] * m[6] * m[15] - m[1] * m[7] * m[14] - m[5] * m[2] * m[15] + m[5] * m[3] * m[14] + m[13] * m[2] * m[7] - m[13] * m[3] * m[6];
    inv[6] = -m[0] * m[6] * m[15] + m[0] * m[7] * m[14] + m[4] * m[2] * m[15] - m[4] * m[3] * m[14] - m[12] * m[2] * m[7] + m[12] * m[3] * m[6];
    inv[10] = m[0] * m[5] * m[15] - m[0] * m[7] * m[13] - m[4] * m[1] * m[15] + m[4] * m[3] * m[13] + m[12] * m[1] * m[7] - m[12] * m[3] * m[5];
    inv[14] = -m[0] * m[5] * m[14] + m[0] * m[6] * m[13] + m[4] * m[1] * m[14] - m[4] * m[2] * m[13] - m[12] * m[1] * m[6] + m[12] * m[2] * m[5];
    inv[3] = -m[1] * m[6] * m[11] + m[1] * m[7] * m[10] + m[5] * m[2] * m[11] - m[5] * m[3] * m[10] - m[9] * m[2] * m[7] + m[9] * m[3] * m[6];
    inv[7] = m[0] * m[6] * m[11] - m[0] * m[7] * m[10] - m[4] * m[2] * m[11] + m[4] * m[3] * m[10] + m[8] * m[2] * m[7] - m[8] * m[3] * m[6];
    inv[11] = -m[0] * m[5] * m[11] + m[0] * m[7] * m[9] + m[4] * m[1] * m[11] - m[4] * m[3] * m[9] - m[8] * m[1] * m[7] + m[8] * m[3] * m[5];
    inv[15] = m[0] * m[5] * m[10] - m[0] * m[6] * m[9] - m[4] * m[1] * m[10] + m[4] * m[2] * m[9] + m[8] * m[1] * m[6] - m[8] * m[2] * m[5];
    float det = m[0] * inv[0] + m[1] * inv[4] + m[2] * inv[8] + m[3] * inv[12];
    Mat4 r;
    float id = std::fabs(det) > 1e-30f ? 1.0f / det : 0.0f;
    for (int i = 0; i < 16; ++i) r.m[i] = inv[i] * id;
    return r;
}
// Right-handed view matrix: camera at eye looking at target (view space looks down -Z).
inline Mat4 lookAt(Vec3 eye, Vec3 target, Vec3 up) {
    Vec3 f = normalize(target - eye, {1, 0, 0});
    Vec3 r = normalize(cross(f, up), {0, 0, 1});
    Vec3 u = cross(r, f);
    Mat4 m;
    m.at(0, 0) = r.x; m.at(0, 1) = r.y; m.at(0, 2) = r.z; m.at(0, 3) = -dot(r, eye);
    m.at(1, 0) = u.x; m.at(1, 1) = u.y; m.at(1, 2) = u.z; m.at(1, 3) = -dot(u, eye);
    m.at(2, 0) = -f.x; m.at(2, 1) = -f.y; m.at(2, 2) = -f.z; m.at(2, 3) = dot(f, eye);
    m.at(3, 0) = 0; m.at(3, 1) = 0; m.at(3, 2) = 0; m.at(3, 3) = 1;
    return m;
}
// Vulkan perspective: reversed-Z, infinite far plane, Y flipped. z_ndc = zNear / distance.
inline Mat4 perspectiveRevZ(float fovY, float aspect, float zNear) {
    float f = 1.0f / std::tan(fovY * 0.5f);
    Mat4 m;
    std::memset(m.m, 0, sizeof(m.m));
    m.at(0, 0) = f / aspect;
    m.at(1, 1) = -f;
    m.at(2, 3) = zNear;
    m.at(3, 2) = -1.0f;
    return m;
}
// Vulkan orthographic projection, depth [0,1] (near -> 0), Y flipped. View space looks down -Z.
inline Mat4 orthoVk(float l, float r, float b, float t, float zNear, float zFar) {
    Mat4 m;
    std::memset(m.m, 0, sizeof(m.m));
    m.at(0, 0) = 2.0f / (r - l);
    m.at(1, 1) = -2.0f / (t - b);
    m.at(2, 2) = -1.0f / (zFar - zNear);
    m.at(0, 3) = -(r + l) / (r - l);
    m.at(1, 3) = (t + b) / (t - b);
    m.at(2, 3) = -zNear / (zFar - zNear);
    m.at(3, 3) = 1.0f;
    return m;
}
// Householder reflection about the plane n.p + d = 0 (n unit length).
inline Mat4 reflectionMatrix(Vec3 n, float d) {
    Mat4 m;
    m.at(0, 0) = 1 - 2 * n.x * n.x; m.at(0, 1) = -2 * n.x * n.y; m.at(0, 2) = -2 * n.x * n.z; m.at(0, 3) = -2 * n.x * d;
    m.at(1, 0) = -2 * n.y * n.x; m.at(1, 1) = 1 - 2 * n.y * n.y; m.at(1, 2) = -2 * n.y * n.z; m.at(1, 3) = -2 * n.y * d;
    m.at(2, 0) = -2 * n.z * n.x; m.at(2, 1) = -2 * n.z * n.y; m.at(2, 2) = 1 - 2 * n.z * n.z; m.at(2, 3) = -2 * n.z * d;
    return m;
}

// ---------------------------------------------------------------- Bounds / frustum
struct Aabb {
    Vec3 lo{1e30f, 1e30f, 1e30f}, hi{-1e30f, -1e30f, -1e30f};
    void add(Vec3 p) { lo = vmin(lo, p); hi = vmax(hi, p); }
    void add(const Aabb& b) { lo = vmin(lo, b.lo); hi = vmax(hi, b.hi); }
    Vec3 center() const { return (lo + hi) * 0.5f; }
    Vec3 extent() const { return (hi - lo) * 0.5f; }
    bool valid() const { return lo.x <= hi.x; }
};
struct Frustum {
    Vec4 planes[6];  // inside when dot(plane, (p,1)) >= 0
    int count = 6;
};
// Planes of a clip volume  -w<=x<=w, -w<=y<=w, 0<=z<=w  (Gribb-Hartmann).
// For the reversed infinite projection the "z >= 0" plane is degenerate and is skipped (count = 5).
inline Frustum frustumFromViewProj(const Mat4& vp, bool infiniteFar) {
    Frustum f;
    Vec4 r0 = vp.row(0), r1 = vp.row(1), r2 = vp.row(2), r3 = vp.row(3);
    auto norm = [](Vec4 p) {
        float l = std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
        return l > 1e-20f ? p * (1.0f / l) : p;
    };
    f.planes[0] = norm(r3 + r0);
    f.planes[1] = norm(r3 + r0 * -1.0f);
    f.planes[2] = norm(r3 + r1);
    f.planes[3] = norm(r3 + r1 * -1.0f);
    f.planes[4] = norm(r3 + r2 * -1.0f);  // z <= w
    f.planes[5] = norm(r2);               // z >= 0
    f.count = infiniteFar ? 5 : 6;
    return f;
}
inline bool aabbInFrustum(const Frustum& f, const Aabb& b) {
    Vec3 c = b.center(), e = b.extent();
    for (int i = 0; i < f.count; ++i) {
        const Vec4& p = f.planes[i];
        float r = e.x * std::fabs(p.x) + e.y * std::fabs(p.y) + e.z * std::fabs(p.z);
        if (p.x * c.x + p.y * c.y + p.z * c.z + p.w < -r) return false;
    }
    return true;
}

// ---------------------------------------------------------------- Intersections
// Ray (o + t*d) vs triangle, Moeller-Trumbore, double sided. Returns true and t in [0, tMax].
inline bool rayTriangle(Vec3 o, Vec3 d, Vec3 a, Vec3 b, Vec3 c, float tMax, float& tOut) {
    Vec3 e1 = b - a, e2 = c - a;
    Vec3 p = cross(d, e2);
    float det = dot(e1, p);
    if (std::fabs(det) < 1e-12f) return false;
    float inv = 1.0f / det;
    Vec3 s = o - a;
    float u = dot(s, p) * inv;
    if (u < -1e-5f || u > 1.00001f) return false;
    Vec3 q = cross(s, e1);
    float v = dot(d, q) * inv;
    if (v < -1e-5f || u + v > 1.00001f) return false;
    float t = dot(e2, q) * inv;
    if (t < 0.0f || t > tMax) return false;
    tOut = t;
    return true;
}
// 2D segment intersection p + t*r, q + u*s. Returns true when 0<=t<=1 and 0<=u<=1.
inline bool segSeg2D(Vec2 p, Vec2 p2, Vec2 q, Vec2 q2, float& t, float& u) {
    Vec2 r = p2 - p, s = q2 - q;
    float den = cross(r, s);
    if (std::fabs(den) < 1e-12f) return false;
    Vec2 qp = q - p;
    t = cross(qp, s) / den;
    u = cross(qp, r) / den;
    return t >= 0.0f && t <= 1.0f && u >= 0.0f && u <= 1.0f;
}
inline Vec3 closestOnSegment(Vec3 p, Vec3 a, Vec3 b, float* tOut = nullptr) {
    Vec3 ab = b - a;
    float l2 = dot(ab, ab);
    float t = l2 > 1e-12f ? clampf(dot(p - a, ab) / l2, 0.0f, 1.0f) : 0.0f;
    if (tOut) *tOut = t;
    return a + ab * t;
}

// ---------------------------------------------------------------- Interpolation / splines
// Uniform cubic B-spline basis for local parameter t in [0,1] over control points P0..P3.
inline void bsplineBasis(float t, float w[4]) {
    float t2 = t * t, t3 = t2 * t, it = 1.0f - t;
    w[0] = it * it * it / 6.0f;
    w[1] = (3.0f * t3 - 6.0f * t2 + 4.0f) / 6.0f;
    w[2] = (-3.0f * t3 + 3.0f * t2 + 3.0f * t + 1.0f) / 6.0f;
    w[3] = t3 / 6.0f;
}
inline Vec3 catmullRom(Vec3 p0, Vec3 p1, Vec3 p2, Vec3 p3, float t) {
    float t2 = t * t, t3 = t2 * t;
    return (p1 * 2.0f + (p2 - p0) * t + (p0 * 2.0f - p1 * 5.0f + p2 * 4.0f - p3) * t2 +
            (p1 * 3.0f - p0 - p2 * 3.0f + p3) * t3) * 0.5f;
}
inline float hermite(float p0, float m0, float p1, float m1, float t) {
    float t2 = t * t, t3 = t2 * t;
    return (2 * t3 - 3 * t2 + 1) * p0 + (t3 - 2 * t2 + t) * m0 + (-2 * t3 + 3 * t2) * p1 + (t3 - t2) * m1;
}
// Critically damped spring towards a target (frame-rate independent, unconditionally stable).
inline float springDamp(float cur, float target, float& vel, float halfLife, float dt) {
    float omega = 2.0f * 0.693147f / std::max(halfLife, 1e-4f);
    float x = omega * dt;
    float e = 1.0f / (1.0f + x + 0.48f * x * x + 0.235f * x * x * x);
    float change = cur - target;
    float temp = (vel + omega * change) * dt;
    vel = (vel - omega * temp) * e;
    return target + (change + temp) * e;
}
inline Vec3 springDamp(Vec3 cur, Vec3 target, Vec3& vel, float halfLife, float dt) {
    return {springDamp(cur.x, target.x, vel.x, halfLife, dt), springDamp(cur.y, target.y, vel.y, halfLife, dt),
            springDamp(cur.z, target.z, vel.z, halfLife, dt)};
}

// ---------------------------------------------------------------- Deterministic random / hashing
struct Rng {
    uint64_t s;
    explicit Rng(uint64_t seed = 0x9E3779B97F4A7C15ull) : s(seed ? seed : 1) {}
    uint32_t nextU32() {  // xorshift64* (own implementation of the published recurrence)
        s ^= s >> 12; s ^= s << 25; s ^= s >> 27;
        return static_cast<uint32_t>((s * 0x2545F4914F6CDD1Dull) >> 32);
    }
    float uniform() { return static_cast<float>(nextU32() >> 8) * (1.0f / 16777216.0f); }
    float range(float a, float b) { return a + (b - a) * uniform(); }
    int rangeInt(int a, int b) { return a + static_cast<int>(nextU32() % static_cast<uint32_t>(b - a + 1)); }
};
inline uint32_t hashU32(uint32_t x) {
    x ^= x >> 16; x *= 0x7feb352du; x ^= x >> 15; x *= 0x846ca68bu; x ^= x >> 16;
    return x;
}
inline uint32_t hash2(int x, int y, uint32_t seed = 0) {
    return hashU32(static_cast<uint32_t>(x) * 0x9E3779B1u ^ hashU32(static_cast<uint32_t>(y) + seed * 0x85EBCA6Bu + 0x165667B1u));
}
inline float hashToFloat(uint32_t h) { return static_cast<float>(h >> 8) * (1.0f / 16777216.0f); }
// Smooth value noise in 2D (range 0..1); period > 0 makes it tile with that lattice period.
inline float valueNoise(float x, float y, uint32_t seed = 0, int period = 0) {
    float fx = std::floor(x), fy = std::floor(y);
    int ix = static_cast<int>(fx), iy = static_cast<int>(fy);
    float tx = x - fx, ty = y - fy;
    tx = tx * tx * (3.0f - 2.0f * tx);
    ty = ty * ty * (3.0f - 2.0f * ty);
    auto w = [period](int v) { return period > 0 ? ((v % period) + period) % period : v; };
    float a = hashToFloat(hash2(w(ix), w(iy), seed)), b = hashToFloat(hash2(w(ix + 1), w(iy), seed));
    float c = hashToFloat(hash2(w(ix), w(iy + 1), seed)), d = hashToFloat(hash2(w(ix + 1), w(iy + 1), seed));
    return lerpf(lerpf(a, b, tx), lerpf(c, d, tx), ty);
}
inline float fbm(float x, float y, int octaves, uint32_t seed = 0, int period = 0) {
    float sum = 0.0f, amp = 0.5f, norm = 0.0f;
    for (int i = 0; i < octaves; ++i) {
        sum += amp * valueNoise(x, y, seed + static_cast<uint32_t>(i) * 17u, period);
        norm += amp;
        x *= 2.0f; y *= 2.0f; amp *= 0.5f;
        if (period > 0) period *= 2;
    }
    return sum / norm;
}

}  // namespace hr
