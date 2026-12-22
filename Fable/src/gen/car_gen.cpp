#include "car_gen.h"

#include <cmath>
#include <functional>
#include <initializer_list>
#include <map>

namespace hr {
namespace {

// ------------------------------------------------------------------------------------------
// Design curves: smooth (cubic Hermite) functions of the station x along the car.
// ------------------------------------------------------------------------------------------
struct Curve {
    std::vector<Vec2> k;
    Curve() = default;
    Curve(std::initializer_list<Vec2> l) : k(l) {}
    float operator()(float x) const {
        size_t n = k.size();
        if (x <= k[0].x) return k[0].y;
        if (x >= k[n - 1].x) return k[n - 1].y;
        size_t i = 0;
        while (i + 2 < n && x > k[i + 1].x) ++i;
        auto tangent = [&](size_t j) {
            size_t a = j > 0 ? j - 1 : j, b = j + 1 < n ? j + 1 : j;
            return (k[b].y - k[a].y) / (k[b].x - k[a].x);
        };
        float h = k[i + 1].x - k[i].x, t = (x - k[i].x) / h;
        return hermite(k[i].y, tangent(i) * h, k[i + 1].y, tangent(i + 1) * h, t);
    }
};

using Field = std::function<float(float x, float v, const Vec3& pos)>;

// Everything that makes one car body: stations, profile curves, glazing and lamp regions.
// The body is a loft: every cross-section is a rounded polygon through nine feature points
// (floor centre, floor edge, sill, lower side, widest point, shoulder, belt line, roof rail /
// bonnet edge, top centre). v in [0,8] runs around the half section; integer v sits on a feature.
struct Body {
    int id = kCarPlayer;
    float tail = -2.25f, nose = 2.225f;             // stations of the two ends
    float axF = 1.325f, axR = -1.325f;              // axle stations
    float taperF = 1.80f, taperR = -1.85f;          // where the plan-view rounding of nose / tail starts
    float expF = 2.4f, expR = 2.8f;                 // super-ellipse exponents of that rounding
    float cabR0 = -1.9f, cabR1 = -1.6f, cabF0 = 0.85f, cabF1 = 1.05f;   // cabin blend (shoulder sharpness)
    float shellX0 = -1.78f, shellX1 = 0.96f;        // interior shell behind the panels between these stations
    Curve yFloor, yLow, yWide, yBelt, yRail, yTop, zSill, zLow, zWide, zBelt, zRail;
    Field sideGlass, windshield, rearWindow, headlight, taillight, reverse, grille, trim, lowerBlack;

    float taper(float x) const {   // plan-view rounding of nose and tail (super-ellipse)
        if (x > taperF) {
            float t = saturate((x - taperF) / (nose - taperF));
            return std::pow(std::max(0.0f, 1.0f - std::pow(t, expF)), 1.0f / expF);
        }
        if (x < taperR) {
            float t = saturate((taperR - x) / (taperR - tail));
            return std::pow(std::max(0.0f, 1.0f - std::pow(t, expR)), 1.0f / expR);
        }
        return 1.0f;
    }
    float cabin(float x) const { return smoothstep(cabR0, cabR1, x) * (1.0f - smoothstep(cabF0, cabF1, x)); }

    void features(float x, Vec2 P[9], float sharp[9]) const {   // P = (y, z)
        float tp = taper(x), cab = cabin(x);
        float yf = yFloor(x), zs = zSill(x), zw = zWide(x), yb = yBelt(x);
        P[0] = {yf, 0.0f};
        P[1] = {yf, (zs - 0.14f) * tp};
        P[2] = {yf + 0.065f, zs * tp};
        P[3] = {yLow(x), zLow(x) * tp};
        P[4] = {yWide(x), zw * tp};
        P[5] = {yb - 0.035f, (zw - lerpf(0.045f, 0.022f, cab)) * tp};
        P[6] = {yb, zBelt(x) * tp};
        P[7] = {yRail(x), zRail(x) * tp};
        P[8] = {yTop(x), 0.0f};
        const float s[9] = {0.0f, 0.35f, 0.15f, 0.0f, 0.0f, 0.5f, 0.55f, lerpf(0.62f, 0.3f, cab), 0.0f};
        for (int i = 0; i < 9; ++i) sharp[i] = s[i];
    }

    Vec3 point(float x, float v) const {
        Vec2 P[9];
        float sharp[9];
        features(x, P, sharp);
        v = clampf(v, 0.0f, 8.0f);
        int k = std::clamp(static_cast<int>(std::floor(v + 0.5f)), 0, 8);
        float u = v - static_cast<float>(k) + 0.5f;
        Vec2 prev = k > 0 ? P[k - 1] : Vec2{P[1].x, -P[1].y};
        Vec2 next = k < 8 ? P[k + 1] : Vec2{P[7].x, -P[7].y};
        float half = 0.5f * (1.0f - sharp[k]);
        Vec2 A = lerp(P[k], prev, half), B = lerp(P[k], next, half);
        Vec2 Mp = (P[k] + prev) * 0.5f, Mn = (P[k] + next) * 0.5f;
        float a = 0.4f * sharp[k];
        Vec2 q;
        if (a > 1e-5f && u < a) q = lerp(Mp, A, u / a);
        else if (a > 1e-5f && u > 1.0f - a) q = lerp(B, Mn, (u - (1.0f - a)) / a);
        else {
            float t = (u - a) / (1.0f - 2.0f * a), it = 1.0f - t;
            q = A * (it * it) + P[k] * (2.0f * it * t) + B * (t * t);
        }
        return {x, q.x, q.y};
    }
    Vec3 normal(float x, float v) const {
        const float hx = 0.004f, hv = 0.012f;
        float xa = std::max(x - hx, tail + 1e-4f), xb = std::min(x + hx, nose - 1e-4f);
        float va = std::max(v - hv, 0.0f), vb = std::min(v + hv, 8.0f);
        Vec3 du = point(xb, v) - point(xa, v), dv = point(x, vb) - point(x, va);
        Vec3 n = cross(du, dv);
        float l = length(n);
        if (l < 1e-9f) return x > 0.0f ? Vec3{1, 0, 0} : Vec3{-1, 0, 0};
        n = n * (1.0f / l);
        if (point(x, v).z < 1e-4f) n = normalize(Vec3{n.x, n.y, 0.0f}, x > 0.0f ? Vec3{1, 0, 0} : Vec3{-1, 0, 0});   // no crease on the centre line
        return n;
    }
};

enum Label { L_PAINT = 0, L_GLASS, L_LENS, L_TAIL, L_REVERSE, L_GRILLE, L_TRIM, L_BLACK, L_COUNT };

struct Poly {
    std::vector<Vec2> p;   // (x, v)
    int label = L_PAINT;
    float fieldMin = 1.0f;   // smallest field value of its label over the vertices (for insets)
};
const Rgba kWhite = rgba(1, 1, 1);
Mat cm(CarMat id, float rough, float metal = 0.0f, CarLight light = kLightNone) { return {static_cast<uint8_t>(id), u8(rough), u8(metal), static_cast<uint8_t>(light)}; }

struct BodyBuilder {
    const Body& B;
    const CarShape& S;
    MeshData& opaque;
    MeshData& glass;
    std::map<uint64_t, uint32_t> cache[2];
    std::vector<Vec2> archPts[2];   // boundary points (x, v) of the front / rear arch cut
    std::vector<Field> insetField;

    BodyBuilder(const Body& b, const CarShape& s, MeshData& o, MeshData& g) : B(b), S(s), opaque(o), glass(g) {}

    static uint64_t key(float x, float v, int label, int side, int variant) {
        uint64_t kx = static_cast<uint64_t>(std::llround((static_cast<double>(x) + 4.0) * 20000.0));
        uint64_t kv = static_cast<uint64_t>(std::llround(static_cast<double>(v) * 20000.0));
        return (kx << 40) | (kv << 20) | (static_cast<uint64_t>(label) << 8) | (static_cast<uint64_t>(variant) << 4) | static_cast<uint64_t>(side > 0 ? 1 : 0);
    }

    void split(const Poly& in, const Field& f, Poly& inside, Poly& outside, std::vector<Vec2>* boundary) const {
        size_t n = in.p.size();
        std::vector<float> val(n);
        for (size_t i = 0; i < n; ++i) val[i] = f(in.p[i].x, in.p[i].y, B.point(in.p[i].x, in.p[i].y));
        for (size_t i = 0; i < n; ++i) {
            size_t j = (i + 1) % n;
            (val[i] > 0.0f ? inside : outside).p.push_back(in.p[i]);
            if ((val[i] > 0.0f) != (val[j] > 0.0f)) {
                Vec2 a = in.p[i], b = in.p[j];
                float fa = val[i], lo = 0.0f, hi = 1.0f;
                for (int it = 0; it < 14; ++it) {
                    float mid = (lo + hi) * 0.5f;
                    Vec2 c = lerp(a, b, mid);
                    float fm = f(c.x, c.y, B.point(c.x, c.y));
                    if ((fm > 0.0f) == (fa > 0.0f)) lo = mid; else hi = mid;
                }
                Vec2 c = lerp(a, b, (lo + hi) * 0.5f);
                inside.p.push_back(c);
                outside.p.push_back(c);
                if (boundary) boundary->push_back(c);
            }
        }
    }

    // vertex attributes per region
    void style(int label, float x, float v, const Vec3& p, Rgba& col, Mat& mat, float& inset) const {
        float ao = 1.0f;
        if (v < 1.3f) ao = 0.4f;
        else if (p.y < 0.26f) ao = 0.7f;
        for (float ax : {B.axF, B.axR}) {
            float r = std::sqrt(sqr(p.x - ax) + sqr(p.y - S.wheelRadius));
            if (r < S.archRadius + 0.06f && std::fabs(p.z) > 0.5f) ao *= lerpf(0.72f, 1.0f, saturate((r - S.archRadius) / 0.06f));
        }
        inset = 0.0f;
        (void)x;
        switch (label) {
            case L_GLASS: col = rgba(0.09f, 0.115f, 0.13f, 1.0f); mat = cm(kCarGlass, 0.03f); inset = 0.003f; break;
            case L_LENS: col = rgba(0.9f, 0.95f, 1.0f, 1.0f); mat = cm(kCarLens, 0.03f); break;
            case L_TAIL: col = rgba(0.95f, 0.04f, 0.02f, 1.0f); mat = cm(kCarLamp, 0.15f, 0.0f, kLightTail); break;
            case L_REVERSE: col = rgba(1.0f, 0.97f, 0.92f, 1.0f); mat = cm(kCarLamp, 0.15f, 0.0f, kLightReverse); break;
            // (the rivals' side intakes and grilles are matt: no sun glare on a black mesh; the player's car keeps its original value)
            case L_GRILLE: col = rgba(0.035f, 0.035f, 0.04f, ao * 0.7f); mat = cm(kCarGrille, B.id == kCarPlayer ? 0.6f : 0.9f); inset = 0.028f; break;
            case L_TRIM: col = rgba(0.02f, 0.02f, 0.022f, ao); mat = cm(kCarPlastic, 0.22f); break;
            case L_BLACK: col = rgba(0.035f, 0.035f, 0.038f, ao); mat = cm(kCarPlastic, 0.55f); break;
            default: col = rgba(1, 1, 1, ao); mat = cm(kCarPaint, 0.34f, 0.85f); break;
        }
    }

    uint32_t vertex(float x, float v, int label, int side, int variant, float extraInset, const Rgba* forceCol = nullptr, const Mat* forceMat = nullptr,
                    float fieldValue = 1.0f) {
        MeshData& m = (label == L_GLASS || label == L_LENS) && variant == 0 ? glass : opaque;
        std::map<uint64_t, uint32_t>& c = cache[&m == &glass ? 1 : 0];
        uint64_t k = key(x, v, label, side, variant);
        auto it = c.find(k);
        if (it != c.end()) return it->second;
        Vec3 p = B.point(x, v), n = B.normal(x, v);
        Rgba col;
        Mat mat;
        float inset;
        style(label, x, v, p, col, mat, inset);
        if (label == L_GRILLE) inset *= saturate(fieldValue / 0.035f);
        if (forceCol) col = *forceCol;
        if (forceMat) mat = *forceMat;
        p = p - n * (inset + extraInset);
        if (variant == 1) n = -n;   // interior shell looks inwards
        if (side < 0) { p.z = -p.z; n.z = -n.z; }
        uint32_t idx = m.add(p, n, {x, v}, col, mat);
        c[k] = idx;
        return idx;
    }

    void emit(const Poly& poly, int side, int variant, float extraInset, const Rgba* col, const Mat* mat, const Field* grilleField) {
        if (poly.p.size() < 3) return;
        MeshData& m = (poly.label == L_GLASS || poly.label == L_LENS) && variant == 0 ? glass : opaque;
        std::vector<uint32_t> idx;
        for (Vec2 q : poly.p) {
            float fv = 1.0f;
            if (grilleField && poly.label == L_GRILLE) fv = (*grilleField)(q.x, q.y, B.point(q.x, q.y));
            idx.push_back(vertex(q.x, q.y, poly.label, side, variant, extraInset, col, mat, fv));
        }
        bool flip = (side < 0) != (variant == 1);
        for (size_t k = 1; k + 1 < idx.size(); ++k) {
            if (idx[0] == idx[k] || idx[k] == idx[k + 1] || idx[0] == idx[k + 1]) continue;
            if (flip) m.tri(idx[0], idx[k + 1], idx[k]); else m.tri(idx[0], idx[k], idx[k + 1]);
        }
    }
};

void addRibbon(MeshData& m, const Body& B, const std::vector<Vec2>& xv, float width, float lift, Rgba col, Mat mat) {
    for (int side = -1; side <= 1; side += 2) {
        std::vector<Vec3> P, N;
        for (Vec2 q : xv) {
            Vec3 p = B.point(q.x, q.y), n = B.normal(q.x, q.y);
            if (side < 0) { p.z = -p.z; n.z = -n.z; }
            P.push_back(p + n * lift);
            N.push_back(n);
        }
        for (size_t k = 0; k + 1 < P.size(); ++k) {
            Vec3 t = normalize(P[k + 1] - P[k]);
            Vec3 s0 = normalize(cross(N[k], t)) * (width * 0.5f), s1 = normalize(cross(N[k + 1], t)) * (width * 0.5f);
            uint32_t a = m.add(P[k] - s0, N[k], {0, 0}, col, mat), b = m.add(P[k + 1] - s1, N[k + 1], {1, 0}, col, mat);
            uint32_t c = m.add(P[k + 1] + s1, N[k + 1], {1, 1}, col, mat), d = m.add(P[k] + s0, N[k], {0, 1}, col, mat);
            m.quad(a, b, c, d);
            m.quad(a, d, c, b);
        }
    }
}
std::vector<Vec2> lineXV(Vec2 a, Vec2 b, int n) {
    std::vector<Vec2> r;
    for (int i = 0; i <= n; ++i) r.push_back(lerp(a, b, static_cast<float>(i) / static_cast<float>(n)));
    return r;
}

Mat4 frameXY(Vec3 pos, Vec3 x, Vec3 y) {
    Vec3 z = cross(x, y);
    Mat4 m;
    m.setCol(0, Vec4{x, 0});
    m.setCol(1, Vec4{y, 0});
    m.setCol(2, Vec4{z, 0});
    m.setCol(3, Vec4{pos, 1});
    return m;
}

// ------------------------------------------------------------------------------------------
void detailsRival(CarModel& car, MeshData& opaque, const Body& B);
void detailsCoupe(CarModel& car, MeshData& opaque, const Body& B);

void buildBody(CarModel& car, MeshData& opaque, MeshData& glassMesh, const Body& B) {
    const CarShape& S = car.shape;
    BodyBuilder bb(B, S, opaque, glassMesh);

    // ---- station grids
    // The rounded ends are sampled at equal angles of the plan-view super-ellipse, so the stations
    // follow the corner evenly and the last one sits exactly on the tip (zero width).
    std::vector<float> xs;
    const int endSteps = 16;
    for (int i = endSteps; i >= 0; --i) {
        float th = kHalfPi * static_cast<float>(i) / static_cast<float>(endSteps);
        xs.push_back(i == endSteps ? B.tail : B.taperR - (B.taperR - B.tail) * std::pow(std::sin(th), 2.0f / B.expR));
    }
    for (float x = B.taperR + 0.03f; x < B.taperF - 0.015f; x += 0.03f) xs.push_back(x);
    for (int i = 0; i <= endSteps; ++i) {
        float th = kHalfPi * static_cast<float>(i) / static_cast<float>(endSteps);
        xs.push_back(i == endSteps ? B.nose : B.taperF + (B.nose - B.taperF) * std::pow(std::sin(th), 2.0f / B.expF));
    }
    std::vector<float> vs;
    const float sub[] = {0.0f, 0.12f, 0.30f, 0.50f, 0.70f, 0.88f};
    for (int k = 0; k < 8; ++k)
        for (float s : sub) vs.push_back(static_cast<float>(k) + s);
    vs.push_back(8.0f);

    // ---- region fields (positive inside)
    const float wr = S.wheelRadius, ar = S.archRadius;
    const float axF = B.axF, axR = B.axR;
    Field archF = [=](float, float, const Vec3& p) { return std::min(ar - std::sqrt(sqr(p.x - axF) + sqr(p.y - wr)), p.z - S.wellInnerFront); };
    Field archR = [=](float, float, const Vec3& p) { return std::min(ar - std::sqrt(sqr(p.x - axR) + sqr(p.y - wr)), p.z - S.wellInnerRear); };
    const Field &sideGlass = B.sideGlass, &windshield = B.windshield, &rearWindow = B.rearWindow, &headlight = B.headlight, &taillight = B.taillight;
    const Field &reverse = B.reverse, &grille = B.grille, &trim = B.trim, &lowerBlack = B.lowerBlack;

    struct Rule { const Field* f; int label; };
    const Rule rules[] = {{&sideGlass, L_GLASS}, {&windshield, L_GLASS}, {&rearWindow, L_GLASS}, {&headlight, L_LENS}, {&taillight, L_TAIL},
                          {&grille, L_GRILLE}, {&trim, L_TRIM}, {&lowerBlack, L_BLACK}};

    const Rgba interiorCol = rgba(0.06f, 0.06f, 0.065f, 0.55f);
    const Mat interiorMat = cm(kCarInterior, 0.8f);
    const Rgba bucketCol = rgba(0.10f, 0.10f, 0.11f, 0.8f);
    const Mat bucketMat = cm(kCarChrome, 0.25f, 1.0f);

    for (size_t ix = 0; ix + 1 < xs.size(); ++ix)
        for (size_t iv = 0; iv + 1 < vs.size(); ++iv) {
            Poly cell;
            cell.p = {{xs[ix], vs[iv]}, {xs[ix + 1], vs[iv]}, {xs[ix + 1], vs[iv + 1]}, {xs[ix], vs[iv + 1]}};
            std::vector<Poly> work{cell};
            // wheel arches are cut out of everything
            for (int a = 0; a < 2; ++a) {
                std::vector<Poly> next;
                for (const Poly& p : work) {
                    Poly in, out;
                    out.label = p.label;
                    bb.split(p, a == 0 ? archF : archR, in, out, &bb.archPts[a]);
                    if (out.p.size() >= 3) next.push_back(out);
                }
                work.swap(next);
            }
            for (const Rule& r : rules) {
                std::vector<Poly> next;
                for (const Poly& p : work) {
                    if (p.label != L_PAINT) { next.push_back(p); continue; }
                    Poly in, out;
                    in.label = r.label;
                    out.label = L_PAINT;
                    bb.split(p, *r.f, in, out, nullptr);
                    if (in.p.size() >= 3) {
                        if (r.label == L_TAIL) {   // white reversing lamps inside the light band
                            Poly rv, red;
                            rv.label = L_REVERSE;
                            red.label = L_TAIL;
                            bb.split(in, reverse, rv, red, nullptr);
                            if (rv.p.size() >= 3) next.push_back(rv);
                            if (red.p.size() >= 3) next.push_back(red);
                        } else {
                            next.push_back(in);
                        }
                    }
                    if (out.p.size() >= 3) next.push_back(out);
                }
                work.swap(next);
            }
            for (const Poly& p : work)
                for (int side = -1; side <= 1; side += 2) {
                    bb.emit(p, side, 0, 0.0f, nullptr, nullptr, &grille);
                    // interior shell behind the body panels of the cabin (windows stay open)
                    float xc = 0.0f, vc = 0.0f;
                    for (Vec2 q : p.p) { xc += q.x; vc += q.y; }
                    xc /= static_cast<float>(p.p.size());
                    vc /= static_cast<float>(p.p.size());
                    if (xc > B.shellX0 && xc < B.shellX1 && p.label != L_GLASS) bb.emit(p, side, 1, 0.03f, &interiorCol, &interiorMat, nullptr);
                    if (p.label == L_LENS) bb.emit(p, side, 2, 0.05f, &bucketCol, &bucketMat, nullptr);   // lamp housing behind the clear lens
                }
        }

    // ---- wheel houses: liner strip from the arch edge inwards + inner wall
    for (int a = 0; a < 2; ++a) {
        float ax = a == 0 ? B.axF : B.axR, zin = a == 0 ? S.wellInnerFront : S.wellInnerRear;
        struct Pt { float phi; Vec3 p; };
        std::vector<Pt> pts;
        for (Vec2 q : bb.archPts[a]) {
            Vec3 p = B.point(q.x, q.y);
            float r = std::sqrt(sqr(p.x - ax) + sqr(p.y - wr));
            if (std::fabs(r - ar) > 0.004f || p.z < zin + 0.02f) continue;
            pts.push_back({std::atan2(p.y - wr, p.x - ax), p});
        }
        std::sort(pts.begin(), pts.end(), [](const Pt& l, const Pt& r) { return l.phi < r.phi; });
        std::vector<Pt> u;
        for (const Pt& p : pts)
            if (u.empty() || p.phi - u.back().phi > 0.012f) u.push_back(p);
        const Rgba dark = rgba(0.02f, 0.02f, 0.022f, 0.35f);
        const Mat dm = cm(kCarPlastic, 0.85f);
        for (int side = -1; side <= 1; side += 2) {
            float sz = static_cast<float>(side);
            for (size_t k = 0; k + 1 < u.size(); ++k) {
                Vec3 A = u[k].p, Bp = u[k + 1].p;
                Vec3 nA = normalize(Vec3{ax - A.x, wr - A.y, 0}), nB = normalize(Vec3{ax - Bp.x, wr - Bp.y, 0});
                uint32_t i0 = opaque.add({A.x, A.y, A.z * sz}, nA, {0, 0}, withAlpha(dark, 0.6f), dm), i1 = opaque.add({Bp.x, Bp.y, Bp.z * sz}, nB, {1, 0}, withAlpha(dark, 0.6f), dm);
                uint32_t i2 = opaque.add({Bp.x, Bp.y, zin * sz}, nB, {1, 1}, dark, dm), i3 = opaque.add({A.x, A.y, zin * sz}, nA, {0, 1}, dark, dm);
                if (side > 0) opaque.quad(i0, i1, i2, i3); else opaque.quad(i0, i3, i2, i1);
                Vec3 c{ax, wr, zin * sz};
                Vec3 nw{0, 0, sz};
                uint32_t c0 = opaque.add(c, nw, {0, 0}, dark, dm), c1 = opaque.add({A.x, A.y, zin * sz}, nw, {0, 0}, dark, dm), c2 = opaque.add({Bp.x, Bp.y, zin * sz}, nw, {0, 0}, dark, dm);
                if (side > 0) opaque.tri(c0, c1, c2); else opaque.tri(c0, c2, c1);
            }
        }
    }

    if (B.id != kCarPlayer) {
        detailsRival(car, opaque, B);
        return;
    }
    detailsCoupe(car, opaque, B);
}

// Details of the player's "Avocet 45" coupe (unchanged from the time trial).
void detailsCoupe(CarModel& car, MeshData& opaque, const Body& B) {
    // ---- panel gaps (thin dark ribbons following the surface)
    {
        const Rgba gap = rgba(0.012f, 0.012f, 0.014f);
        const Mat gm = cm(kCarFlat, 0.9f);
        const float w = 0.0075f, lift = 0.0007f;
        addRibbon(opaque, B, lineXV({0.80f, 2.3f}, {0.80f, 5.98f}, 26), w, lift, gap, gm);       // door, front edge
        addRibbon(opaque, B, lineXV({0.80f, 2.3f}, {-0.42f, 2.3f}, 30), w, lift, gap, gm);       // door, bottom
        addRibbon(opaque, B, lineXV({-0.42f, 2.3f}, {-0.42f, 5.98f}, 26), w, lift, gap, gm);     // door, rear edge
        addRibbon(opaque, B, lineXV({0.94f, 6.92f}, {2.02f, 6.92f}, 36), w, lift, gap, gm);      // bonnet side
        addRibbon(opaque, B, lineXV({2.02f, 6.92f}, {2.02f, 8.0f}, 14), w, lift, gap, gm);       // bonnet front
        addRibbon(opaque, B, lineXV({0.93f, 6.95f}, {0.93f, 8.0f}, 14), 0.03f, lift, rgba(0.02f, 0.02f, 0.022f), cm(kCarPlastic, 0.5f));   // cowl
        addRibbon(opaque, B, lineXV({-1.79f, 7.0f}, {-1.79f, 8.0f}, 12), w, lift, gap, gm);      // boot lid
        addRibbon(opaque, B, lineXV({-1.79f, 7.0f}, {-2.10f, 7.0f}, 12), w, lift, gap, gm);
        addRibbon(opaque, B, lineXV({1.78f, 2.3f}, {1.78f, 4.4f}, 14), w, lift, gap, gm);        // front bumper joint
        addRibbon(opaque, B, lineXV({-1.84f, 2.3f}, {-1.84f, 4.8f}, 16), w, lift, gap, gm);      // rear bumper joint
        addRibbon(opaque, B, lineXV({-2.13f, 6.3f}, {-2.13f, 8.0f}, 14), 0.026f, 0.006f, rgba(0.02f, 0.02f, 0.022f), cm(kCarCarbon, 0.3f));   // spoiler lip
        addRibbon(opaque, B, lineXV({-1.71f, 7.3f}, {-1.71f, 8.0f}, 8), 0.02f, 0.002f, rgba(0.9f, 0.03f, 0.02f), cm(kCarLamp, 0.2f, 0.0f, kLightBrake));   // third brake light
        addRibbon(opaque, B, lineXV({1.86f, 5.72f}, {2.15f, 5.72f}, 12), 0.012f, -0.012f, rgba(0.92f, 0.96f, 1.0f), cm(kCarLamp, 0.2f, 0.0f, kLightHead));   // daytime running light
    }

    const Rgba paint = kWhite, blackC = rgba(0.03f, 0.03f, 0.033f);
    const Mat paintM = cm(kCarPaint, 0.34f, 0.85f), plasticM = cm(kCarPlastic, 0.5f), chromeM = cm(kCarChrome, 0.12f, 1.0f), carbonM = cm(kCarCarbon, 0.28f);

    for (int side = -1; side <= 1; side += 2) {
        float sz = static_cast<float>(side);
        auto mir = [&](Vec3 p) { return Vec3{p.x, p.y, p.z * sz}; };
        // ---- headlight projectors behind the lens, lamp positions
        {
            Vec3 p = B.point(2.03f, 5.2f), n = B.normal(2.03f, 5.2f);
            car.headlight[side < 0 ? 0 : 1] = mir(p);
            for (float dx : {-0.07f, 0.045f}) {
                Vec3 c = B.point(2.03f + dx, 5.2f) - B.normal(2.03f + dx, 5.2f) * 0.035f;
                Mat4 xf = translation(mir(c));
                addEllipsoid(opaque, xf, {0.026f, 0.026f, 0.026f}, 6, 10, rgba(0.95f, 0.97f, 1.0f), cm(kCarLamp, 0.1f, 0.0f, kLightHead));
            }
            (void)n;
            Vec3 t = B.point(-2.2f, 5.35f);
            car.taillight[side < 0 ? 0 : 1] = mir(t);
        }
        // ---- door mirror on a stalk
        {
            Vec3 base = B.point(0.74f, 6.03f);
            Vec3 head = base + Vec3{0.03f, 0.075f, 0.155f};
            addCylinder(opaque, mir(base - Vec3{0, 0.01f, 0.01f}), mir(head - Vec3{0, 0.02f, 0.05f}), 0.022f, 0.018f, 6, blackC, plasticM, false, false);
            addEllipsoid(opaque, translation(mir(head)), {0.082f, 0.046f, 0.088f}, 8, 12, paint, paintM);
            Vec3 g = head + Vec3{-0.074f, 0.0f, 0.0f};
            Vec3 a = mir(g + Vec3{0, -0.03f, -0.065f}), b = mir(g + Vec3{0, -0.03f, 0.065f}), c = mir(g + Vec3{0, 0.03f, 0.065f}), d = mir(g + Vec3{0, 0.03f, -0.065f});
            if (side > 0) addQuad(opaque, b, a, d, c, rgba(0.75f, 0.8f, 0.85f), cm(kCarMirror, 0.03f, 1.0f));
            else addQuad(opaque, a, b, c, d, rgba(0.75f, 0.8f, 0.85f), cm(kCarMirror, 0.03f, 1.0f));
        }
        // ---- flush door handle
        {
            Vec3 p = B.point(-0.22f, 5.45f), n = B.normal(-0.22f, 5.45f);
            Vec3 ax{1, 0, 0};
            Vec3 pm = mir(p + n * 0.004f), nm = mir(n);
            Vec3 ay = normalize(cross(nm, ax)) * (side > 0 ? 1.0f : 1.0f);
            addBox(opaque, frameXY(pm, ax, ay), {0.085f, 0.012f, 0.006f}, rgba(0.75f, 0.76f, 0.78f), chromeM);
        }
        // ---- exhaust tips
        {
            Vec3 c = mir({-2.17f, 0.335f, 0.40f});
            addCylinder(opaque, c, c + Vec3{-0.12f, 0, 0}, 0.050f, 0.054f, 14, rgba(0.82f, 0.82f, 0.84f), chromeM, false, false);
            addCylinder(opaque, c + Vec3{-0.12f, 0, 0}, c + Vec3{-0.02f, 0, 0}, 0.045f, 0.040f, 14, rgba(0.02f, 0.02f, 0.02f), cm(kCarFlat, 0.9f), false, true);
        }
        // ---- diffuser fins
        for (float z : {0.20f, 0.52f}) {
            Vec3 c = mir({-1.98f, 0.30f, z});
            addBox(opaque, frameXY(c, normalize(Vec3{-1.0f, 0.34f, 0.0f}), {0.34f, 1.0f, 0.0f}), {0.27f, 0.075f, 0.008f}, blackC, carbonM);
        }
    }

    // ---- front splitter following the nose outline, and rear number plate, badge
    {
        std::vector<float> sx;
        for (float x = 1.70f; x < B.nose - 0.01f; x += 0.045f) sx.push_back(x);
        sx.push_back(B.nose + 0.03f);
        auto halfW = [&](float x) { return std::max(0.0f, B.point(std::min(x, B.nose - 0.002f), 2.0f).z * (x > B.nose - 0.002f ? 0.72f : 1.0f) + 0.035f); };
        const float y0 = 0.150f, y1 = 0.172f;
        for (size_t k = 0; k + 1 < sx.size(); ++k) {
            float xa = sx[k], xb = sx[k + 1], wa = halfW(xa), wb = halfW(xb);
            addQuad(opaque, {xa, y1, -wa}, {xa, y1, wa}, {xb, y1, wb}, {xb, y1, -wb}, blackC, carbonM);     // top
            addQuad(opaque, {xa, y0, wa}, {xa, y0, -wa}, {xb, y0, -wb}, {xb, y0, wb}, blackC, carbonM);     // bottom
            addQuad(opaque, {xa, y0, wa}, {xb, y0, wb}, {xb, y1, wb}, {xa, y1, wa}, blackC, carbonM);       // right edge
            addQuad(opaque, {xb, y0, -wb}, {xa, y0, -wa}, {xa, y1, -wa}, {xb, y1, -wb}, blackC, carbonM);   // left edge
        }
        float xe = sx.back(), we = halfW(xe);
        addQuad(opaque, {xe, y0, we}, {xe, y0, -we}, {xe, y1, -we}, {xe, y1, we}, blackC, carbonM);
        // rear plate "HR 26 AVC"
        Vec3 pc = B.point(B.tail + 0.004f, 3.2f);
        pc.z = 0.0f;
        pc.y = 0.565f;
        Vec3 n{-1, 0, 0}, up{0, 1, 0};
        Vec3 ax = cross(up, n);
        addBox(opaque, frameXY(pc + n * 0.004f, ax, up), {0.235f, 0.058f, 0.006f}, rgba(0.93f, 0.93f, 0.90f), cm(kCarFlat, 0.5f));
        addStrokeText(opaque, "HR 26 AVC", pc + n * 0.0115f, ax, up, 0.062f, 0.17f, rgba(0.03f, 0.03f, 0.04f), cm(kCarFlat, 0.5f));
        Vec3 bc = B.point(B.tail + 0.01f, 5.3f);
        bc.z = 0.0f;
        bc.y = 0.70f;
        addStrokeText(opaque, "AVOCET", {B.point(-2.243f, 4.6f).x - 0.004f, 0.705f, 0.0f}, ax, up, 0.038f, 0.2f, rgba(0.85f, 0.86f, 0.88f), chromeM);
        (void)bc;
        // front plate holder
        Vec3 fp{B.nose + 0.002f, 0.365f, 0.0f};
        Vec3 nf{1, 0, 0};
        Vec3 axf = cross(up, nf);
        addBox(opaque, frameXY(fp + nf * 0.0f, axf, up), {0.20f, 0.05f, 0.006f}, rgba(0.93f, 0.93f, 0.90f), cm(kCarFlat, 0.5f));
        addStrokeText(opaque, "HR 26 AVC", fp + nf * 0.0075f, axf, up, 0.052f, 0.17f, rgba(0.03f, 0.03f, 0.04f), cm(kCarFlat, 0.5f));
    }

    // ---- interior: bulkheads, dashboard, console, seats, parcel shelf
    {
        const Rgba dark = rgba(0.045f, 0.045f, 0.05f, 0.6f), tan = rgba(0.52f, 0.33f, 0.20f, 0.85f), tanDark = rgba(0.40f, 0.25f, 0.15f, 0.7f);
        const Mat im = cm(kCarInterior, 0.75f), leather = cm(kCarInterior, 0.5f);
        addQuad(opaque, {0.96f, 0.2f, -0.82f}, {0.96f, 0.2f, 0.82f}, {0.96f, 0.95f, 0.82f}, {0.96f, 0.95f, -0.82f}, dark, im);       // firewall (faces the cabin)
        addQuad(opaque, {-1.76f, 0.2f, 0.82f}, {-1.76f, 0.2f, -0.82f}, {-1.76f, 1.0f, -0.82f}, {-1.76f, 1.0f, 0.82f}, dark, im);   // rear bulkhead
        addQuad(opaque, {-1.76f, 0.955f, -0.72f}, {-1.05f, 0.90f, -0.74f}, {-1.05f, 0.90f, 0.74f}, {-1.76f, 0.955f, 0.72f}, dark, im);   // parcel shelf
        addQuad(opaque, {0.96f, 0.245f, 0.80f}, {0.96f, 0.245f, -0.80f}, {-1.76f, 0.245f, -0.80f}, {-1.76f, 0.245f, 0.80f}, dark, im);   // floor carpet
        // dashboard with instrument cowl and centre screen
        addBox(opaque, translation({0.66f, 0.80f, 0.0f}), {0.19f, 0.085f, 0.78f}, dark, im);
        addBox(opaque, translation({0.74f, 0.90f, 0.0f}), {0.14f, 0.03f, 0.74f}, rgba(0.07f, 0.07f, 0.075f, 0.8f), im);
        addBox(opaque, translation({0.55f, 0.905f, -0.36f}), {0.07f, 0.045f, 0.17f}, dark, im);
        addQuad(opaque, {0.465f, 0.74f, 0.11f}, {0.465f, 0.74f, -0.11f}, {0.485f, 0.88f, -0.11f}, {0.485f, 0.88f, 0.11f}, rgba(0.25f, 0.55f, 0.8f), cm(kCarLamp, 0.2f, 0.0f, kLightHead));
        addBox(opaque, translation({0.10f, 0.37f, 0.0f}), {0.55f, 0.11f, 0.095f}, dark, im);   // centre tunnel
        for (float z : {-0.37f, 0.37f}) {
            addBox(opaque, translation({-0.08f, 0.365f, z}), {0.26f, 0.075f, 0.235f}, tan, leather);
            addBox(opaque, frameXY({-0.43f, 0.74f, z}, normalize(Vec3{1.0f, 0.0f, 0.0f} + Vec3{0.0f, -0.3f, 0.0f}), normalize(Vec3{0.3f, 1.0f, 0.0f})), {0.065f, 0.37f, 0.225f}, tan, leather);
            addBox(opaque, translation({-0.545f, 1.115f, z}), {0.05f, 0.085f, 0.115f}, tanDark, leather);
            addBox(opaque, translation({-0.08f, 0.41f, z + 0.245f}), {0.24f, 0.06f, 0.035f}, tanDark, leather);
            addBox(opaque, translation({-0.08f, 0.41f, z - 0.245f}), {0.24f, 0.06f, 0.035f}, tanDark, leather);
        }
        // shark-fin antenna
        addBox(opaque, frameXY({-0.95f, 1.245f, 0.0f}, normalize(Vec3{1.0f, 0.22f, 0.0f}), normalize(Vec3{-0.22f, 1.0f, 0.0f})), {0.075f, 0.022f, 0.016f}, blackC, plasticM);
    }
}

void buildWheelRival(MeshData& m, const CarShape& S, int style, float w);

// ------------------------------------------------------------------------------------------
void buildWheel(MeshData& m, const CarShape& S, int style, float w) {
    const Mat4 toZ = rotationAxis({1, 0, 0}, kHalfPi);   // lathe axis (+Y) -> wheel axle (+Z, outer face)
    const float hw = w * 0.5f, R = S.wheelRadius;
    if (style != 0) { buildWheelRival(m, S, style, w); return; }
    {   // tyre: side walls, shoulders, tread with three circumferential grooves
        std::vector<Vec2> p = {{0.243f, -hw + 0.012f}, {0.275f, -hw + 0.002f}, {0.305f, -hw}, {R - 0.010f, -hw + 0.014f}, {R, -hw + 0.040f}};
        for (float g : {-0.06f, 0.0f, 0.06f}) {
            p.push_back({R, g - 0.013f});
            p.push_back({R - 0.008f, g - 0.008f});
            p.push_back({R - 0.008f, g + 0.008f});
            p.push_back({R, g + 0.013f});
        }
        p.push_back({R, hw - 0.040f});
        p.push_back({R - 0.010f, hw - 0.014f});
        p.push_back({0.305f, hw});
        p.push_back({0.275f, hw - 0.002f});
        p.push_back({0.243f, hw - 0.012f});
        std::vector<uint8_t> sharp(p.size(), 0);
        for (size_t k = 5; k < 17; ++k) sharp[k] = 1;
        std::vector<Rgba> cols(p.size(), rgba(0.035f, 0.035f, 0.038f));
        for (size_t k = 5; k < 17; k += 4) { cols[k + 1] = cols[k + 2] = rgba(0.02f, 0.02f, 0.02f, 0.5f); }
        addLathe(m, toZ, p, 56, rgba(0.035f, 0.035f, 0.038f), cm(kCarRubber, 0.85f), &sharp, false, &cols);
    }
    const Rgba alu = rgba(0.80f, 0.81f, 0.83f), aluDark = rgba(0.12f, 0.12f, 0.13f);
    const Mat aluM = cm(kCarAluminium, 0.22f, 1.0f), darkM = cm(kCarAluminium, 0.45f, 1.0f);
    {   // rim lip and barrel (the visible inside of the barrel faces the axle)
        std::vector<Vec2> p = {{0.262f, 0.121f}, {0.247f, 0.128f}, {0.231f, 0.118f}, {0.224f, 0.07f}, {0.220f, -0.10f}, {0.205f, -0.125f}};
        std::vector<uint8_t> sharp = {0, 1, 0, 0, 0, 0};
        std::vector<Rgba> cols = {alu, alu, alu, aluDark, withAlpha(aluDark, 0.5f), withAlpha(aluDark, 0.4f)};
        addLathe(m, toZ, p, 48, alu, aluM, &sharp, false, &cols);
        std::vector<Vec2> lip = {{0.243f, 0.118f}, {0.262f, 0.121f}};   // small outer flange towards the tyre
        addLathe(m, toZ, lip, 48, alu, aluM);
    }
    {   // five twin spokes on a dished face, hub, bolts
        for (int k = 0; k < 5; ++k)
            for (int tw = -1; tw <= 1; tw += 2) {
                float a0 = kTwoPi * static_cast<float>(k) / 5.0f + static_cast<float>(tw) * 0.05f;
                float a1 = kTwoPi * static_cast<float>(k) / 5.0f + static_cast<float>(tw) * 0.20f;
                Vec3 p0{std::cos(a0) * 0.050f, std::sin(a0) * 0.050f, 0.058f}, p1{std::cos(a1) * 0.228f, std::sin(a1) * 0.228f, 0.100f};
                Vec3 ax = normalize(p1 - p0);
                Vec3 tang = normalize(cross(Vec3{0, 0, 1}, ax));
                Vec3 ay = normalize(cross(tang, ax)) * -1.0f;   // faces outwards (+Z side)
                if (ay.z < 0.0f) ay = -ay;
                addBox(m, frameXY((p0 + p1) * 0.5f, ax, ay), {length(p1 - p0) * 0.5f, 0.013f, 0.0125f}, alu, aluM);
            }
        addCylinder(m, {0, 0, 0.02f}, {0, 0, 0.066f}, 0.066f, 0.060f, 20, alu, aluM, false, true);
        addCylinder(m, {0, 0, 0.066f}, {0, 0, 0.071f}, 0.030f, 0.027f, 16, aluDark, darkM, false, true);
        for (int k = 0; k < 5; ++k) {
            float a = kTwoPi * (static_cast<float>(k) + 0.5f) / 5.0f;
            Vec3 c{std::cos(a) * 0.045f, std::sin(a) * 0.045f, 0.066f};
            addCylinder(m, c, c + Vec3{0, 0, 0.010f}, 0.0085f, 0.0085f, 6, rgba(0.25f, 0.25f, 0.27f), darkM, false, true);
        }
    }
    {   // brake disc with its hat
        std::vector<Vec2> p = {{0.190f, -0.012f}, {0.190f, 0.012f}, {0.088f, 0.012f}, {0.088f, 0.030f}, {0.0f, 0.030f}};
        std::vector<uint8_t> sharp(p.size(), 1);
        std::vector<Rgba> cols = {rgba(0.42f, 0.42f, 0.44f), rgba(0.55f, 0.55f, 0.57f), rgba(0.50f, 0.50f, 0.52f), rgba(0.10f, 0.10f, 0.11f), rgba(0.10f, 0.10f, 0.11f)};
        addLathe(m, toZ, p, 40, rgba(0.5f, 0.5f, 0.52f), cm(kCarDisc, 0.38f, 1.0f), &sharp, false, &cols);
    }
}

void buildCaliper(MeshData& m, Rgba colour) {
    // modelled around angle 0 (the +X axis of the wheel frame); the renderer rotates it into place
    std::vector<Vec2> prof = {{0.125f, 0.016f}, {0.192f, 0.016f}, {0.192f, -0.030f}, {0.208f, -0.030f}, {0.208f, 0.052f}, {0.125f, 0.052f}};
    std::vector<SweepFrame> path;
    for (int k = -3; k <= 3; ++k) {
        float a = static_cast<float>(k) * 0.16f;
        path.push_back({{0, 0, 0}, {std::cos(a), std::sin(a), 0}, {0, 0, 1}, a, 1.0f});
    }
    addSweep(m, path, prof, true, colour, cm(kCarCaliper, 0.3f), true, true);
    addCylinder(m, {0, 0, -0.15f}, {0, 0, -0.02f}, 0.105f, 0.105f, 14, rgba(0.03f, 0.03f, 0.033f, 0.5f), cm(kCarPlastic, 0.8f), true, true);   // upright / hub carrier
}

void buildSteering(CarModel& car, MeshData& m, float dx, float dy) {
    Vec3 axis = normalize(Vec3{-0.90f, 0.43f, 0.0f});   // from the wheel towards the driver
    Vec3 centre{0.39f + dx, 0.905f + dy, -0.37f};
    car.steeringPivot = centre;
    car.steeringAxis = axis;
    Mat4 xf = frameXY(centre, {0, 0, 1}, axis);
    std::vector<Vec2> ring;
    for (int i = 0; i <= 10; ++i) {
        float a = kTwoPi * static_cast<float>(i) / 10.0f;
        ring.push_back({0.178f + 0.016f * std::cos(a), 0.016f * std::sin(a)});
    }
    const Rgba dark = rgba(0.035f, 0.035f, 0.04f, 0.8f);
    const Mat im = cm(kCarInterior, 0.6f);
    addLathe(m, xf, ring, 28, dark, im);
    for (float a : {0.0f, kPi, kHalfPi * 3.0f}) {
        Vec3 d{std::cos(a), 0.0f, std::sin(a)};
        addBox(m, xf * frameXY(d * 0.095f - Vec3{0, 0.012f, 0}, d, {0, 1, 0}), {0.085f, 0.008f, 0.016f}, dark, im);
    }
    addCylinder(m, transformPoint(xf, {0, -0.05f, 0}), transformPoint(xf, {0, 0.0f, 0}), 0.045f, 0.05f, 14, dark, im, false, true);
    addCylinder(m, transformPoint(xf, {0, -0.30f, 0}), transformPoint(xf, {0, -0.05f, 0}), 0.022f, 0.022f, 8, dark, im, false, false);
}


// ==========================================================================================
// The four designs. Each one has its own profile curves, glazing, lamp signature and details;
// none is a scaled or recoloured copy of another.
// ==========================================================================================
Body makeCoupe() {   // player: "Avocet 45" front-engine coupe (identical to the time-trial car)
    Body b;
    b.id = kCarPlayer;
    b.yFloor = {{-2.25f, 0.43f}, {-2.10f, 0.37f}, {-1.80f, 0.25f}, {-1.45f, 0.18f}, {-0.8f, 0.165f}, {0.9f, 0.16f}, {1.7f, 0.17f}, {2.05f, 0.21f}, {2.225f, 0.30f}};
    b.yLow = {{-2.25f, 0.56f}, {-2.0f, 0.50f}, {-1.6f, 0.40f}, {-0.9f, 0.345f}, {0.9f, 0.34f}, {1.7f, 0.36f}, {2.05f, 0.385f}, {2.225f, 0.40f}};
    b.yWide = {{-2.25f, 0.70f}, {-2.0f, 0.68f}, {-1.325f, 0.66f}, {-0.6f, 0.61f}, {0.4f, 0.60f}, {1.325f, 0.62f}, {1.8f, 0.58f}, {2.05f, 0.52f}, {2.225f, 0.46f}};
    b.yBelt = {{-2.25f, 0.895f}, {-2.10f, 0.915f}, {-1.80f, 0.932f}, {-1.325f, 0.94f}, {-0.8f, 0.918f}, {-0.2f, 0.896f}, {0.4f, 0.884f}, {0.9f, 0.862f}, {1.325f, 0.802f}, {1.75f, 0.716f}, {2.05f, 0.622f}, {2.225f, 0.505f}};
    b.yRail = {{-2.25f, 0.915f}, {-2.10f, 0.945f}, {-1.80f, 0.957f}, {-1.40f, 1.065f}, {-0.90f, 1.205f}, {-0.40f, 1.268f}, {0.0f, 1.238f}, {0.40f, 1.122f}, {0.9f, 0.878f}, {1.325f, 0.816f}, {1.75f, 0.728f}, {2.05f, 0.632f}, {2.225f, 0.512f}};
    b.yTop = {{-2.25f, 0.925f}, {-2.10f, 0.968f}, {-1.80f, 0.968f}, {-1.40f, 1.088f}, {-0.90f, 1.228f}, {-0.40f, 1.296f}, {0.0f, 1.272f}, {0.40f, 1.152f}, {0.9f, 0.918f}, {1.325f, 0.846f}, {1.75f, 0.756f}, {2.05f, 0.656f}, {2.225f, 0.522f}};
    b.zSill = {{-2.25f, 0.84f}, {-1.325f, 0.875f}, {0.0f, 0.87f}, {1.325f, 0.86f}, {2.225f, 0.82f}};
    b.zLow = {{-2.25f, 0.90f}, {-1.325f, 0.935f}, {-0.3f, 0.905f}, {0.5f, 0.90f}, {1.325f, 0.925f}, {2.225f, 0.88f}};
    b.zWide = {{-2.25f, 0.925f}, {-1.325f, 0.955f}, {-0.3f, 0.918f}, {0.5f, 0.915f}, {1.325f, 0.945f}, {2.225f, 0.90f}};
    b.zBelt = {{-2.25f, 0.80f}, {-1.80f, 0.80f}, {-1.325f, 0.84f}, {-0.8f, 0.86f}, {0.0f, 0.862f}, {0.6f, 0.855f}, {0.9f, 0.83f}, {1.325f, 0.80f}, {1.75f, 0.76f}, {2.225f, 0.70f}};
    b.zRail = {{-2.25f, 0.70f}, {-1.80f, 0.725f}, {-1.40f, 0.685f}, {-0.90f, 0.625f}, {-0.40f, 0.598f}, {0.0f, 0.602f}, {0.40f, 0.655f}, {0.9f, 0.79f}, {1.325f, 0.70f}, {1.75f, 0.63f}, {2.225f, 0.55f}};
    b.sideGlass = [](float x, float v, const Vec3&) {
        float xc = lerpf(-1.30f, -0.95f, saturate((v - 6.13f) / 0.74f));
        float f = std::min(std::min((v - 6.13f) * 0.45f, (6.87f - v) * 0.45f), std::min(0.80f - x, x - xc));
        return std::min(f, std::fabs(x + 0.365f) - 0.03f);   // B pillar
    };
    b.windshield = [](float x, float v, const Vec3&) { return std::min((v - 7.16f) * 0.6f, std::min(x - 0.07f, 0.86f - x)); };
    b.rearWindow = [](float x, float v, const Vec3&) { return std::min((v - 7.16f) * 0.6f, std::min(x + 1.70f, -0.98f - x)); };
    b.headlight = [](float x, float v, const Vec3& p) { return std::min(std::min((v - 4.55f) * 0.08f, (5.85f - v) * 0.08f), std::min(x - 1.83f, p.z - 0.34f)); };
    b.taillight = [](float x, float v, const Vec3&) { return std::min(std::min((v - 4.9f) * 0.1f, (5.8f - v) * 0.1f), -1.92f - x); };
    b.reverse = [](float, float, const Vec3& p) { return std::min(p.z - 0.16f, 0.30f - p.z); };
    b.grille = [](float x, float, const Vec3& p) {
        float centre = std::min(std::min(p.y - 0.30f, 0.445f - p.y), std::min(0.50f - p.z, x - 1.9f));
        float side = std::min(std::min(p.y - 0.25f, 0.43f - p.y), std::min(std::min(p.z - 0.58f, 0.80f - p.z), x - 1.85f));
        return std::max(centre, side);
    };
    b.trim = [](float x, float v, const Vec3&) { return std::min(std::min(v - 6.02f, 6.98f - v) * 0.45f, std::min(0.84f - x, x + 1.34f)); };
    b.lowerBlack = [](float, float v, const Vec3&) { return 2.2f - v; };
    return b;
}

Body makeMidEngine() {   // blue: low, wide mid-engine sports car - short nose, cab forward, long flat rear deck
    Body b;
    b.id = kCarBlue;
    b.tail = -2.22f; b.nose = 2.18f; b.axF = 1.30f; b.axR = -1.30f;
    b.taperF = 1.74f; b.taperR = -1.86f; b.expF = 2.2f; b.expR = 3.4f;
    b.cabR0 = -1.25f; b.cabR1 = -0.95f; b.cabF0 = 0.92f; b.cabF1 = 1.10f;
    b.shellX0 = -0.66f; b.shellX1 = 1.00f;
    b.yFloor = {{-2.22f, 0.40f}, {-2.05f, 0.33f}, {-1.75f, 0.22f}, {-1.40f, 0.15f}, {-0.8f, 0.135f}, {0.9f, 0.13f}, {1.7f, 0.14f}, {2.0f, 0.17f}, {2.18f, 0.24f}};
    b.yLow = {{-2.22f, 0.52f}, {-1.95f, 0.46f}, {-1.55f, 0.36f}, {-0.9f, 0.31f}, {0.9f, 0.30f}, {1.7f, 0.31f}, {2.0f, 0.33f}, {2.18f, 0.34f}};
    b.yWide = {{-2.22f, 0.66f}, {-1.95f, 0.66f}, {-1.30f, 0.64f}, {-0.6f, 0.56f}, {0.4f, 0.53f}, {1.30f, 0.56f}, {1.75f, 0.50f}, {2.0f, 0.44f}, {2.18f, 0.39f}};
    b.yBelt = {{-2.22f, 0.83f}, {-2.05f, 0.855f}, {-1.70f, 0.875f}, {-1.30f, 0.885f}, {-0.8f, 0.865f}, {-0.2f, 0.83f}, {0.4f, 0.80f}, {0.9f, 0.755f}, {1.30f, 0.68f}, {1.70f, 0.585f}, {2.0f, 0.50f}, {2.18f, 0.42f}};
    b.yRail = {{-2.22f, 0.85f}, {-2.05f, 0.875f}, {-1.70f, 0.895f}, {-1.30f, 0.925f}, {-0.95f, 1.02f}, {-0.50f, 1.125f}, {-0.05f, 1.165f}, {0.30f, 1.12f}, {0.65f, 0.95f}, {0.95f, 0.785f}, {1.30f, 0.69f}, {1.70f, 0.595f}, {2.0f, 0.508f}, {2.18f, 0.425f}};
    b.yTop = {{-2.22f, 0.86f}, {-2.05f, 0.89f}, {-1.70f, 0.912f}, {-1.30f, 0.945f}, {-0.95f, 1.045f}, {-0.50f, 1.152f}, {-0.05f, 1.19f}, {0.30f, 1.148f}, {0.65f, 0.985f}, {0.95f, 0.82f}, {1.30f, 0.715f}, {1.70f, 0.615f}, {2.0f, 0.525f}, {2.18f, 0.435f}};
    b.zSill = {{-2.22f, 0.86f}, {-1.30f, 0.90f}, {0.0f, 0.885f}, {1.30f, 0.885f}, {2.18f, 0.84f}};
    b.zLow = {{-2.22f, 0.925f}, {-1.30f, 0.965f}, {-0.3f, 0.925f}, {0.5f, 0.92f}, {1.30f, 0.955f}, {2.18f, 0.90f}};
    b.zWide = {{-2.22f, 0.945f}, {-1.30f, 0.98f}, {-0.3f, 0.935f}, {0.5f, 0.932f}, {1.30f, 0.975f}, {2.18f, 0.915f}};
    b.zBelt = {{-2.22f, 0.82f}, {-1.75f, 0.84f}, {-1.30f, 0.875f}, {-0.8f, 0.86f}, {0.0f, 0.85f}, {0.6f, 0.835f}, {0.95f, 0.815f}, {1.30f, 0.80f}, {1.75f, 0.75f}, {2.18f, 0.68f}};
    b.zRail = {{-2.22f, 0.72f}, {-1.75f, 0.74f}, {-1.30f, 0.70f}, {-0.95f, 0.63f}, {-0.50f, 0.575f}, {-0.05f, 0.565f}, {0.30f, 0.60f}, {0.65f, 0.70f}, {0.95f, 0.765f}, {1.30f, 0.69f}, {1.75f, 0.615f}, {2.18f, 0.53f}};
    b.sideGlass = [](float x, float v, const Vec3&) {
        float xc = lerpf(-0.80f, -0.52f, saturate((v - 6.13f) / 0.74f));
        return std::min(std::min((v - 6.13f) * 0.45f, (6.87f - v) * 0.45f), std::min(0.86f - x, x - xc));
    };
    b.windshield = [](float x, float v, const Vec3&) { return std::min((v - 7.16f) * 0.6f, std::min(x - 0.20f, 0.92f - x)); };
    b.rearWindow = [](float x, float v, const Vec3&) { return std::min((v - 7.22f) * 0.6f, std::min(x + 1.20f, -0.50f - x)); };   // glass engine cover
    b.headlight = [](float x, float v, const Vec3& p) { return std::min(std::min((v - 5.0f) * 0.08f, (5.82f - v) * 0.08f), std::min(x - 1.66f, p.z - 0.40f)); };
    b.taillight = [](float x, float v, const Vec3&) { return std::min(std::min((v - 5.34f) * 0.1f, (5.80f - v) * 0.1f), -1.93f - x); };   // slim horizontal band
    b.reverse = [](float, float, const Vec3& p) { return std::min(p.z - 0.10f, 0.20f - p.z); };
    b.grille = [](float x, float v, const Vec3& p) {
        float centre = std::min(std::min(p.y - 0.25f, 0.385f - p.y), std::min(0.46f - p.z, x - 1.86f));
        float side = std::min(std::min(p.y - 0.21f, 0.40f - p.y), std::min(std::min(p.z - 0.56f, 0.84f - p.z), x - 1.76f));
        float intake = std::min(std::min((x + 0.86f) * 0.6f, (-0.40f - x) * 0.6f), std::min((v - 3.75f) * 0.12f, (5.25f - v) * 0.12f));   // side intake ahead of the rear wheel
        return std::max(std::max(centre, side), intake);
    };
    b.trim = [](float x, float v, const Vec3&) { return std::min(std::min(v - 6.02f, 6.98f - v) * 0.45f, std::min(0.90f - x, x + 0.86f)); };
    b.lowerBlack = [](float x, float v, const Vec3&) { return std::max(2.2f - v, std::min(3.55f - v, -1.84f - x)); };   // dark sills and rear diffuser
    return b;
}

Body makeFastback() {   // green: long-bonnet fastback grand tourer - cabin set back, roof tapering into the tail
    Body b;
    b.id = kCarGreen;
    b.tail = -2.37f; b.nose = 2.33f; b.axF = 1.40f; b.axR = -1.40f;
    b.taperF = 1.92f; b.taperR = -1.98f; b.expF = 2.6f; b.expR = 2.6f;
    b.cabR0 = -2.25f; b.cabR1 = -1.95f; b.cabF0 = 0.56f; b.cabF1 = 0.76f;
    b.shellX0 = -1.62f; b.shellX1 = 0.64f;
    b.yFloor = {{-2.37f, 0.44f}, {-2.20f, 0.38f}, {-1.90f, 0.26f}, {-1.50f, 0.19f}, {-0.8f, 0.17f}, {0.9f, 0.165f}, {1.8f, 0.175f}, {2.15f, 0.21f}, {2.33f, 0.30f}};
    b.yLow = {{-2.37f, 0.57f}, {-2.1f, 0.51f}, {-1.7f, 0.41f}, {-0.9f, 0.355f}, {0.9f, 0.35f}, {1.8f, 0.37f}, {2.15f, 0.395f}, {2.33f, 0.41f}};
    b.yWide = {{-2.37f, 0.72f}, {-2.1f, 0.70f}, {-1.40f, 0.68f}, {-0.6f, 0.63f}, {0.4f, 0.62f}, {1.40f, 0.64f}, {1.9f, 0.61f}, {2.15f, 0.55f}, {2.33f, 0.49f}};
    // The roof peaks behind the driver and runs down in one line to a tall, cut-off tail; the front
    // wings stand a little above the long bonnet (yRail > yTop over the front axle).
    b.yBelt = {{-2.37f, 0.93f}, {-2.20f, 0.95f}, {-1.90f, 0.96f}, {-1.40f, 0.955f}, {-0.8f, 0.935f}, {-0.2f, 0.915f}, {0.4f, 0.905f}, {0.9f, 0.895f}, {1.40f, 0.875f}, {1.85f, 0.81f}, {2.15f, 0.70f}, {2.33f, 0.56f}};
    b.yRail = {{-2.37f, 0.975f}, {-2.20f, 1.01f}, {-1.90f, 1.065f}, {-1.50f, 1.15f}, {-1.00f, 1.258f}, {-0.62f, 1.292f}, {-0.10f, 1.235f}, {0.25f, 1.13f}, {0.62f, 0.925f}, {0.9f, 0.928f}, {1.40f, 0.935f}, {1.85f, 0.872f}, {2.15f, 0.742f}, {2.33f, 0.568f}};
    b.yTop = {{-2.37f, 0.985f}, {-2.20f, 1.03f}, {-1.90f, 1.09f}, {-1.50f, 1.175f}, {-1.00f, 1.283f}, {-0.62f, 1.32f}, {-0.10f, 1.265f}, {0.25f, 1.16f}, {0.62f, 0.955f}, {0.9f, 0.925f}, {1.40f, 0.905f}, {1.85f, 0.838f}, {2.15f, 0.730f}, {2.33f, 0.578f}};
    b.zSill = {{-2.37f, 0.84f}, {-1.40f, 0.88f}, {0.0f, 0.875f}, {1.40f, 0.865f}, {2.33f, 0.82f}};
    b.zLow = {{-2.37f, 0.90f}, {-1.40f, 0.94f}, {-0.3f, 0.91f}, {0.5f, 0.905f}, {1.40f, 0.93f}, {2.33f, 0.88f}};
    b.zWide = {{-2.37f, 0.92f}, {-1.40f, 0.96f}, {-0.3f, 0.925f}, {0.5f, 0.92f}, {1.40f, 0.95f}, {2.33f, 0.90f}};
    b.zBelt = {{-2.37f, 0.78f}, {-1.90f, 0.80f}, {-1.40f, 0.845f}, {-0.8f, 0.86f}, {0.0f, 0.86f}, {0.6f, 0.85f}, {0.9f, 0.835f}, {1.40f, 0.80f}, {1.85f, 0.76f}, {2.33f, 0.70f}};
    b.zRail = {{-2.37f, 0.62f}, {-1.90f, 0.60f}, {-1.50f, 0.57f}, {-1.00f, 0.575f}, {-0.50f, 0.595f}, {-0.10f, 0.61f}, {0.25f, 0.66f}, {0.62f, 0.78f}, {0.9f, 0.74f}, {1.40f, 0.70f}, {1.85f, 0.635f}, {2.33f, 0.55f}};
    b.sideGlass = [](float x, float v, const Vec3&) {
        float xc = lerpf(-1.62f, -1.12f, saturate((v - 6.13f) / 0.74f));
        float f = std::min(std::min((v - 6.13f) * 0.45f, (6.87f - v) * 0.45f), std::min(0.50f - x, x - xc));
        return std::min(f, std::fabs(x + 0.62f) - 0.03f);   // B pillar
    };
    b.windshield = [](float x, float v, const Vec3&) { return std::min((v - 7.16f) * 0.6f, std::min(x + 0.08f, 0.58f - x)); };
    b.rearWindow = [](float x, float v, const Vec3&) { return std::min((v - 7.2f) * 0.6f, std::min(x + 1.86f, -0.92f - x)); };   // long fastback glass
    // paired round lamps: two circles each side, front and rear
    b.headlight = [](float x, float, const Vec3& p) {
        float outer = 0.092f - std::sqrt(sqr(p.y - 0.665f) + sqr(p.z - 0.705f)), inner = 0.074f - std::sqrt(sqr(p.y - 0.640f) + sqr(p.z - 0.500f));
        return std::min(std::max(outer, inner), x - 1.95f);
    };
    b.taillight = [](float x, float, const Vec3& p) {
        float outer = 0.080f - std::sqrt(sqr(p.y - 0.800f) + sqr(p.z - 0.665f)), inner = 0.068f - std::sqrt(sqr(p.y - 0.800f) + sqr(p.z - 0.480f));
        return std::min(std::max(outer, inner), -2.02f - x);
    };
    b.reverse = [](float, float, const Vec3& p) { return 0.032f - std::sqrt(sqr(p.y - 0.800f) + sqr(p.z - 0.480f)); };
    b.grille = [](float x, float, const Vec3& p) {
        float mouth = std::min(0.105f - std::sqrt(sqr((p.y - 0.455f) * 1.0f) + sqr(std::max(std::fabs(p.z) - 0.30f, 0.0f))), x - 2.02f);   // wide oval mouth
        float low = std::min(std::min(p.y - 0.255f, 0.325f - p.y), std::min(0.62f - p.z, x - 2.0f));
        return std::max(mouth, low);
    };
    b.trim = [](float x, float v, const Vec3&) { return std::min(std::min(v - 6.02f, 6.98f - v) * 0.45f, std::min(0.54f - x, x + 1.66f)); };
    b.lowerBlack = [](float, float v, const Vec3&) { return 2.2f - v; };
    return b;
}

Body makeHatch() {   // yellow: compact, upright hot hatch - short bonnet, long flat roof, steep tailgate
    Body b;
    b.id = kCarYellow;
    b.tail = -1.99f; b.nose = 2.07f; b.axF = 1.28f; b.axR = -1.28f;
    b.taperF = 1.66f; b.taperR = -1.76f; b.expF = 2.6f; b.expR = 4.2f;
    b.cabR0 = -2.10f; b.cabR1 = -1.95f; b.cabF0 = 0.80f; b.cabF1 = 0.98f;
    b.shellX0 = -1.84f; b.shellX1 = 0.90f;
    b.yFloor = {{-1.99f, 0.36f}, {-1.85f, 0.30f}, {-1.60f, 0.22f}, {-1.30f, 0.19f}, {-0.8f, 0.18f}, {0.9f, 0.175f}, {1.6f, 0.185f}, {1.9f, 0.22f}, {2.07f, 0.30f}};
    b.yLow = {{-1.99f, 0.50f}, {-1.8f, 0.46f}, {-1.5f, 0.40f}, {-0.9f, 0.37f}, {0.9f, 0.365f}, {1.6f, 0.38f}, {1.9f, 0.40f}, {2.07f, 0.42f}};
    b.yWide = {{-1.99f, 0.74f}, {-1.8f, 0.73f}, {-1.28f, 0.70f}, {-0.6f, 0.66f}, {0.4f, 0.65f}, {1.28f, 0.67f}, {1.7f, 0.64f}, {1.9f, 0.59f}, {2.07f, 0.53f}};
    b.yBelt = {{-1.99f, 0.99f}, {-1.85f, 1.005f}, {-1.60f, 1.01f}, {-1.28f, 1.005f}, {-0.8f, 0.99f}, {-0.2f, 0.975f}, {0.4f, 0.96f}, {0.85f, 0.945f}, {1.28f, 0.90f}, {1.65f, 0.83f}, {1.9f, 0.74f}, {2.07f, 0.61f}};
    b.yRail = {{-1.99f, 1.00f}, {-1.92f, 1.10f}, {-1.80f, 1.29f}, {-1.66f, 1.385f}, {-1.10f, 1.405f}, {-0.40f, 1.41f}, {0.10f, 1.385f}, {0.45f, 1.26f}, {0.85f, 0.97f}, {1.28f, 0.918f}, {1.65f, 0.845f}, {1.9f, 0.752f}, {2.07f, 0.618f}};
    b.yTop = {{-1.99f, 1.01f}, {-1.92f, 1.12f}, {-1.80f, 1.32f}, {-1.66f, 1.42f}, {-1.10f, 1.44f}, {-0.40f, 1.44f}, {0.10f, 1.415f}, {0.45f, 1.29f}, {0.85f, 1.005f}, {1.28f, 0.945f}, {1.65f, 0.87f}, {1.9f, 0.775f}, {2.07f, 0.628f}};
    b.zSill = {{-1.99f, 0.80f}, {-1.28f, 0.83f}, {0.0f, 0.825f}, {1.28f, 0.815f}, {2.07f, 0.78f}};
    b.zLow = {{-1.99f, 0.86f}, {-1.28f, 0.885f}, {-0.3f, 0.865f}, {0.5f, 0.86f}, {1.28f, 0.88f}, {2.07f, 0.84f}};
    b.zWide = {{-1.99f, 0.875f}, {-1.28f, 0.90f}, {-0.3f, 0.878f}, {0.5f, 0.875f}, {1.28f, 0.895f}, {2.07f, 0.855f}};
    b.zBelt = {{-1.99f, 0.80f}, {-1.60f, 0.815f}, {-1.28f, 0.83f}, {-0.8f, 0.835f}, {0.0f, 0.835f}, {0.6f, 0.825f}, {0.85f, 0.81f}, {1.28f, 0.78f}, {1.65f, 0.74f}, {2.07f, 0.68f}};
    b.zRail = {{-1.99f, 0.70f}, {-1.80f, 0.668f}, {-1.66f, 0.655f}, {-1.10f, 0.655f}, {-0.40f, 0.66f}, {0.10f, 0.675f}, {0.45f, 0.71f}, {0.85f, 0.785f}, {1.28f, 0.70f}, {1.65f, 0.63f}, {2.07f, 0.55f}};
    b.sideGlass = [](float x, float v, const Vec3&) {
        float xc = lerpf(-1.50f, -1.56f, saturate((v - 6.13f) / 0.74f));
        float f = std::min(std::min((v - 6.13f) * 0.45f, (6.87f - v) * 0.45f), std::min(0.76f - x, x - xc));
        return std::min(std::min(f, std::fabs(x + 0.30f) - 0.035f), std::fabs(x + 1.12f) - 0.03f);   // B and C pillars
    };
    b.windshield = [](float x, float v, const Vec3&) { return std::min((v - 7.16f) * 0.6f, std::min(x - 0.13f, 0.83f - x)); };
    b.rearWindow = [](float x, float v, const Vec3&) { return std::min((v - 7.2f) * 0.6f, std::min(x + 1.925f, -1.70f - x)); };   // tailgate glass
    b.headlight = [](float x, float v, const Vec3& p) { return std::min(std::min((v - 4.75f) * 0.08f, (5.9f - v) * 0.08f), std::min(x - 1.60f, p.z - 0.36f)); };
    b.taillight = [](float x, float v, const Vec3& p) { return std::min(std::min((v - 4.75f) * 0.1f, (6.62f - v) * 0.1f), std::min(-1.80f - x, p.z - 0.62f)); };   // tall lamps in the corners
    b.reverse = [](float, float v, const Vec3&) { return 5.05f - v; };
    b.grille = [](float x, float, const Vec3& p) {
        float slot = std::min(std::min(p.y - 0.585f, 0.635f - p.y), std::min(0.50f - p.z, x - 1.86f));
        float mouth = std::min(std::min(p.y - 0.27f, 0.47f - p.y), std::min(0.46f + (p.y - 0.27f) * 0.3f - p.z, x - 1.84f));
        float fog = std::min(std::min(p.y - 0.27f, 0.41f - p.y), std::min(std::min(p.z - 0.58f, 0.76f - p.z), x - 1.72f));
        return std::max(std::max(slot, mouth), fog);
    };
    b.trim = [](float x, float v, const Vec3&) { return std::min(std::min(v - 6.02f, 6.98f - v) * 0.45f, std::min(0.80f - x, x + 1.60f)); };
    b.lowerBlack = [](float, float v, const Vec3&) { return 2.35f - v; };
    return b;
}

CarShape shapeOf(int id) {
    CarShape s;   // defaults = the player's coupe
    VehicleParams P = vehicleParams(id);
    s.wheelbase = P.wheelbase;
    s.trackFront = P.trackFront;
    s.trackRear = P.trackRear;
    s.wheelRadius = P.wheelRadius;
    switch (id) {
        case kCarBlue: s.tyreWidthFront = 0.255f; s.tyreWidthRear = 0.305f; s.archRadius = 0.412f; s.wellInnerFront = 0.49f; s.wellInnerRear = 0.50f; s.length = 4.40f; s.width = 1.96f; s.height = 1.19f; break;
        case kCarGreen: s.tyreWidthFront = 0.255f; s.tyreWidthRear = 0.285f; s.archRadius = 0.418f; s.wellInnerFront = 0.465f; s.wellInnerRear = 0.50f; s.length = 4.70f; s.width = 1.92f; s.height = 1.32f; break;
        case kCarYellow: s.tyreWidthFront = 0.235f; s.tyreWidthRear = 0.235f; s.archRadius = 0.398f; s.wellInnerFront = 0.445f; s.wellInnerRear = 0.48f; s.length = 4.06f; s.width = 1.80f; s.height = 1.44f; break;
        default: break;
    }
    return s;
}

// What the three rival bodies need besides the loft: shut lines, mirrors, handles, exhausts, plates, cabin.
struct RivalSpec {
    float doorF, doorR, door2;          // door shut lines (stations); door2 = rear door (0 = none)
    float cowl, bonnetFront;            // bonnet lines
    float bumperF, bumperR;
    float mirrorX, handleX;
    Vec2 headXV, tailXV;                // lamp reference points (station, v)
    float exhaustX, exhaustY, exhaustZ[2];
    int exhaustCount;
    const char* plate;
    const char* badge;
    float plateY, badgeY;
    float dx, dy;                       // cabin furniture offset relative to the coupe
    float bulkheadX;                    // rear wall of the cabin
    Rgba seat;
    float antennaX;
};

RivalSpec rivalSpec(int id) {
    switch (id) {
        case kCarBlue:
            return {0.82f, -0.40f, 0.0f, 0.99f, 1.94f, 1.70f, -1.80f, 0.78f, -0.24f, {1.98f, 5.42f}, {-2.17f, 5.61f}, -2.15f, 0.47f, {0.13f, 0.0f}, 1,
                    "HR 26 KST", "KESTREL", 0.60f, 0.745f, 0.02f, -0.105f, -0.64f, rgba(0.07f, 0.07f, 0.08f, 0.8f), -0.42f};
        case kCarGreen:
            return {0.46f, -0.74f, 0.0f, 0.66f, 2.08f, 1.84f, -1.94f, 0.40f, -0.58f, {2.14f, 5.25f}, {-2.30f, 5.40f}, -2.30f, 0.345f, {0.36f, 0.52f}, 2,
                    "HR 26 MRL", "MERLIN", 0.585f, 0.705f, -0.34f, 0.02f, -1.60f, rgba(0.36f, 0.24f, 0.15f, 0.85f), -1.35f};
        default:
            return {0.76f, -0.265f, -1.155f, 0.89f, 1.80f, 1.60f, -1.72f, 0.70f, -0.14f, {1.86f, 5.30f}, {-1.93f, 5.70f}, -1.93f, 0.325f, {0.42f, 0.0f}, 1,
                    "HR 26 WRN", "WREN RS", 0.62f, 0.86f, -0.07f, 0.14f, -1.82f, rgba(0.09f, 0.09f, 0.10f, 0.8f), -1.30f};
    }
}

void detailsRival(CarModel& car, MeshData& opaque, const Body& B) {
    const RivalSpec R = rivalSpec(B.id);
    const CarShape& S = car.shape;
    const Rgba paint = kWhite, blackC = rgba(0.03f, 0.03f, 0.033f);
    const Mat paintM = cm(kCarPaint, 0.34f, 0.85f), plasticM = cm(kCarPlastic, 0.5f), chromeM = cm(kCarChrome, 0.12f, 1.0f), carbonM = cm(kCarCarbon, 0.28f);
    // ---- panel gaps
    {
        const Rgba gap = rgba(0.012f, 0.012f, 0.014f);
        const Mat gm = cm(kCarFlat, 0.9f);
        const float w = 0.0075f, lift = 0.0007f;
        addRibbon(opaque, B, lineXV({R.doorF, 2.3f}, {R.doorF, 5.98f}, 26), w, lift, gap, gm);
        addRibbon(opaque, B, lineXV({R.doorF, 2.3f}, {R.doorR, 2.3f}, 30), w, lift, gap, gm);
        addRibbon(opaque, B, lineXV({R.doorR, 2.3f}, {R.doorR, 5.98f}, 26), w, lift, gap, gm);
        if (R.door2 != 0.0f) {
            addRibbon(opaque, B, lineXV({R.doorR, 2.3f}, {R.door2, 2.3f}, 24), w, lift, gap, gm);
            addRibbon(opaque, B, lineXV({R.door2, 2.9f}, {R.door2, 5.98f}, 22), w, lift, gap, gm);
        }
        addRibbon(opaque, B, lineXV({R.cowl + 0.01f, 6.92f}, {R.bonnetFront, 6.92f}, 36), w, lift, gap, gm);
        addRibbon(opaque, B, lineXV({R.bonnetFront, 6.92f}, {R.bonnetFront, 8.0f}, 14), w, lift, gap, gm);
        addRibbon(opaque, B, lineXV({R.cowl, 6.95f}, {R.cowl, 8.0f}, 14), 0.03f, lift, rgba(0.02f, 0.02f, 0.022f), cm(kCarPlastic, 0.5f));
        addRibbon(opaque, B, lineXV({R.bumperF, 2.3f}, {R.bumperF, 4.4f}, 14), w, lift, gap, gm);
        addRibbon(opaque, B, lineXV({R.bumperR, 2.3f}, {R.bumperR, 4.8f}, 16), w, lift, gap, gm);
        if (B.id == kCarBlue) {
            addRibbon(opaque, B, lineXV({-1.26f, 7.0f}, {-2.02f, 7.0f}, 24), w, lift, gap, gm);                       // engine cover
            for (float x : {-1.42f, -1.56f, -1.70f, -1.84f})                                                           // cooling louvres
                addRibbon(opaque, B, lineXV({x, 7.25f}, {x, 8.0f}, 8), 0.05f, 0.0012f, rgba(0.02f, 0.02f, 0.022f), cm(kCarFlat, 0.9f));
            addRibbon(opaque, B, lineXV({-2.10f, 6.2f}, {-2.10f, 8.0f}, 14), 0.034f, 0.010f, rgba(0.02f, 0.02f, 0.022f), cm(kCarCarbon, 0.3f));   // ducktail lip
            addRibbon(opaque, B, lineXV({-1.99f, 7.45f}, {-1.99f, 8.0f}, 8), 0.02f, 0.002f, rgba(0.9f, 0.03f, 0.02f), cm(kCarLamp, 0.2f, 0.0f, kLightBrake));
            addRibbon(opaque, B, lineXV({1.70f, 5.80f}, {2.06f, 5.80f}, 12), 0.012f, -0.010f, rgba(0.92f, 0.96f, 1.0f), cm(kCarLamp, 0.2f, 0.0f, kLightHead));   // light blade
        } else if (B.id == kCarGreen) {
            addRibbon(opaque, B, lineXV({-0.94f, 7.05f}, {-1.90f, 7.05f}, 30), w, lift, gap, gm);                       // hatch glass frame
            addRibbon(opaque, B, lineXV({-1.90f, 7.05f}, {-1.90f, 8.0f}, 12), w, lift, gap, gm);
            addRibbon(opaque, B, lineXV({-2.24f, 6.4f}, {-2.24f, 8.0f}, 14), 0.02f, 0.004f, rgba(0.85f, 0.86f, 0.88f), cm(kCarChrome, 0.12f, 1.0f));   // chrome tail strip
            addRibbon(opaque, B, lineXV({-1.84f, 7.5f}, {-1.84f, 8.0f}, 8), 0.02f, 0.002f, rgba(0.9f, 0.03f, 0.02f), cm(kCarLamp, 0.2f, 0.0f, kLightBrake));
            addRibbon(opaque, B, lineXV({0.95f, 7.55f}, {1.95f, 7.62f}, 20), w, lift, gap, gm);                         // bonnet power bulge
            addRibbon(opaque, B, lineXV({1.15f, 3.0f}, {1.15f, 4.6f}, 10), 0.035f, 0.001f, rgba(0.02f, 0.02f, 0.022f), cm(kCarFlat, 0.9f));   // wing vent
        } else {
            addRibbon(opaque, B, lineXV({-1.68f, 7.0f}, {-1.94f, 7.0f}, 10), w, lift, gap, gm);                         // tailgate
            addRibbon(opaque, B, lineXV({-1.72f, 2.6f}, {-1.72f, 6.95f}, 24), w, lift, gap, gm);
            for (float ax : {B.axF, B.axR})                                                                              // black wheel-arch trims
                for (int k = 0; k < 2; ++k) addRibbon(opaque, B, lineXV({ax + (k ? 0.47f : -0.47f), 2.35f}, {ax + (k ? 0.47f : -0.47f), 3.6f}, 8), 0.05f, 0.002f, rgba(0.03f, 0.03f, 0.033f), cm(kCarPlastic, 0.6f));
        }
    }
    for (int side = -1; side <= 1; side += 2) {
        float sz = static_cast<float>(side);
        auto mir = [&](Vec3 p) { return Vec3{p.x, p.y, p.z * sz}; };
        {   // lamp positions, projector lenses behind the clear cover
            Vec3 p = B.point(R.headXV.x, R.headXV.y);
            car.headlight[side < 0 ? 0 : 1] = mir(p);
            if (B.id == kCarGreen) {
                for (Vec2 c : {Vec2{0.665f, 0.705f}, Vec2{0.640f, 0.500f}})
                    addEllipsoid(opaque, translation(mir({B.nose - 0.20f - (c.y - 0.5f) * 0.42f, c.x, c.y})), {0.04f, 0.05f, 0.05f}, 6, 10, rgba(0.95f, 0.97f, 1.0f), cm(kCarLamp, 0.1f, 0.0f, kLightHead));
            } else {
                for (float dx : {-0.07f, 0.045f}) {
                    Vec3 c = B.point(R.headXV.x + dx, R.headXV.y) - B.normal(R.headXV.x + dx, R.headXV.y) * 0.035f;
                    addEllipsoid(opaque, translation(mir(c)), {0.026f, 0.026f, 0.026f}, 6, 10, rgba(0.95f, 0.97f, 1.0f), cm(kCarLamp, 0.1f, 0.0f, kLightHead));
                }
            }
            car.taillight[side < 0 ? 0 : 1] = mir(B.point(R.tailXV.x, R.tailXV.y));
        }
        {   // door mirror
            Vec3 base = B.point(R.mirrorX, 6.03f);
            Vec3 head = base + Vec3{0.03f, 0.075f, 0.155f};
            addCylinder(opaque, mir(base - Vec3{0, 0.01f, 0.01f}), mir(head - Vec3{0, 0.02f, 0.05f}), 0.022f, 0.018f, 6, blackC, plasticM, false, false);
            if (B.id == kCarYellow) addEllipsoid(opaque, translation(mir(head)), {0.078f, 0.056f, 0.090f}, 8, 12, blackC, cm(kCarPlastic, 0.3f));
            else addEllipsoid(opaque, translation(mir(head)), {0.082f, 0.046f, 0.088f}, 8, 12, paint, paintM);
            Vec3 g = head + Vec3{-0.074f, 0.0f, 0.0f};
            Vec3 a = mir(g + Vec3{0, -0.03f, -0.065f}), b = mir(g + Vec3{0, -0.03f, 0.065f}), c = mir(g + Vec3{0, 0.03f, 0.065f}), d = mir(g + Vec3{0, 0.03f, -0.065f});
            if (side > 0) addQuad(opaque, b, a, d, c, rgba(0.75f, 0.8f, 0.85f), cm(kCarMirror, 0.03f, 1.0f));
            else addQuad(opaque, a, b, c, d, rgba(0.75f, 0.8f, 0.85f), cm(kCarMirror, 0.03f, 1.0f));
        }
        for (float hx : {R.handleX, R.door2 != 0.0f ? R.handleX - 0.92f : 99.0f}) {   // door handles
            if (hx > 50.0f) continue;
            Vec3 p = B.point(hx, 5.45f), n = B.normal(hx, 5.45f);
            Vec3 ax{1, 0, 0};
            Vec3 pm = mir(p + n * 0.004f), nm = mir(n);
            Vec3 ay = normalize(cross(nm, ax));
            addBox(opaque, frameXY(pm, ax, ay), {0.085f, 0.012f, 0.006f}, B.id == kCarGreen ? rgba(0.75f, 0.76f, 0.78f) : blackC, B.id == kCarGreen ? chromeM : plasticM);
        }
        for (int e = 0; e < R.exhaustCount; ++e) {   // exhaust tips
            Vec3 c = mir({R.exhaustX, R.exhaustY, R.exhaustZ[e]});
            float r = B.id == kCarBlue ? 0.058f : (B.id == kCarGreen ? 0.042f : 0.048f);
            addCylinder(opaque, c, c + Vec3{-0.12f, 0, 0}, r, r + 0.004f, 14, B.id == kCarYellow ? rgba(0.10f, 0.10f, 0.11f) : rgba(0.82f, 0.82f, 0.84f), chromeM, false, false);
            addCylinder(opaque, c + Vec3{-0.12f, 0, 0}, c + Vec3{-0.02f, 0, 0}, r - 0.005f, r - 0.010f, 14, rgba(0.02f, 0.02f, 0.02f), cm(kCarFlat, 0.9f), false, true);
        }
        // diffuser fins
        const float finsBlue[3] = {0.30f, 0.50f, 0.70f}, finsOther[3] = {0.22f, 0.56f, -1.0f};
        for (float z : (B.id == kCarBlue ? finsBlue : finsOther)) {
            if (z < 0.0f) continue;
            Vec3 c = mir({B.tail + (B.id == kCarBlue ? 0.22f : 0.27f), B.id == kCarBlue ? 0.305f : 0.30f, z});
            addBox(opaque, frameXY(c, normalize(Vec3{-1.0f, 0.34f, 0.0f}), {0.34f, 1.0f, 0.0f}), {B.id == kCarBlue ? 0.25f : 0.24f, B.id == kCarBlue ? 0.085f : 0.07f, 0.008f}, blackC, carbonM);
        }
    }
    // ---- front splitter following the nose outline
    {
        std::vector<float> sx;
        for (float x = B.taperF - 0.10f; x < B.nose - 0.01f; x += 0.045f) sx.push_back(x);
        sx.push_back(B.nose + (B.id == kCarBlue ? 0.045f : 0.02f));
        auto halfW = [&](float x) { return std::max(0.0f, B.point(std::min(x, B.nose - 0.002f), 2.0f).z * (x > B.nose - 0.002f ? 0.72f : 1.0f) + 0.035f); };
        const float y0 = B.yFloor(B.taperF) - 0.02f, y1 = y0 + 0.022f;
        for (size_t k = 0; k + 1 < sx.size(); ++k) {
            float xa = sx[k], xb = sx[k + 1], wa = halfW(xa), wb = halfW(xb);
            addQuad(opaque, {xa, y1, -wa}, {xa, y1, wa}, {xb, y1, wb}, {xb, y1, -wb}, blackC, carbonM);
            addQuad(opaque, {xa, y0, wa}, {xa, y0, -wa}, {xb, y0, -wb}, {xb, y0, wb}, blackC, carbonM);
            addQuad(opaque, {xa, y0, wa}, {xb, y0, wb}, {xb, y1, wb}, {xa, y1, wa}, blackC, carbonM);
            addQuad(opaque, {xb, y0, -wb}, {xa, y0, -wa}, {xa, y1, -wa}, {xb, y1, -wb}, blackC, carbonM);
        }
        float xe = sx.back(), we = halfW(xe);
        addQuad(opaque, {xe, y0, we}, {xe, y0, -we}, {xe, y1, -we}, {xe, y1, we}, blackC, carbonM);
    }
    // ---- number plates and badge
    {
        Vec3 n{-1, 0, 0}, up{0, 1, 0};
        Vec3 ax = cross(up, n);
        float xr = B.point(B.tail + 0.004f, 3.2f).x;
        // the plate sits on the rear face: find the station whose surface reaches the plate height on the centre line
        float xs = B.tail + 0.002f;
        Vec3 pc{xs, R.plateY, 0.0f};
        (void)xr;
        addBox(opaque, frameXY(pc + n * 0.004f, ax, up), {0.235f, 0.058f, 0.006f}, rgba(0.93f, 0.93f, 0.90f), cm(kCarFlat, 0.5f));
        addStrokeText(opaque, R.plate, pc + n * 0.0115f, ax, up, 0.062f, 0.17f, rgba(0.03f, 0.03f, 0.04f), cm(kCarFlat, 0.5f));
        addStrokeText(opaque, R.badge, {B.tail - 0.003f, R.badgeY, 0.0f}, ax, up, 0.036f, 0.2f, rgba(0.85f, 0.86f, 0.88f), chromeM);
        Vec3 nf{1, 0, 0};
        Vec3 axf = cross(up, nf);
        Vec3 fp{B.nose + 0.002f, B.yFloor(B.nose) + (B.id == kCarGreen ? 0.02f : 0.075f), 0.0f};
        addBox(opaque, frameXY(fp, axf, up), {0.20f, 0.05f, 0.006f}, rgba(0.93f, 0.93f, 0.90f), cm(kCarFlat, 0.5f));
        addStrokeText(opaque, R.plate, fp + nf * 0.0075f, axf, up, 0.052f, 0.17f, rgba(0.03f, 0.03f, 0.04f), cm(kCarFlat, 0.5f));
    }
    // ---- roof spoiler of the hatchback
    if (B.id == kCarYellow) {
        Vec3 fw = normalize(Vec3{1.0f, 0.10f, 0.0f}), upv = normalize(Vec3{-0.10f, 1.0f, 0.0f});
        addBox(opaque, frameXY({-1.79f, 1.418f, 0.0f}, fw, upv), {0.15f, 0.013f, 0.60f}, paint, paintM);
        addBox(opaque, frameXY({-1.80f, 1.402f, 0.0f}, fw, upv), {0.13f, 0.006f, 0.58f}, blackC, plasticM);
        for (float z : {-0.60f, 0.60f}) addBox(opaque, frameXY({-1.80f, 1.395f, z}, fw, upv), {0.14f, 0.034f, 0.008f}, blackC, plasticM);
        addBox(opaque, frameXY({-1.945f, 1.398f, 0.0f}, fw, upv), {0.006f, 0.010f, 0.20f}, rgba(0.9f, 0.03f, 0.02f), cm(kCarLamp, 0.2f, 0.0f, kLightBrake));
    }
    // ---- cabin
    {
        const float dx = R.dx, dy = R.dy, fw = B.shellX1, bk = R.bulkheadX;
        const Rgba dark = rgba(0.045f, 0.045f, 0.05f, 0.6f), seat = R.seat, seatDark = rgba(seat.r, seat.g, seat.b, 178);
        const Mat im = cm(kCarInterior, 0.75f), leather = cm(kCarInterior, 0.5f);
        const float zc = B.zBelt(0.0f) - 0.04f, yf = B.yFloor(0.0f) + 0.085f;
        addQuad(opaque, {fw, 0.2f, -zc}, {fw, 0.2f, zc}, {fw, 0.95f + dy, zc}, {fw, 0.95f + dy, -zc}, dark, im);                 // firewall
        addQuad(opaque, {bk, 0.2f, zc}, {bk, 0.2f, -zc}, {bk, 1.0f + dy, -zc}, {bk, 1.0f + dy, zc}, dark, im);                   // rear bulkhead
        addQuad(opaque, {fw, yf, zc - 0.02f}, {fw, yf, -zc + 0.02f}, {bk, yf, -zc + 0.02f}, {bk, yf, zc - 0.02f}, dark, im);     // floor
        if (B.id == kCarBlue) {
            addBox(opaque, translation({-0.92f, 0.80f, 0.0f}), {0.30f, 0.09f, 0.52f}, rgba(0.05f, 0.05f, 0.055f, 0.6f), cm(kCarPlastic, 0.6f));   // engine under the glass cover
            addBox(opaque, translation({-0.92f, 0.895f, 0.0f}), {0.20f, 0.012f, 0.30f}, rgba(0.55f, 0.56f, 0.58f), cm(kCarAluminium, 0.3f, 1.0f));
        } else {
            float y0 = B.yBelt(bk) - 0.01f;
            const float xr = std::max(bk - 0.4f, B.tail + 0.16f);            // never beyond the tailgate
            addQuad(opaque, {xr, y0, -zc + 0.08f}, {bk + 0.55f, y0 - 0.05f, -zc + 0.06f}, {bk + 0.55f, y0 - 0.05f, zc - 0.06f}, {xr, y0, zc - 0.08f}, dark, im);   // parcel shelf / load cover
        }
        addBox(opaque, translation({0.66f + dx, 0.80f + dy, 0.0f}), {0.19f, 0.085f, zc - 0.04f}, dark, im);                      // dashboard
        addBox(opaque, translation({0.74f + dx, 0.90f + dy, 0.0f}), {0.14f, 0.03f, zc - 0.08f}, rgba(0.07f, 0.07f, 0.075f, 0.8f), im);
        addBox(opaque, translation({0.55f + dx, 0.905f + dy, -0.36f}), {0.07f, 0.045f, 0.17f}, dark, im);
        addQuad(opaque, {0.465f + dx, 0.74f + dy, 0.11f}, {0.465f + dx, 0.74f + dy, -0.11f}, {0.485f + dx, 0.88f + dy, -0.11f}, {0.485f + dx, 0.88f + dy, 0.11f}, rgba(0.25f, 0.55f, 0.8f),
                cm(kCarLamp, 0.2f, 0.0f, kLightHead));
        addBox(opaque, translation({0.10f + dx, 0.37f + dy * 0.5f, 0.0f}), {0.55f, 0.11f, 0.095f}, dark, im);                    // centre tunnel
        for (float z : {-0.37f, 0.37f}) {
            addBox(opaque, translation({-0.08f + dx, 0.365f + dy, z}), {0.26f, 0.075f, 0.235f}, seat, leather);
            addBox(opaque, frameXY({-0.43f + dx, 0.74f + dy, z}, normalize(Vec3{1.0f, 0.0f, 0.0f} + Vec3{0.0f, -0.3f, 0.0f}), normalize(Vec3{0.3f, 1.0f, 0.0f})), {0.065f, 0.37f, 0.225f}, seat, leather);
            addBox(opaque, translation({-0.545f + dx, 1.115f + dy, z}), {0.05f, 0.085f, 0.115f}, seatDark, leather);
            addBox(opaque, translation({-0.08f + dx, 0.41f + dy, z + 0.245f}), {0.24f, 0.06f, 0.035f}, seatDark, leather);
            addBox(opaque, translation({-0.08f + dx, 0.41f + dy, z - 0.245f}), {0.24f, 0.06f, 0.035f}, seatDark, leather);
        }
        if (B.id != kCarBlue) {   // rear bench
            float xb = B.id == kCarGreen ? -1.22f : -1.02f;
            const float zb = std::min(zc - 0.10f, S.wellInnerRear - 0.035f);       // the bench sits between the rear wheel houses
            addBox(opaque, translation({xb, 0.37f + dy, 0.0f}), {0.24f, 0.075f, zb}, seat, leather);
            addBox(opaque, frameXY({xb - 0.30f, 0.70f + dy, 0.0f}, normalize(Vec3{1.0f, -0.3f, 0.0f}), normalize(Vec3{0.3f, 1.0f, 0.0f})), {0.06f, 0.32f, zb}, seat, leather);
        }
        float ay = B.yTop(R.antennaX) - 0.006f;
        addBox(opaque, frameXY({R.antennaX, ay, 0.0f}, normalize(Vec3{1.0f, 0.22f, 0.0f}), normalize(Vec3{-0.22f, 1.0f, 0.0f})), {0.075f, 0.022f, 0.016f}, blackC, plasticM);
    }
}

// Wheels of the three rivals: own rim profile scale, spoke count and finish.
void buildWheelRival(MeshData& m, const CarShape& S, int style, float w) {
    const Mat4 toZ = rotationAxis({1, 0, 0}, kHalfPi);
    const float hw = w * 0.5f, R = S.wheelRadius, k = R / 0.335f, face = hw - 0.014f;
    {   // tyre
        std::vector<Vec2> p = {{0.243f * k, -hw + 0.012f}, {0.275f * k, -hw + 0.002f}, {0.305f * k, -hw}, {R - 0.010f, -hw + 0.014f}, {R, -hw + 0.040f}};
        const float g0 = w * 0.22f;
        for (float g : {-g0, 0.0f, g0}) {
            p.push_back({R, g - 0.013f});
            p.push_back({R - 0.008f, g - 0.008f});
            p.push_back({R - 0.008f, g + 0.008f});
            p.push_back({R, g + 0.013f});
        }
        p.push_back({R, hw - 0.040f});
        p.push_back({R - 0.010f, hw - 0.014f});
        p.push_back({0.305f * k, hw});
        p.push_back({0.275f * k, hw - 0.002f});
        p.push_back({0.243f * k, hw - 0.012f});
        std::vector<uint8_t> sharp(p.size(), 0);
        for (size_t q = 5; q < 17; ++q) sharp[q] = 1;
        std::vector<Rgba> cols(p.size(), rgba(0.035f, 0.035f, 0.038f));
        for (size_t q = 5; q < 17; q += 4) { cols[q + 1] = cols[q + 2] = rgba(0.02f, 0.02f, 0.02f, 0.5f); }
        addLathe(m, toZ, p, 56, rgba(0.035f, 0.035f, 0.038f), cm(kCarRubber, 0.85f), &sharp, false, &cols);
    }
    // finishes: 1 = dark gunmetal (blue car), 2 = bright silver (green car), 3 = black with a machined lip (yellow car)
    const Rgba rim = style == 2 ? rgba(0.86f, 0.87f, 0.89f) : (style == 1 ? rgba(0.16f, 0.17f, 0.19f) : rgba(0.05f, 0.05f, 0.055f));
    const Rgba lipC = style == 3 ? rgba(0.80f, 0.81f, 0.83f) : rim;
    const Rgba aluDark = rgba(0.10f, 0.10f, 0.11f);
    const Mat rimM = cm(kCarAluminium, style == 2 ? 0.16f : 0.34f, 1.0f), darkM = cm(kCarAluminium, 0.45f, 1.0f);
    {   // rim lip and barrel
        std::vector<Vec2> p = {{0.262f * k, face}, {0.247f * k, face + 0.007f}, {0.231f * k, face - 0.003f}, {0.224f * k, face - 0.05f}, {0.220f * k, -0.10f}, {0.205f * k, -hw + 0.01f}};
        std::vector<uint8_t> sharp = {0, 1, 0, 0, 0, 0};
        std::vector<Rgba> cols = {lipC, lipC, lipC, aluDark, withAlpha(aluDark, 0.5f), withAlpha(aluDark, 0.4f)};
        addLathe(m, toZ, p, 48, rim, rimM, &sharp, false, &cols);
        std::vector<Vec2> lip = {{0.243f * k, face - 0.003f}, {0.262f * k, face}};
        addLathe(m, toZ, lip, 48, lipC, rimM);
    }
    {   // spokes
        const int count = style == 2 ? 14 : (style == 1 ? 7 : 5);
        const float halfT = style == 2 ? 0.0075f : (style == 1 ? 0.014f : 0.027f);          // half thickness in the wheel plane
        for (int q = 0; q < count; ++q) {
            float a = kTwoPi * static_cast<float>(q) / static_cast<float>(count) + (style == 3 ? 0.31f : 0.0f);
            const int legs = style == 1 ? 2 : 1;                                             // style 1: Y spokes
            for (int leg = 0; leg < legs; ++leg) {
                float a1 = a + (legs == 2 ? (leg ? 0.16f : -0.16f) : 0.0f);
                Vec3 p0{std::cos(a) * 0.052f * k, std::sin(a) * 0.052f * k, face - 0.058f}, p1{std::cos(a1) * 0.229f * k, std::sin(a1) * 0.229f * k, face - 0.020f};
                Vec3 ax = normalize(p1 - p0);
                Vec3 tang = normalize(cross(Vec3{0, 0, 1}, ax));
                Vec3 ay = normalize(cross(tang, ax)) * -1.0f;
                if (ay.z < 0.0f) ay = -ay;
                addBox(m, frameXY((p0 + p1) * 0.5f, ax, ay), {length(p1 - p0) * 0.5f, 0.012f, halfT}, rim, rimM);
            }
        }
        addCylinder(m, {0, 0, face - 0.10f}, {0, 0, face - 0.052f}, 0.070f * k, 0.062f * k, 20, rim, rimM, false, true);
        addCylinder(m, {0, 0, face - 0.052f}, {0, 0, face - 0.046f}, 0.030f * k, 0.027f * k, 16, style == 2 ? rgba(0.02f, 0.25f, 0.12f) : aluDark, darkM, false, true);
        for (int q = 0; q < 5; ++q) {
            float a = kTwoPi * (static_cast<float>(q) + 0.5f) / 5.0f;
            Vec3 c{std::cos(a) * 0.046f * k, std::sin(a) * 0.046f * k, face - 0.052f};
            addCylinder(m, c, c + Vec3{0, 0, 0.010f}, 0.0085f, 0.0085f, 6, rgba(0.25f, 0.25f, 0.27f), darkM, false, true);
        }
    }
    {   // brake disc with its hat
        std::vector<Vec2> p = {{0.190f * k, -0.012f}, {0.190f * k, 0.012f}, {0.088f * k, 0.012f}, {0.088f * k, 0.030f}, {0.0f, 0.030f}};
        std::vector<uint8_t> sharp(p.size(), 1);
        std::vector<Rgba> cols = {rgba(0.42f, 0.42f, 0.44f), rgba(0.55f, 0.55f, 0.57f), rgba(0.50f, 0.50f, 0.52f), rgba(0.10f, 0.10f, 0.11f), rgba(0.10f, 0.10f, 0.11f)};
        addLathe(m, toZ, p, 40, rgba(0.5f, 0.5f, 0.52f), cm(kCarDisc, 0.38f, 1.0f), &sharp, false, &cols);
    }
}

}  // namespace

ClearanceReport wheelClearance(const CarShape& s, float steerLock, float compression) {
    ClearanceReport r;
    r.radial = 1e9f;
    r.inner = 1e9f;
    const float R = s.wheelRadius, hw = s.tyreWidthFront * 0.5f, zc = s.trackFront * 0.5f;
    for (int is = 0; is <= 20; ++is) {
        float delta = steerLock * (static_cast<float>(is) / 10.0f - 1.0f);
        for (int ia = 0; ia < 72; ++ia) {
            float a = kTwoPi * static_cast<float>(ia) / 72.0f;
            for (float zt : {-hw, hw}) {
                // point on the tyre shoulder in the wheel frame, steered about the vertical axis
                float lx = R * std::cos(a), ly = R * std::sin(a);
                float x = lx * std::cos(delta) + zt * std::sin(delta);
                float z = zc - lx * std::sin(delta) + zt * std::cos(delta);
                float y = ly + compression;
                if (z < zc + hw + 0.02f && y > -0.1f) r.radial = std::min(r.radial, s.archRadius - std::sqrt(x * x + y * y));
                r.inner = std::min(r.inner, z - s.wellInnerFront);
            }
        }
    }
    return r;
}

Vec4 carPaint(int carId) {
    switch (carId) {
        case kCarBlue: return {0.010f, 0.058f, 0.400f, 0.95f};     // metallic cobalt blue
        case kCarGreen: return {0.004f, 0.165f, 0.072f, 0.80f};    // emerald green
        case kCarYellow: return {0.900f, 0.560f, 0.010f, 0.20f};   // bright racing yellow (solid colour, hardly any flake)
        default: return {0.215f, 0.004f, 0.010f, 0.45f};           // glossy deep red
    }
}

Vec3 carMarkerColor(int carId) {
    switch (carId) {
        case kCarBlue: return {0.25f, 0.52f, 1.00f};
        case kCarGreen: return {0.20f, 0.86f, 0.45f};
        case kCarYellow: return {1.00f, 0.84f, 0.10f};
        default: return {1.00f, 0.30f, 0.16f};
    }
}

const char* carModelName(int carId) {
    switch (carId) {
        case kCarBlue: return "Kestrel R";
        case kCarGreen: return "Merlin GT";
        case kCarYellow: return "Wren RS";
        default: return "Avocet 45";
    }
}

void buildCar(CarModel& car, int carId) {
    car = CarModel{};
    car.id = carId;
    car.shape = shapeOf(carId);
    const Body B = carId == kCarBlue ? makeMidEngine() : (carId == kCarGreen ? makeFastback() : (carId == kCarYellow ? makeHatch() : makeCoupe()));
    static const float wheelWidth[kCarCount] = {0.27f, 0.275f, 0.265f, 0.235f};
    static const Rgba caliperCol[kCarCount] = {rgba(0.95f, 0.72f, 0.05f), rgba(0.90f, 0.32f, 0.04f), rgba(0.72f, 0.06f, 0.05f), rgba(0.16f, 0.16f, 0.17f)};
    car.wheelWidth = wheelWidth[carId];
    MeshData opaque, glass, wheel, caliper, steering;
    buildBody(car, opaque, glass, B);
    buildWheel(wheel, car.shape, carId, car.wheelWidth);
    buildCaliper(caliper, caliperCol[carId]);
    if (carId == kCarPlayer) buildSteering(car, steering, 0.0f, 0.0f);
    else { RivalSpec R = rivalSpec(carId); buildSteering(car, steering, R.dx, R.dy); }
    auto put = [&](const MeshData& src, CarPart& part) {
        part.firstIndex = static_cast<uint32_t>(car.mesh.i.size());
        part.indexCount = static_cast<uint32_t>(src.i.size());
        car.mesh.append(src);
    };
    put(opaque, car.body);
    put(glass, car.glass);
    put(wheel, car.wheel);
    put(caliper, car.caliper);
    put(steering, car.steering);
    for (const Vertex& v : opaque.v) car.bounds.add({v.px, v.py, v.pz});
}

}  // namespace hr
