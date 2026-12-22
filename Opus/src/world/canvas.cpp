#include "world/canvas.hpp"

#include "world/font.hpp"

namespace kromka {

Canvas::Canvas(int width, int height, Vec4 background) : width_(width), height_(height), pixels_(std::size_t(width) * std::size_t(height), background) {}

void Canvas::blend(int x, int y, Vec4 c) {
    if (c.w <= 0) return;
    Vec4& p = at(x, y);
    const float a = c.w + p.w * (1 - c.w);
    p = {lerp(p.x * p.w, c.x, c.w) / a, lerp(p.y * p.w, c.y, c.w) / a, lerp(p.z * p.w, c.z, c.w) / a, a};
    if (p.w >= 0.999f) p.w = 1;
}

void Canvas::shade(Vec2 lo, Vec2 hi, const std::function<Vec4(Vec2)>& paint) {
    const int x0 = std::max(0, int(std::floor(lo.x))), x1 = std::min(width_ - 1, int(std::ceil(hi.x)));
    const int y0 = std::max(0, int(std::floor(lo.y))), y1 = std::min(height_ - 1, int(std::ceil(hi.y)));
    for (int y = y0; y <= y1; ++y)
        for (int x = x0; x <= x1; ++x) blend(x, y, paint({float(x) + 0.5f, float(y) + 0.5f}));
}

void Canvas::line(Vec2 a, Vec2 b, float wa, float wb, Vec4 color) {
    const float reach = std::max(wa, wb) * 0.5f + 1;
    const Vec2 ab = b - a;
    const float l = std::max(dot(ab, ab), 1e-6f);
    const int x0 = std::max(0, int(std::floor(std::min(a.x, b.x) - reach))), x1 = std::min(width_ - 1, int(std::ceil(std::max(a.x, b.x) + reach)));
    const int y0 = std::max(0, int(std::floor(std::min(a.y, b.y) - reach))), y1 = std::min(height_ - 1, int(std::ceil(std::max(a.y, b.y) + reach)));
    for (int y = y0; y <= y1; ++y)
        for (int x = x0; x <= x1; ++x) {
            const Vec2 p{float(x) + 0.5f, float(y) + 0.5f};
            const float t = saturate(dot(p - a, ab) / l);
            const float cover = saturate(lerp(wa, wb, t) * 0.5f + 0.5f - length(p - a - ab * t));
            if (cover > 0) blend(x, y, {color.x, color.y, color.z, color.w * cover});
        }
}

namespace {
float roundedBox(Vec2 p, Vec2 lo, Vec2 hi, float radius) {
    const Vec2 c = (lo + hi) * 0.5f, h = (hi - lo) * 0.5f;
    const Vec2 q{std::abs(p.x - c.x) - h.x + radius, std::abs(p.y - c.y) - h.y + radius};
    return length(Vec2{std::max(q.x, 0.0f), std::max(q.y, 0.0f)}) + std::min(std::max(q.x, q.y), 0.0f) - radius;
}
Vec4 covered(Vec4 c, float cover) { return {c.x, c.y, c.z, c.w * saturate(cover)}; }
}  // namespace

void Canvas::rect(Vec2 lo, Vec2 hi, Vec4 color, float radius) {
    shade(lo, hi, [&](Vec2 p) { return covered(color, 0.5f - roundedBox(p, lo, hi, radius)); });
}

void Canvas::frame(Vec2 lo, Vec2 hi, Vec4 color, float radius, float thickness) {
    shade(lo, hi, [&](Vec2 p) {
        const float d = roundedBox(p, lo, hi, radius);
        return covered(color, std::min(0.5f - d, d + thickness + 0.5f));
    });
}

void Canvas::circle(Vec2 center, float radius, Vec4 color) {
    const Vec2 r{radius + 1, radius + 1};
    shade(center - r, center + r, [&](Vec2 p) { return covered(color, radius + 0.5f - length(p - center)); });
}

void Canvas::polygon(std::span<const Vec2> points, Vec4 color) {
    Vec2 lo{1e9f, 1e9f}, hi{-1e9f, -1e9f};
    for (const Vec2 p : points) {
        lo = {std::min(lo.x, p.x), std::min(lo.y, p.y)};
        hi = {std::max(hi.x, p.x), std::max(hi.y, p.y)};
    }
    shade(lo - Vec2{1, 1}, hi + Vec2{1, 1}, [&](Vec2 p) {
        bool inside = false;
        float d = 1e9f;
        for (std::size_t i = 0, j = points.size() - 1; i < points.size(); j = i++) {
            const Vec2 a = points[j], b = points[i], ab = b - a;
            const float t = saturate(dot(p - a, ab) / std::max(dot(ab, ab), 1e-6f));
            d = std::min(d, length(p - a - ab * t));
            if ((a.y > p.y) != (b.y > p.y) && p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x) inside = !inside;
        }
        return covered(color, 0.5f + (inside ? d : -d));
    });
}

void Canvas::text(std::string_view text, Vec2 baseline, float capHeight, Vec4 color, float anchor, float weight, float slant) {
    const Font& font = Font::instance();
    const float scale = capHeight / Font::kCapHeight, stroke = 2 * Font::kHalfStroke * scale * weight;
    // A bold stroke eats the gap between letters, tracking restores it.
    const float tracking = 3.2f * Font::kHalfStroke * (weight - 1);
    float glyphs = 0;
    font.layout(text, [&](const Glyph&, float) { ++glyphs; });
    const float width = (font.measure(text) + tracking * std::max(glyphs - 1, 0.0f)) * scale;
    float index = 0;
    font.layout(text, [&](const Glyph& g, float start) {
        const float x = start + tracking * index++;
        for (const auto& path : g.strokes)
            for (std::size_t i = 0; i + 1 < path.size(); ++i) {
                const auto place = [&](Vec2 p) { return Vec2{baseline.x - width * anchor + (x + p.x + p.y * slant) * scale, baseline.y - p.y * scale}; };
                line(place(path[i]), place(path[i + 1]), stroke, stroke, color);
            }
    });
}

void appendLayer(TextureData& target, std::uint32_t layer, const Canvas& canvas, bool preserveCoverage, bool linearData) {
    if (target.levels.size() < std::size_t(target.mips) * target.layers) target.levels.resize(std::size_t(target.mips) * target.layers);
    const auto toLinear = [&](float v) { return linearData ? v : std::pow(std::max(v, 0.0f), 2.2f); };
    const auto toStored = [&](float v) { return linearData ? v : std::pow(std::max(v, 0.0f), 1 / 2.2f); };
    int w = canvas.width(), h = canvas.height();
    std::vector<Vec4> level(std::size_t(w) * std::size_t(h));
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
            const Vec4& c = canvas.at(x, y);
            level[std::size_t(y) * std::size_t(w) + std::size_t(x)] = {toLinear(c.x), toLinear(c.y), toLinear(c.z), c.w};
        }
    const auto coverage = [](const std::vector<Vec4>& v, float scale) {
        std::size_t n = 0;
        for (const Vec4& c : v) n += c.w * scale > 0.45f;
        return float(n) / float(v.size());
    };
    const float wanted = coverage(level, 1);
    for (std::uint32_t mip = 0; mip < target.mips; ++mip) {
        float scale = 1;
        if (preserveCoverage && mip > 0) {
            // Search for the alpha multiplier: distant foliage does not thin out.
            float lo = 0.5f, hi = 4;
            for (int i = 0; i < 12; ++i) {
                scale = (lo + hi) / 2;
                (coverage(level, scale) < wanted ? lo : hi) = scale;
            }
        }
        std::vector<std::uint8_t>& out = target.levels[std::size_t(mip) * target.layers + layer];
        out.resize(level.size() * 4);
        for (std::size_t i = 0; i < level.size(); ++i) {
            const Color c = Color::rgb(toStored(level[i].x), toStored(level[i].y), toStored(level[i].z), level[i].w * scale);
            out[i * 4] = c.r;
            out[i * 4 + 1] = c.g;
            out[i * 4 + 2] = c.b;
            out[i * 4 + 3] = c.a;
        }
        const int nw = std::max(w / 2, 1), nh = std::max(h / 2, 1);
        std::vector<Vec4> next(std::size_t(nw) * std::size_t(nh));
        for (int y = 0; y < nh; ++y)
            for (int x = 0; x < nw; ++x) {
                Vec4 sum, plain;
                float weight = 0;
                for (int k = 0; k < 4; ++k) {
                    const Vec4& c = level[std::size_t(std::min(y * 2 + k / 2, h - 1)) * std::size_t(w) + std::size_t(std::min(x * 2 + k % 2, w - 1))];
                    sum = sum + Vec4{c.x * c.w, c.y * c.w, c.z * c.w, 0};
                    plain = plain + c;
                    weight += c.w;
                }
                // Colour is averaged with alpha weights so the background does not show along leaf edges.
                Vec4& q = next[std::size_t(y) * std::size_t(nw) + std::size_t(x)];
                q = weight > 1e-3f && !linearData ? sum * (1 / weight) : plain * 0.25f;
                q.w = plain.w * 0.25f;
            }
        level = std::move(next);
        w = nw;
        h = nh;
    }
}

}  // namespace kromka
