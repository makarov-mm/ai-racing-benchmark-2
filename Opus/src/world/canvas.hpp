// Canvas for textures: antialiased lines, shapes and lettering over a floating-point array.
#pragma once

#include <functional>
#include <string_view>
#include <vector>

#include "world/world.hpp"

namespace kromka {

class Canvas {
public:
    Canvas(int width, int height, Vec4 background = {0, 0, 0, 0});

    int width() const { return width_; }
    int height() const { return height_; }
    Vec4& at(int x, int y) { return pixels_[std::size_t(y) * std::size_t(width_) + std::size_t(x)]; }
    const Vec4& at(int x, int y) const { return pixels_[std::size_t(y) * std::size_t(width_) + std::size_t(x)]; }

    // Fills an area: a function of the pixel centre returns coverage 0..1.
    void shade(Vec2 lo, Vec2 hi, const std::function<Vec4(Vec2)>& paint);
    void line(Vec2 a, Vec2 b, float widthA, float widthB, Vec4 color);
    void rect(Vec2 lo, Vec2 hi, Vec4 color, float radius = 0);
    void frame(Vec2 lo, Vec2 hi, Vec4 color, float radius, float thickness);
    void polygon(std::span<const Vec2> points, Vec4 color);
    void circle(Vec2 center, float radius, Vec4 color);
    // Lettering: cap height in pixels, anchor 0 is left, 0.5 centre, 1 right; slant is the lean.
    void text(std::string_view text, Vec2 baseline, float capHeight, Vec4 color, float anchor = 0.5f, float weight = 1.0f, float slant = 0);

private:
    void blend(int x, int y, Vec4 color);
    int width_, height_;
    std::vector<Vec4> pixels_;
};

// Conversion to 8 bits: canvas colour is already in sRGB space. preserveCoverage keeps the share of opaque pixels across mip levels.
void appendLayer(TextureData& target, std::uint32_t layer, const Canvas& canvas, bool preserveCoverage, bool linearData);

}  // namespace kromka
