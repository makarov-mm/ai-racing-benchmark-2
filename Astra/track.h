#pragma once
#include "geom.h"
#include <array>
#include <vector>

namespace astra {

enum class Surface { Dry, Wet, Gravel, Grass, Curb };
struct Road {
    Vec3 p, f, r, u;
    float s, width, wall, curvature;
    bool gallery;
};
struct Contact {
    Road road;
    Vec3 p, n;
    float lateral;
    Surface surface;
    float water{}; // millimetres on asphalt at this point
};

struct Track {
    float length = 0, hairpin = 0, spacing = 0;
    std::vector<Road> rows;
    Surface testSurface = Surface::Dry;
    float testDepth = 0;
    Track();
    explicit Track(Surface surface,float depth=5.f) : length(1000000), testSurface(surface),
        testDepth(surface==Surface::Wet ? depth : 0) {}
    Road at(float s) const;
    Contact query(Vec3 p) const;

    // Sampled section of the road. The renderer and the tyre model share both
    // this profile and the diagonal that divides each patch into triangles.
    static constexpr float width = 5.3f, wall = 7.6f;
    static constexpr std::array<float,9> x={-wall,-6,-5.62f,-width,0,width,5.62f,6,wall};
    static float kerb(const Road& a);
    static bool concrete(const Road& a) {
        return a.gallery || (a.s>370 && a.s<550) ||
            (a.s>1160 && a.s<1280) || a.s<14 || a.s>2720;
    }
    static Vec3 point(const Road& a, float lateral);
    static Surface surface(const Road& a, float lateral);
    static bool wetSection(float s);
    static float waterDepth(const Road& a,float lateral);
    int nearest(Vec3 p) const;
private:
    static constexpr int side = 40;
    static int cell(Vec3 p);
    std::vector<std::vector<int>> bins;
};

}
