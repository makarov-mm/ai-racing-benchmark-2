#include "world/terrain.hpp"

#include "core/parallel.hpp"
#include "core/random.hpp"
#include "track/ground_mesh.hpp"

namespace kromka {
namespace {

// Coastline from east to west; the sea lies to the south and west.
constexpr Vec2 kCoast[] = {
    {9000, 1500},  {3000, 980},  {1500, 800},  {900, 660},   {640, 575},   {520, 618},   {440, 660},   {372, 640},   {318, 596},   {240, 566},  {150, 552},
    {64, 506},     {4, 452},     {-58, 446},   {-120, 504},  {-182, 496},  {-250, 442},  {-330, 440},  {-420, 466},  {-520, 484},  {-604, 478}, {-664, 432},
    {-676, 372},   {-648, 312},  {-644, 250},  {-700, 160},  {-810, 60},   {-920, -100}, {-1120, -300}, {-1500, -520}, {-2200, -660}, {-9000, -900},
};

// Islands and capes on the horizon: centre, half-axes, height.
struct Headland {
    Vec2 center, radius;
    float height;
};
constexpr Headland kHeadlands[] = {
    {{-4900, 2050}, {2300, 760}, 430}, {{-5600, -400}, {1500, 700}, 520}, {{900, 5400}, {2500, 620}, 330}, {{4600, 3700}, {1900, 900}, 460},
};

float distanceToSegment(Vec2 p, Vec2 a, Vec2 b) {
    const Vec2 ab = b - a;
    const float t = saturate(dot(p - a, ab) / dot(ab, ab));
    return length(p - a - ab * t);
}

}  // namespace

double Terrain::outerEdge(const Track& track, Side side, double s) {
    const auto columns = groundColumns(track, s);
    return side == Side::Left ? -columns.front() : columns.back();
}

float Terrain::cliffHeight(const Track& track, Side side, double s) {
    // Smooth start and end of the wall: the nearest 16 m must stay rocky.
    // The mountain side of the gallery counts as a continuation of the rock: the slope rises to its roof.
    float amount = 1;
    for (int i = -4; i <= 4; ++i) {
        const double q = s + i * 4.0;
        const BarrierKind kind = track.sideProfile(side, q).barrier;
        if (kind != BarrierKind::Rock && !(kind == BarrierKind::Gallery && side == Side::Right)) amount = std::min(amount, float(std::abs(i)) / 4.0f - 0.25f);
    }
    if (amount <= 0) return 0;
    const float u = float(s) / 34.0f, seed = side == Side::Left ? 0.0f : 57.0f;
    const float h = std::clamp(6.4f + 5.2f * gradientNoise(u, seed, 301) + 2.0f * gradientNoise(u * 3.1f, seed, 302), 2.6f, 13.0f);
    const auto inside = side == Side::Right ? float(std::min(s - Track::kGalleryFrom, Track::kGalleryTo - s)) : -100.0f;
    return lerp(h, 6.9f, smoothstep(-22.0f, 2.0f, inside)) * smoothstep(0.0f, 1.0f, amount);
}

Terrain::Terrain(const Track& track, const Vec3& sunDirection) : track_(track), sun_(sunDirection) {
    const auto count = std::size_t(track.length() / 2.0);
    Vec2 lo{1e9f, 1e9f}, hi{-1e9f, -1e9f};
    road_.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
        const double s = track.length() * double(i) / double(count);
        const TrackFrame f = track.frame(s);
        road_.push_back({f.position, f.right, s, float(outerEdge(track, Side::Left, s)), float(outerEdge(track, Side::Right, s))});
        lo = {std::min(lo.x, float(f.position.x)), std::min(lo.y, float(f.position.z))};
        hi = {std::max(hi.x, float(f.position.x)), std::max(hi.y, float(f.position.z))};
    }
    constexpr float reach = 128.0f, cell = 32.0f;
    roadOrigin_ = lo - Vec2{reach, reach};
    roadColumns_ = int((hi.x - lo.x + 2 * reach) / cell) + 1;
    roadRows_ = int((hi.y - lo.y + 2 * reach) / cell) + 1;
    roadCells_.resize(std::size_t(roadColumns_) * std::size_t(roadRows_));
    // Every cell knows all road points that can influence it.
    for (std::uint32_t i = 0; i < road_.size(); ++i) {
        const Vec2 p{float(road_[i].position.x) - roadOrigin_.x, float(road_[i].position.z) - roadOrigin_.y};
        constexpr float influence = 84.0f;
        for (int r = std::max(0, int((p.y - influence) / cell)); r <= std::min(roadRows_ - 1, int((p.y + influence) / cell)); ++r)
            for (int c = std::max(0, int((p.x - influence) / cell)); c <= std::min(roadColumns_ - 1, int((p.x + influence) / cell)); ++c)
                roadCells_[std::size_t(r) * std::size_t(roadColumns_) + std::size_t(c)].push_back(i);
    }

    coarseSize_ = int(2 * kWorldHalf / kCoarseCell) + 1;
    coarse_.resize(std::size_t(coarseSize_) * std::size_t(coarseSize_));
    parallelFor(std::size_t(coarseSize_), [&](std::size_t r) {
        for (int c = 0; c < coarseSize_; ++c)
            coarse_[r * std::size_t(coarseSize_) + std::size_t(c)] = evaluate(-kWorldHalf + float(c) * kCoarseCell, -kWorldHalf + float(r) * kCoarseCell, nullptr);
    });
    fineOrigin_ = lo - Vec2{150, 150};
    fineColumns_ = int((hi.x - lo.x + 300) / kFineCell) + 1;
    fineRows_ = int((hi.y - lo.y + 300) / kFineCell) + 1;
    fine_.resize(std::size_t(fineColumns_) * std::size_t(fineRows_));
    parallelFor(std::size_t(fineRows_), [&](std::size_t r) {
        for (int c = 0; c < fineColumns_; ++c) {
            FineNode& node = fine_[r * std::size_t(fineColumns_) + std::size_t(c)];
            node.height = evaluate(fineOrigin_.x + float(c) * kFineCell, fineOrigin_.y + float(r) * kFineCell, &node);
        }
    });
}

float Terrain::shoreDistance(float x, float z) const {
    // Irregular outline: coves and stones by the water.
    const Vec2 p{x + 14.0f * gradientNoise(x / 47.0f, z / 47.0f, 201) + 5.0f * gradientNoise(x / 15.0f, z / 15.0f, 202),
                 z + 14.0f * gradientNoise(x / 47.0f, z / 47.0f, 203) + 5.0f * gradientNoise(x / 15.0f, z / 15.0f, 204)};
    float best = 1e9f;
    bool sea = false;
    for (std::size_t i = 0; i + 1 < std::size(kCoast); ++i) {
        const Vec2 a = kCoast[i], b = kCoast[i + 1];
        best = std::min(best, distanceToSegment(p, a, b));
        // Parity of intersections with a ray towards the south: below the shore is the sea.
        if ((a.x > p.x) != (b.x > p.x)) {
            const float zAt = a.y + (p.x - a.x) / (b.x - a.x) * (b.y - a.y);
            if (zAt < p.y) sea = !sea;
        }
    }
    return sea ? -best : best;
}

float Terrain::natural(float x, float z) const {
    const float d = shoreDistance(x, z);
    float h;
    if (d < 0) {
        h = -15.0f * (1.0f - std::exp(-sq(d / 60.0f))) - 0.035f * std::min(-d, 60.0f);
    } else {
        const float n = gradientNoise(x / 60.0f, z / 60.0f, 211);
        const float cliff = 13.5f * smoothstep(5.0f + 6.0f * n, 34.0f + 16.0f * n, d) + 0.05f * std::min(d, 6.0f);
        const float inland = 0.055f * std::min(d, 900.0f);
        const float hills = (18.0f * fbm(x / 260.0f, z / 260.0f, 4, 212) + 5.0f * fbm(x / 60.0f, z / 60.0f, 4, 213)) * smoothstep(40.0f, 320.0f, d);
        const float mountainArea = smoothstep(700.0f, 2600.0f, d);
        const float mountains = mountainArea * (120.0f + 620.0f * ridged(x / 1900.0f + 3.1f, z / 1900.0f, 6, 214));
        h = cliff + inland + hills + mountains;
        // Hills that hold the composition: the eastern slope above the start and the crag inside the loop.
        h += 58.0f * smoothstep(350.0f, 640.0f, x + 18.0f * n) * smoothstep(560.0f, 330.0f, z) * smoothstep(60.0f, 220.0f, d);
        h += 20.0f * std::exp(-(sq((x + 210.0f) / 92.0f) + sq((z - 262.0f) / 46.0f))) * (1.0f + 0.35f * n);
        h += 26.0f * std::exp(-(sq((x + 330.0f) / 120.0f) + sq((z + 20.0f) / 90.0f)));
    }
    for (const Headland& land : kHeadlands) {
        const Vec2 q{(x - land.center.x) / land.radius.x, (z - land.center.y) / land.radius.y};
        const float r = length(q) + 0.18f * fbm(x / 900.0f, z / 900.0f, 3, 220);
        if (r > 1.1f) continue;
        const float rise = smoothstep(1.05f, 0.25f, r);
        const float relief = 0.35f + 0.9f * ridged(x / 1300.0f, z / 1300.0f, 5, 221) + 0.30f * (ridged(x / 470.0f, z / 470.0f, 3, 222) - 0.45f);
        h = std::max(h, -12.0f + rise * (30.0f + land.height * relief));
    }
    return h;
}

float Terrain::evaluate(float x, float z, FineNode* node) const {
    const float base = natural(x, z);
    const int c = int((x - roadOrigin_.x) / 32.0f), r = int((z - roadOrigin_.y) / 32.0f);
    if (x < roadOrigin_.x || z < roadOrigin_.y || c >= roadColumns_ || r >= roadRows_) return base;
    const auto& candidates = roadCells_[std::size_t(r) * std::size_t(roadColumns_) + std::size_t(c)];
    if (candidates.empty()) return base;

    // The verge level is gathered with distance weights: between the switchbacks the slope stays smooth.
    double weightSum = 0, heightSum = 0, nearest = 1e18;
    float bestOutside = 1e9f, bestLateral = 0;
    double bestS = 0;
    bool bestLeft = false;
    for (const std::uint32_t i : candidates) {
        const RoadPoint& p = road_[i];
        const double dx = double(x) - p.position.x, dz = double(z) - p.position.z;
        const double d2 = dx * dx + dz * dz;
        if (d2 > 84.0 * 84.0) continue;
        const double lateral = dx * p.right.x + dz * p.right.z;
        const double edge = lateral < 0 ? p.left : p.rightEdge;
        const double w = 1.0 / (d2 * d2 + 4.0);
        weightSum += w;
        heightSum += w * (p.position.y + track_.profileHeight(p.s, std::clamp(lateral, -double(p.left), double(p.rightEdge))));
        const double outside = std::sqrt(d2) - edge;
        if (d2 < nearest) {
            nearest = d2;
            bestOutside = float(outside);
            bestLateral = float(lateral);
            bestS = p.s;
            bestLeft = lateral < 0;
        }
    }
    if (weightSum <= 0) return base;
    if (node) {
        node->s = float(bestS);
        node->lateral = bestLateral;
        node->distance = bestOutside;
    }
    const float road = float(heightSum / weightSum);
    const float cliff = cliffHeight(track_, bestLeft ? Side::Left : Side::Right, bestS);
    // Under the road the terrain is sunk, at the outer verge edge it meets the verge, behind the rock it rises to its top.
    float h = road - 0.55f * smoothstep(0.6f, -0.9f, bestOutside);
    h += cliff * smoothstep(1.2f, 3.6f, bestOutside);
    const float reach = 26.0f + 0.9f * std::min(std::abs(base - road), 30.0f);
    const float start = cliff > 0.5f ? 4.0f : 1.0f;
    const float blend = smoothstep(start, start + reach, bestOutside);
    const float rough = 1.1f * fbm(x / 9.0f, z / 9.0f, 3, 231) * smoothstep(0.5f, 6.0f, bestOutside);
    return lerp(h, std::max(base, cliff > 0.5f ? h - 4.0f : -1e9f), blend) + rough;
}

float Terrain::sampleGrid(float x, float z) const {
    const float u = (x + kWorldHalf) / kCoarseCell, v = (z + kWorldHalf) / kCoarseCell;
    const int c = std::clamp(int(u), 0, coarseSize_ - 2), r = std::clamp(int(v), 0, coarseSize_ - 2);
    const float tx = saturate(u - float(c)), ty = saturate(v - float(r));
    const auto at = [&](int cx, int cy) { return coarse_[std::size_t(cy) * std::size_t(coarseSize_) + std::size_t(cx)]; };
    return lerp(lerp(at(c, r), at(c + 1, r), tx), lerp(at(c, r + 1), at(c + 1, r + 1), tx), ty);
}

float Terrain::height(float x, float z) const {
    const float u = (x - fineOrigin_.x) / kFineCell, v = (z - fineOrigin_.y) / kFineCell;
    if (u < 0 || v < 0 || u >= float(fineColumns_ - 1) || v >= float(fineRows_ - 1)) return evaluate(x, z, nullptr);
    const int c = int(u), r = int(v);
    const float tx = u - float(c), ty = v - float(r);
    const auto at = [&](int cx, int cy) { return fine_[std::size_t(cy) * std::size_t(fineColumns_) + std::size_t(cx)].height; };
    return lerp(lerp(at(c, r), at(c + 1, r), tx), lerp(at(c, r + 1), at(c + 1, r + 1), tx), ty);
}

RoadsideInfo Terrain::roadside(float x, float z) const {
    const float u = (x - fineOrigin_.x) / kFineCell + 0.5f, v = (z - fineOrigin_.y) / kFineCell + 0.5f;
    if (u < 0 || v < 0 || u >= float(fineColumns_) || v >= float(fineRows_)) return {0, 0, 1e6f};
    const FineNode& node = fine_[std::size_t(v) * std::size_t(fineColumns_) + std::size_t(u)];
    return {double(node.s), node.lateral, node.distance};
}

Vec3 Terrain::normal(float x, float z, float step) const {
    return normalize(Vec3{height(x - step, z) - height(x + step, z), 2 * step, height(x, z - step) - height(x, z + step)});
}

float Terrain::forestDensity(float x, float z) const {
    const float patches = 0.5f + 1.3f * fbm(x / 120.0f, z / 120.0f, 3, 241);
    const float d = shoreDistance(x, z);
    float density = patches * smoothstep(18.0f, 90.0f, d);
    const float h = sampleGrid(x, z);
    density *= smoothstep(620.0f, 380.0f, h);  // only grass grows higher up
    // The climb runs through dense forest, near the start the trees step back.
    density += 0.55f * std::exp(-(sq((x + 300.0f) / 170.0f) + sq((z - 170.0f) / 130.0f)));
    return saturate(density);
}

float Terrain::skyVisibility(float x, float z) const {
    const float h = height(x, z) + 0.3f;
    float open = 0;
    constexpr int directions = 12;
    for (int i = 0; i < directions; ++i) {
        const float a = 2 * kPi<float> * (float(i) + 0.5f) / directions;
        const float dx = std::cos(a), dz = std::sin(a);
        float horizon = 0;
        for (const float r : {3.0f, 8.0f, 20.0f, 55.0f, 140.0f}) {
            const float q = r < 60 ? height(x + dx * r, z + dz * r) : sampleGrid(x + dx * r, z + dz * r);
            horizon = std::max(horizon, (q - h) / std::hypot(r, q - h));
        }
        open += 1 - horizon * horizon;
    }
    return open / directions;
}

float Terrain::sunVisibility(const Vec3& p) const {
    float visible = 1;
    float step = 14;
    for (float t = 10; t < 2600; t += step, step *= 1.16f) {
        const Vec3 q = p + sun_ * t;
        const float h = t < 90 ? height(q.x, q.z) : sampleGrid(q.x, q.z);
        visible = std::min(visible, saturate(0.5f + (q.y - h) / (0.035f * t + 1.0f)));
        if (visible <= 0) return 0;
    }
    return visible;
}

void Terrain::buildMesh(MeshData& mesh, std::vector<TerrainChunk>& chunks) const {
    // The quadtree refines towards the road: 2 m at the verges, 64 m on the far mountains.
    struct Node {
        float x, z, size;
    };
    std::vector<Node> stack, leaves;
    for (int r = -4; r < 4; ++r)
        for (int c = -4; c < 4; ++c) stack.push_back({float(c) * 2048.0f, float(r) * 2048.0f, 2048.0f});
    while (!stack.empty()) {
        const Node n = stack.back();
        stack.pop_back();
        const Vec2 center{n.x + n.size / 2, n.z + n.size / 2};
        float d = 1e9f;
        for (std::size_t i = 0; i < road_.size(); i += 8) {
            const float dx = std::max(std::abs(float(road_[i].position.x) - center.x) - n.size / 2, 0.0f);
            const float dz = std::max(std::abs(float(road_[i].position.z) - center.y) - n.size / 2, 0.0f);
            d = std::min(d, std::hypot(dx, dz));
        }
        const float limit = n.size > 512 ? n.size * 1.1f : n.size > 64 ? n.size * 0.42f : -1.0f;
        if (d < limit) {
            const float h = n.size / 2;
            for (const Vec2 o : {Vec2{0, 0}, Vec2{h, 0}, Vec2{0, h}, Vec2{h, h}}) stack.push_back({n.x + o.x, n.z + o.y, h});
            continue;
        }
        leaves.push_back(n);
    }

    constexpr int cells = 32, side = cells + 1;
    constexpr std::size_t skirt = std::size_t(4 * cells);
    std::vector<std::vector<Vertex>> built(leaves.size());
    parallelFor(leaves.size(), [&](std::size_t k) {
        const Node& n = leaves[k];
        const float step = n.size / cells;
        std::vector<float> h(std::size_t((side + 2) * (side + 2)));
        const auto at = [&](int c, int r) -> float& { return h[std::size_t(r + 1) * std::size_t(side + 2) + std::size_t(c + 1)]; };
        float top = -1e9f;
        for (int r = -1; r <= side; ++r)
            for (int c = -1; c <= side; ++c) top = std::max(top, at(c, r) = height(n.x + float(c) * step, n.z + float(r) * step));
        if (top < -9.0f) return;  // the deep sea floor is not visible
        auto& out = built[k];
        out.reserve(std::size_t(side * side) + skirt);
        for (int r = 0; r < side; ++r)
            for (int c = 0; c < side; ++c) {
                const float x = n.x + float(c) * step, z = n.z + float(r) * step;
                const Vec3 p{x, at(c, r), z};
                const Vec3 normalHere = normalize(Vec3{at(c - 1, r) - at(c + 1, r), 2 * step, at(c, r - 1) - at(c, r + 1)});
                const float open = p.y > -2 ? skyVisibility(x, z) : 1.0f;
                const float sun = p.y > -2 ? sunVisibility(p + Vec3{0, 1.0f, 0}) : 1.0f;
                const RoadsideInfo road = roadside(x, z);
                const float gravel = smoothstep(2.5f, 0.2f, road.distance);
                out.push_back({p, packNormal(normalHere, 1), {forestDensity(x, z), gravel}, Color::rgb(0.35f + 0.65f * open, sun, open, 0.0f)});
            }
        // A skirt around the perimeter hides gaps between neighbouring levels.
        const auto dropped = [&](int c, int r) {
            Vertex v = out[std::size_t(r * side + c)];
            v.position.y -= step * 0.9f + 0.4f;
            out.push_back(v);
        };
        for (int i = 0; i < cells; ++i) dropped(i, 0);
        for (int i = 0; i < cells; ++i) dropped(cells, i);
        for (int i = 0; i < cells; ++i) dropped(cells - i, cells);
        for (int i = 0; i < cells; ++i) dropped(0, cells - i);
    });

    for (std::vector<Vertex>& vertices : built) {
        if (vertices.empty()) continue;
        const auto base = std::uint32_t(mesh.vertices.size());
        TerrainChunk chunk;
        for (const Vertex& v : vertices) chunk.bounds.add(v.position);
        mesh.vertices.insert(mesh.vertices.end(), vertices.begin(), vertices.end());
        for (int lod = 0; lod < 3; ++lod) {
            const int stride = 1 << lod;
            chunk.firstIndex[lod] = std::uint32_t(mesh.indices.size());
            const auto id = [&](int c, int r) { return base + std::uint32_t(r * side + c); };
            for (int r = 0; r < cells; r += stride)
                for (int c = 0; c < cells; c += stride) {
                    const std::uint32_t a = id(c, r), b = id(c + stride, r), d = id(c, r + stride), e = id(c + stride, r + stride);
                    mesh.indices.insert(mesh.indices.end(), {a, d, e, a, e, b});
                }
            const std::uint32_t ring = base + std::uint32_t(side * side);
            const auto edge = [&](int i) {
                i %= 4 * cells;
                const int k = i % cells;
                switch (i / cells) {
                    case 0: return id(k, 0);
                    case 1: return id(cells, k);
                    case 2: return id(cells - k, cells);
                    default: return id(0, cells - k);
                }
            };
            for (int i = 0; i < 4 * cells; i += stride) {
                const std::uint32_t a = edge(i), b = edge(i + stride), c = ring + std::uint32_t(i), d = ring + std::uint32_t((i + stride) % (4 * cells));
                mesh.indices.insert(mesh.indices.end(), {a, b, d, a, d, c});
            }
            chunk.indexCount[lod] = std::uint32_t(mesh.indices.size()) - chunk.firstIndex[lod];
        }
        chunks.push_back(chunk);
    }
}

std::vector<float> Terrain::heightMap(std::uint32_t size) const {
    std::vector<float> out(std::size_t(size) * size);
    parallelFor(size, [&](std::size_t r) {
        for (std::uint32_t c = 0; c < size; ++c) {
            const float x = (float(c) + 0.5f) / float(size) * 4096.0f - 2048.0f, z = (float(r) + 0.5f) / float(size) * 4096.0f - 2048.0f;
            out[r * size + c] = height(x, z);
        }
    });
    return out;
}

}  // namespace kromka
