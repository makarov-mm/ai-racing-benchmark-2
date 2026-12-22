#include "track/collision_world.hpp"

#include <utility>

namespace kromka {

CollisionWorld::CollisionWorld(const Track& track) : track_(&track), water_(track), ground_(buildGroundMesh(track)), walls_(buildWalls(track)) { buildIndices(); }

CollisionWorld::CollisionWorld(GroundMesh ground, std::vector<WallSegment> walls, double uniformWetness)
    : CollisionWorld(std::move(ground), std::move(walls), [uniformWetness](double, double) { return WaterSample{0.001 * uniformWetness, uniformWetness}; }) {}

CollisionWorld::CollisionWorld(GroundMesh ground, std::vector<WallSegment> walls, WaterFunction water)
    : waterFunction_(std::move(water)), ground_(std::move(ground)), walls_(std::move(walls)) {
    buildIndices();
}

void CollisionWorld::buildIndices() {
    std::vector<Rect> rects;
    rects.reserve(ground_.triangles.size());
    for (const GroundTriangle& t : ground_.triangles) {
        Aabb box;
        for (const std::uint32_t i : t.index) box.add(ground_.vertices[i].position);
        rects.push_back({{double(box.lo.x), double(box.lo.z)}, {double(box.hi.x), double(box.hi.z)}});
    }
    triangleIndex_ = buildIndex(rects, 3.0);
    rects.clear();
    for (const WallSegment& w : walls_)
        rects.push_back({{std::min(w.a.x, w.b.x), std::min(w.a.y, w.b.y)}, {std::max(w.a.x, w.b.x), std::max(w.a.y, w.b.y)}});
    wallIndex_ = buildIndex(rects, 8.0);
}

CollisionWorld::CellIndex CollisionWorld::buildIndex(std::span<const Rect> rects, double cellSize) {
    CellIndex index;
    index.cellSize = cellSize;
    if (rects.empty()) {
        index.columns = index.rows = 1;
        index.offsets.assign(2, 0);
        return index;
    }
    DVec2 lo{1e30, 1e30}, hi{-1e30, -1e30};
    for (const Rect& r : rects) {
        lo = {std::min(lo.x, r.lo.x), std::min(lo.y, r.lo.y)};
        hi = {std::max(hi.x, r.hi.x), std::max(hi.y, r.hi.y)};
    }
    index.origin = lo;
    index.columns = int((hi.x - lo.x) / cellSize) + 1;
    index.rows = int((hi.y - lo.y) / cellSize) + 1;
    index.offsets.assign(std::size_t(index.columns) * std::size_t(index.rows) + 1, 0);

    const auto forEachCell = [&](const Rect& r, auto&& visit) {
        for (int cy = index.row(r.lo.y); cy <= index.row(r.hi.y); ++cy)
            for (int cx = index.column(r.lo.x); cx <= index.column(r.hi.x); ++cx)
                visit(std::size_t(cy) * std::size_t(index.columns) + std::size_t(cx));
    };
    for (const Rect& r : rects) forEachCell(r, [&](std::size_t c) { ++index.offsets[c + 1]; });
    for (std::size_t i = 1; i < index.offsets.size(); ++i) index.offsets[i] += index.offsets[i - 1];
    index.items.resize(index.offsets.back());
    std::vector<std::uint32_t> cursor(index.offsets.begin(), index.offsets.end() - 1);
    for (std::uint32_t i = 0; i < rects.size(); ++i) forEachCell(rects[i], [&](std::size_t c) { index.items[cursor[c]++] = i; });
    return index;
}

std::optional<GroundHit> CollisionWorld::raycast(const DVec3& origin, const DVec3& direction, double maxDistance) const {
    const DVec3 end = origin + direction * maxDistance;
    const int cx0 = triangleIndex_.column(std::min(origin.x, end.x)), cx1 = triangleIndex_.column(std::max(origin.x, end.x));
    const int cy0 = triangleIndex_.row(std::min(origin.z, end.z)), cy1 = triangleIndex_.row(std::max(origin.z, end.z));

    double best = maxDistance;
    const GroundTriangle* hit = nullptr;
    for (int cy = cy0; cy <= cy1; ++cy) {
        for (int cx = cx0; cx <= cx1; ++cx) {
            for (const std::uint32_t i : triangleIndex_.cell(cx, cy)) {
                const GroundTriangle& t = ground_.triangles[i];
                const double d = rayTriangle(origin, direction, toDouble(ground_.vertices[t.index[0]].position),
                                             toDouble(ground_.vertices[t.index[1]].position), toDouble(ground_.vertices[t.index[2]].position));
                if (d >= 0 && d < best) {
                    best = d;
                    hit = &t;
                }
            }
        }
    }
    if (!hit) return std::nullopt;

    const GroundVertex &a = ground_.vertices[hit->index[0]], &b = ground_.vertices[hit->index[1]], &c = ground_.vertices[hit->index[2]];
    const DVec3 pa = toDouble(a.position), e1 = toDouble(b.position) - pa, e2 = toDouble(c.position) - pa;
    GroundHit out;
    out.distance = best;
    out.point = origin + direction * best;
    out.normal = normalize(cross(e1, e2));
    if (out.normal.y < 0) out.normal = -out.normal;
    // Barycentric coordinates give the road coordinates of the contact point.
    const DVec3 d = out.point - pa;
    const double d11 = dot(e1, e1), d12 = dot(e1, e2), d22 = dot(e2, e2), dp1 = dot(d, e1), dp2 = dot(d, e2);
    const double det = d11 * d22 - d12 * d12;
    const double u = (d22 * dp1 - d12 * dp2) / det, v = (d11 * dp2 - d12 * dp1) / det;
    out.s = double(a.s) + u * double(b.s - a.s) + v * double(c.s - a.s);
    out.lateral = double(a.lateral) + u * double(b.lateral - a.lateral) + v * double(c.lateral - a.lateral);
    out.surface = hit->surface;
    if (track_) out.s = wrap(out.s, track_->length());
    out.water = waterAt(out.s, out.lateral);
    return out;
}

void CollisionWorld::collectWalls(DVec2 center, double radius, std::vector<std::uint32_t>& out) const {
    out.clear();
    for (int cy = wallIndex_.row(center.y - radius); cy <= wallIndex_.row(center.y + radius); ++cy)
        for (int cx = wallIndex_.column(center.x - radius); cx <= wallIndex_.column(center.x + radius); ++cx)
            for (const std::uint32_t i : wallIndex_.cell(cx, cy))
                if (std::ranges::find(out, i) == out.end()) out.push_back(i);
}

}  // namespace kromka
