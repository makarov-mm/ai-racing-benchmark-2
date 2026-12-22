#include "world/mesh.hpp"

namespace kromka {

Aabb MeshData::bounds() const {
    Aabb box;
    for (const Vertex& v : vertices) box.add(v.position);
    return box;
}

void MeshData::append(const MeshData& other) {
    const auto base = std::uint32_t(vertices.size());
    vertices.insert(vertices.end(), other.vertices.begin(), other.vertices.end());
    indices.reserve(indices.size() + other.indices.size());
    for (const std::uint32_t i : other.indices) indices.push_back(i + base);
}

void MeshBuilder::quad(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d) {
    quad(a, b, c, d, {0, 0}, {distance(a, b), distance(a, d)});
}

void MeshBuilder::quad(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d, Vec2 uvMin, Vec2 uvMax) {
    const Vec3 n = normalize(cross(c - a, d - b));
    const std::uint32_t i = vertex(a, n, uvMin);
    vertex(b, n, {uvMax.x, uvMin.y});
    vertex(c, n, uvMax);
    vertex(d, n, {uvMin.x, uvMax.y});
    triangle(i, i + 1, i + 2);
    triangle(i, i + 2, i + 3);
}

void MeshBuilder::box(const Vec3& c, const Vec3& h) {
    const auto p = [&](float x, float y, float z) { return c + Vec3{x * h.x, y * h.y, z * h.z}; };
    quad(p(-1, -1, 1), p(1, -1, 1), p(1, 1, 1), p(-1, 1, 1));
    quad(p(1, -1, -1), p(-1, -1, -1), p(-1, 1, -1), p(1, 1, -1));
    quad(p(1, -1, 1), p(1, -1, -1), p(1, 1, -1), p(1, 1, 1));
    quad(p(-1, -1, -1), p(-1, -1, 1), p(-1, 1, 1), p(-1, 1, -1));
    quad(p(-1, 1, 1), p(1, 1, 1), p(1, 1, -1), p(-1, 1, -1));
    quad(p(-1, -1, -1), p(1, -1, -1), p(1, -1, 1), p(-1, -1, 1));
}

void MeshBuilder::beveledBox(const Vec3& c, const Vec3& h, float bevel) {
    // Faces, chamfers along the edges and corner triangles: an edge catches light instead of breaking sharply.
    bevel = std::min({bevel, h.x, h.y, h.z});
    const Vec3 in = h - Vec3{bevel, bevel, bevel};
    for (int axis = 0; axis < 3; ++axis) {
        const int u = (axis + 1) % 3, v = (axis + 2) % 3;
        for (const float side : {-1.0f, 1.0f}) {
            const auto p = [&](float a, float b) {
                Vec3 q;
                q[std::size_t(axis)] = side * h[std::size_t(axis)];
                q[std::size_t(u)] = a * in[std::size_t(u)];
                q[std::size_t(v)] = b * in[std::size_t(v)];
                return c + q;
            };
            if (side > 0) quad(p(-1, -1), p(1, -1), p(1, 1), p(-1, 1));
            else quad(p(-1, 1), p(1, 1), p(1, -1), p(-1, -1));
        }
        // Chamfers along the given axis.
        for (const float a : {-1.0f, 1.0f})
            for (const float b : {-1.0f, 1.0f}) {
                const auto p = [&](float along, bool first) {
                    Vec3 q;
                    q[std::size_t(axis)] = along * in[std::size_t(axis)];
                    q[std::size_t(u)] = a * (first ? h : in)[std::size_t(u)];
                    q[std::size_t(v)] = b * (first ? in : h)[std::size_t(v)];
                    return c + q;
                };
                if (a * b > 0) quad(p(-1, true), p(1, true), p(1, false), p(-1, false));
                else quad(p(-1, false), p(1, false), p(1, true), p(-1, true));
            }
    }
    for (int corner = 0; corner < 8; ++corner) {
        const Vec3 s{corner & 1 ? 1.0f : -1.0f, corner & 2 ? 1.0f : -1.0f, corner & 4 ? 1.0f : -1.0f};
        const Vec3 x = c + Vec3{s.x * h.x, s.y * in.y, s.z * in.z}, y = c + Vec3{s.x * in.x, s.y * h.y, s.z * in.z}, z = c + Vec3{s.x * in.x, s.y * in.y, s.z * h.z};
        const Vec3 n = normalize(s);
        const std::uint32_t i = vertex(x, n, {}), j = vertex(y, n, {}), k = vertex(z, n, {});
        if (s.x * s.y * s.z > 0) triangle(i, j, k);
        else triangle(i, k, j);
    }
}

void MeshBuilder::fan(std::span<const Vec3> ring, const Vec3& normal) {
    if (ring.size() < 3) return;
    const std::uint32_t first = vertex(ring[0], normal, {ring[0].x, ring[0].z});
    for (std::size_t i = 1; i < ring.size(); ++i) vertex(ring[i], normal, {ring[i].x, ring[i].z});
    for (std::uint32_t i = 1; i + 1 < ring.size(); ++i) {
        const Vec3 face = cross(ring[i] - ring[0], ring[i + 1] - ring[0]);
        if (dot(face, normal) >= 0) triangle(first, first + i, first + i + 1);
        else triangle(first, first + i + 1, first + i);
    }
}

namespace {
void perpendicularBasis(const Vec3& axis, Vec3& u, Vec3& v) {
    const Vec3 hint = std::abs(axis.y) < 0.95f ? Vec3{0, 1, 0} : Vec3{1, 0, 0};
    u = normalize(cross(hint, axis));
    v = cross(axis, u);
}
}  // namespace

void MeshBuilder::cylinder(const Vec3& from, const Vec3& to, float r0, float r1, int segments, bool caps) {
    const Vec3 delta = to - from;
    const float len = length(delta);
    if (len <= 0) return;
    const Vec3 axis = delta / len;
    Vec3 u, v;
    perpendicularBasis(axis, u, v);
    const float slope = (r0 - r1) / len;
    const auto base = std::uint32_t(mesh.vertices.size());
    std::vector<Vec3> bottom, top;
    for (int i = 0; i <= segments; ++i) {
        const float a = 2 * kPi<float> * float(i) / float(segments);
        const Vec3 radial = u * std::cos(a) + v * std::sin(a);
        const Vec3 n = normalize(radial + axis * slope);
        const float around = a * std::max(r0, r1);
        vertex(from + radial * r0, n, {around, 0});
        vertex(to + radial * r1, n, {around, len});
        if (i < segments) {
            bottom.push_back(from + radial * r0);
            top.push_back(to + radial * r1);
        }
    }
    for (int i = 0; i < segments; ++i) {
        const std::uint32_t k = base + std::uint32_t(i) * 2;
        triangle(k, k + 2, k + 3);
        triangle(k, k + 3, k + 1);
    }
    if (!caps) return;
    if (r0 > 0) fan(bottom, -axis);
    if (r1 > 0) fan(top, axis);
}

void MeshBuilder::tube(std::span<const Vec3> path, float radius, int segments) {
    if (path.size() < 2) return;
    const auto base = std::uint32_t(mesh.vertices.size());
    float along = 0;
    Vec3 u, v;
    for (std::size_t k = 0; k < path.size(); ++k) {
        const Vec3 tangent = normalize(path[std::min(k + 1, path.size() - 1)] - path[k > 0 ? k - 1 : 0]);
        if (k == 0) perpendicularBasis(tangent, u, v);
        else {
            // Parallel transport of the frame keeps the tube from twisting.
            u = normalize(rejectFrom(u, tangent));
            v = cross(tangent, u);
            along += distance(path[k], path[k - 1]);
        }
        for (int i = 0; i <= segments; ++i) {
            const float a = 2 * kPi<float> * float(i) / float(segments);
            const Vec3 n = u * std::cos(a) + v * std::sin(a);
            vertex(path[k] + n * radius, n, {a * radius, along});
        }
    }
    const auto stride = std::uint32_t(segments + 1);
    for (std::uint32_t k = 0; k + 1 < path.size(); ++k)
        for (std::uint32_t i = 0; i < std::uint32_t(segments); ++i) {
            const std::uint32_t a = base + k * stride + i;
            triangle(a, a + 1, a + stride + 1);
            triangle(a, a + stride + 1, a + stride);
        }
}

void MeshBuilder::lathe(std::span<const Vec2> profile, int segments, float creaseAngle) {
    // The profile runs from bottom to top along the outside, the normal points outwards.
    const auto segmentNormal = [&](std::size_t i) {
        const Vec2 d = normalize(profile[i + 1] - profile[i]);
        return Vec2{d.y, -d.x};
    };
    float along = 0;
    for (std::size_t s = 0; s + 1 < profile.size(); ++s) {
        const Vec2 n = segmentNormal(s);
        const auto soften = [&](std::size_t other) {
            const Vec2 m = segmentNormal(other);
            return dot(n, m) > std::cos(creaseAngle) ? normalize(n + m) : n;
        };
        const Vec2 n0 = s > 0 ? soften(s - 1) : n, n1 = s + 2 < profile.size() ? soften(s + 1) : n;
        const float len = length(profile[s + 1] - profile[s]);
        const auto base = std::uint32_t(mesh.vertices.size());
        for (int i = 0; i <= segments; ++i) {
            const float a = 2 * kPi<float> * float(i) / float(segments), ca = std::cos(a), sa = std::sin(a);
            const float around = a * std::max(profile[s].x, profile[s + 1].x);
            vertex({profile[s].x * ca, profile[s].y, -profile[s].x * sa}, {n0.x * ca, n0.y, -n0.x * sa}, {around, along});
            vertex({profile[s + 1].x * ca, profile[s + 1].y, -profile[s + 1].x * sa}, {n1.x * ca, n1.y, -n1.x * sa}, {around, along + len});
        }
        for (int i = 0; i < segments; ++i) {
            const std::uint32_t k = base + std::uint32_t(i) * 2;
            if (profile[s].x > 1e-5f) triangle(k, k + 2, k + 3);
            if (profile[s + 1].x > 1e-5f) triangle(k, k + 3, k + 1);
        }
        along += len;
    }
}

void MeshBuilder::loft(const std::vector<std::vector<Vec3>>& rings, bool closed, bool caps, float creaseAngle) {
    if (rings.size() < 2) return;
    const std::size_t n = rings.front().size(), edges = closed ? n : n - 1;
    // Face normal in every section, then smoothing between neighbouring faces where the break is soft.
    std::vector<std::vector<Vec3>> normal(edges, std::vector<Vec3>(rings.size()));
    for (std::size_t e = 0; e < edges; ++e)
        for (std::size_t r = 0; r + 1 < rings.size(); ++r) {
            const Vec3 a = rings[r][e], b = rings[r][(e + 1) % n], c = rings[r + 1][(e + 1) % n], d = rings[r + 1][e];
            const Vec3 f = normalize(cross(c - a, d - b));
            normal[e][r] += f;
            normal[e][r + 1] += f;
        }
    for (auto& row : normal)
        for (Vec3& v : row) v = normalize(v);
    float across = 0;
    for (std::size_t e = 0; e < edges; ++e) {
        const auto neighbour = [&](std::size_t r, bool next) -> Vec3 {
            if (!closed && ((next && e + 1 == edges) || (!next && e == 0))) return normal[e][r];
            const Vec3 other = normal[next ? (e + 1) % edges : (e + edges - 1) % edges][r];
            return dot(other, normal[e][r]) > std::cos(creaseAngle) ? normalize(other + normal[e][r]) : normal[e][r];
        };
        std::uint32_t first = 0;
        float along = 0;
        const float width = distance(rings[0][e], rings[0][(e + 1) % n]);  // texture coordinates in metres
        for (std::size_t r = 0; r < rings.size(); ++r) {
            if (r > 0) along += distance(rings[r][e], rings[r - 1][e]);
            const std::uint32_t id = vertex(rings[r][e], neighbour(r, false), {across, along});
            vertex(rings[r][(e + 1) % n], neighbour(r, true), {across + width, along});
            if (r == 0) first = id;
        }
        across += width;
        for (std::uint32_t r = 0; r + 1 < rings.size(); ++r) {
            const std::uint32_t a = first + r * 2;
            triangle(a, a + 1, a + 3);
            triangle(a, a + 3, a + 2);
        }
    }
    if (!caps) return;
    for (const bool last : {false, true}) {
        const std::vector<Vec3>& ring = last ? rings.back() : rings.front();
        Vec3 center, area;
        for (const Vec3& p : ring) center += p / float(n);
        for (std::size_t i = 0; i < n; ++i) area += cross(ring[i] - center, ring[(i + 1) % n] - center);
        const Vec3 cap = normalize(last ? area : -area);
        const std::uint32_t c = vertex(center, cap, {});
        for (const Vec3& p : ring) vertex(p, cap, {});
        for (std::uint32_t i = 0; i < n; ++i) {
            const std::uint32_t a = c + 1 + i, b = c + 1 + (i + 1) % std::uint32_t(n);
            if (last) triangle(c, a, b);
            else triangle(c, b, a);
        }
    }
}

}  // namespace kromka
