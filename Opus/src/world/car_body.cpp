// Body panels: a grid over the sections, exact cuts along part outlines, seams, flanges and recesses.
#include <unordered_map>

#include "core/parallel.hpp"
#include "world/car_parts.hpp"

namespace kromka {
namespace {

struct Point {
    DVec2 uv;
    DVec3 p, n;
    float ao{1};
};

class BodyPanels {
public:
    BodyPanels(const CarShape& shape, double side, MeshDetail detail) : shape_(shape), design_(shape.design()), side_(side), fine_(detail == MeshDetail::Fine) {
        buildGrid();
        defineFeatures();
        for (const Feature& f : cuts_) split(f);
        parallelFor(points_.size(), [&](std::size_t i) {
            Point& q = points_[i];
            q.n = shape_.normal(q.p);
            q.ao = float(shape_.occlusion(q.p, q.n));
            if (q.n.y < -0.3) q.ao *= float(lerp(1.0, 0.35, saturate((-0.3 - q.n.y) / 0.6)));
        }, 256);
        classify();
    }

    void emit(CarMeshes& out) {
        MeshData& body = out.body;
        const Color black = carColor(CarMaterial::GlossBlack), plastic = carColor(CarMaterial::Plastic), dark = carColor(CarMaterial::Cabin);
        for (const Region r : {Region::Paint, Region::Trim, Region::Skirt, Region::Splitter, Region::Cowl, Region::Underbody}) surface(body, r, colorOf(r), 0);

        const DVec3 inward{-1, 0, 0};
        recess(body, Region::Removed, {0.007, 0.055, inward, {}, {}, 0.12f});
        if (fine_) recess(body, Region::Seam, {0.0011, 0.008, {}, dark, dark, 0.08f, 0.5f, dark});
        recess(body, Region::Glass, {0.0022, 0.030, {}, plastic, {}, 0.30f, 0.4f, plastic});
        surface(out.glass, Region::Glass, Color::rgb(0.30f, 0, 0, 0.42f), 0.003);
        recess(body, Region::Headlight, {0.0030, 0.085, normalize(DVec3{-0.22, -0.10, 0.95}), black, black, 0.35f});
        surface(out.glass, Region::Headlight, Color::rgb(0.02f, 0, 0, 0.05f), 0.003);
        recess(body, Region::TailLight, {0.0030, 0.050, normalize(DVec3{-0.35, 0, -0.90}), black, black, 0.35f});
        surface(out.glass, Region::TailLight, Color::rgb(0.10f, 0, 0, 0.30f), 0.003);
        recess(body, Region::ReverseLamp, {0.0025, 0.012, {}, black, carColor(CarMaterial::ReverseLamp), 0.7f});
        recess(body, Region::Intake, {0.0080, 0.110, DVec3{0, 0, 1}, plastic, dark, 0.05f});
        recess(body, Region::Vent, {0.0050, 0.040, normalize(DVec3{-0.8, 0, 0.6}), black, dark, 0.10f});
        recess(body, Region::Plate, {0.0060, 0.020, DVec3{0, 0, -1}, {}, plastic, 0.6f});
        recess(body, Region::Insert, {0.0050, 0.030, normalize(DVec3{0, 0.2, -1}), plastic, plastic, 0.55f});
        lining(out.interior);
    }

private:
    static constexpr double kSeam = 0.0042;       // half of the gap between panels
    static constexpr std::uint8_t kNoArea = 255;

    void buildGrid() {
        std::vector<double> angles, along;
        const int low = fine_ ? 14 : 5, high = fine_ ? 104 : 34, ends = fine_ ? 46 : 16, middle = fine_ ? 136 : 48;
        for (int i = 0; i < low; ++i) angles.push_back(lerp(-90.0, -34.0, double(i) / low));
        for (int i = 0; i <= high; ++i) angles.push_back(lerp(-34.0, 90.0, double(i) / high));
        for (int i = 0; i < ends; ++i) along.push_back(1 - std::pow(1 - double(i) / ends, 1.15));  // vertices are sparser near the nose: the fan pole is there
        for (int i = 0; i < middle; ++i) along.push_back(1 + double(i) / middle);
        for (int i = 0; i <= ends; ++i) along.push_back(2 + std::pow(double(i) / ends, 1.15));
        const std::size_t columns = angles.size();
        points_.resize(columns * along.size());
        parallelFor(along.size(), [&](std::size_t r) {
            for (std::size_t c = 0; c < columns; ++c) {
                Point& q = points_[r * columns + c];
                q.uv = {radians(angles[c]), along[r]};
                q.p = shape_.surface(q.uv);
            }
        });
        for (std::uint32_t r = 0; r + 1 < along.size(); ++r)
            for (std::uint32_t c = 0; c + 1 < columns; ++c) {
                const auto n = std::uint32_t(columns);
                const std::uint32_t a = r * n + c, b = a + 1, d = a + n, e = d + 1;
                if (r > 0) triangles_.push_back({a, b, e});               // one side is degenerate at the fan poles
                if (r + 2 < along.size()) triangles_.push_back({a, e, d});
            }
    }

    void defineFeatures() {
        const CarShape& s = shape_;
        const auto cut = [&](Feature f) { cuts_.push_back(std::move(f)); };
        // The edge fillets at the ends are narrower than the grid step: vertex rows along the edge itself keep the highlight even.
        if (fine_) {
            for (const double row : {-3.4, -1.5, 0.0, 1.5, 3.4}) cut([&s, row](const DVec3& p) { return s.tailEdge(p) - row; });
            for (const double row : {-2.4, 0.0, 2.4}) cut([&s, row](const DVec3& p) { return s.noseEdge(p) - row; });
        } else {
            cut([&s](const DVec3& p) { return s.tailEdge(p); });
        }
        cut([&s](const DVec3& p) { return s.arch(p); });
        std::vector<Feature> panes;
        for (const Area& a : design_.areas)
            if (a.region == Region::Glass) panes.push_back(a.edge);
        glass_ = unionOf(std::move(panes));
        cut(glass_);
        cut([this](const DVec3& p) { return glass_(p) + design_.glassTrim; });
        if (design_.glassSplit) cut(design_.glassSplit);
        for (const Area& a : design_.areas)
            if (a.region != Region::Glass) cut(a.edge);
        if (!fine_) return;  // panel gaps are thinner than a pixel at a distance
        for (const SeamLine& seam : design_.seams) {
            if (seam.rightOnly && side_ < 0) continue;
            cut([&seam](const DVec3& p) { return seam.edge(p) - kSeam; });
            cut([&seam](const DVec3& p) { return seam.edge(p) + kSeam; });
            seams_.push_back(&seam.edge);
        }
    }

    // Cuts triangles exactly along the zero line; new vertices land on the surface.
    void split(const Feature& f) {
        std::vector<double> value(points_.size());
        parallelFor(points_.size(), [&](std::size_t i) { value[i] = f(points_[i].p); }, 1024);
        const auto sign = [&](std::uint32_t i) { return std::abs(value[i]) < 2e-6 ? 0 : value[i] > 0 ? 1 : -1; };
        std::unordered_map<std::uint64_t, std::uint32_t> middle;
        const auto crossing = [&](std::uint32_t a, std::uint32_t b) {
            if (a > b) std::swap(a, b);
            const auto [it, fresh] = middle.try_emplace((std::uint64_t(a) << 32) | b, 0u);
            if (!fresh) return it->second;
            double lo = 0, hi = 1, fLo = value[a], fHi = value[b];
            Point q;
            for (int i = 0; i < 5; ++i) {
                const double t = std::clamp((lo * fHi - hi * fLo) / (fHi - fLo), 0.0, 1.0);
                q.uv = lerp(points_[a].uv, points_[b].uv, t);
                q.p = shape_.surface(q.uv);
                const double v = f(q.p);
                if (std::abs(v) < 1e-6) break;
                if ((v < 0) == (fLo < 0)) {
                    lo = t;
                    fLo = v;
                } else {
                    hi = t;
                    fHi = v;
                }
            }
            it->second = std::uint32_t(points_.size());
            points_.push_back(q);
            value.push_back(0);
            return it->second;
        };
        const std::size_t count = triangles_.size();
        for (std::size_t t = 0; t < count; ++t) {
            std::array<std::uint32_t, 3> v = triangles_[t];
            const int s0 = sign(v[0]), s1 = sign(v[1]), s2 = sign(v[2]);
            if (s0 * s1 >= 0 && s1 * s2 >= 0 && s2 * s0 >= 0) continue;
            // Rotate so that edge 0-1 is the crossed one.
            if (s0 * s1 >= 0) v = s1 * s2 < 0 ? std::array{v[1], v[2], v[0]} : std::array{v[2], v[0], v[1]};
            const std::uint32_t m = crossing(v[0], v[1]);
            const int a = sign(v[0]), c = sign(v[2]);
            if (c == 0) {
                triangles_[t] = {v[0], m, v[2]};
                triangles_.push_back({m, v[1], v[2]});
            } else if (c == a) {
                const std::uint32_t k = crossing(v[1], v[2]);
                triangles_[t] = {m, v[1], k};
                triangles_.push_back({v[0], m, k});
                triangles_.push_back({v[0], k, v[2]});
            } else {
                const std::uint32_t k = crossing(v[2], v[0]);
                triangles_[t] = {v[0], m, k};
                triangles_.push_back({m, v[1], v[2]});
                triangles_.push_back({m, v[2], k});
            }
        }
    }

    void classify() {
        regions_.resize(triangles_.size());
        areaOf_.resize(triangles_.size(), kNoArea);
        parallelFor(triangles_.size(), [&](std::size_t t) {
            const Point &a = points_[triangles_[t][0]], &b = points_[triangles_[t][1]], &c = points_[triangles_[t][2]];
            // Vertices on the cut line yield zero, so the sign of the sum decides the side reliably.
            const auto inside = [&](const auto& f) { return f(a.p) + f(b.p) + f(c.p) < 0; };
            const DVec3 n = a.n + b.n + c.n;
            if (inside([&](const DVec3& p) { return shape_.arch(p); })) {
                regions_[t] = Region::Removed;
                return;
            }
            if (n.y < -2.4 && a.p.y < 0.36) {
                regions_[t] = Region::Underbody;
                return;
            }
            Region r = Region::Paint;
            for (std::size_t i = 0; i < design_.areas.size(); ++i) {
                const Area& area = design_.areas[i];
                if (!inside(area.edge)) continue;
                r = area.region;
                if (area.recess) areaOf_[t] = std::uint8_t(i);
                break;
            }
            if (r == Region::Glass && (!inside([&](const DVec3& p) { return glass_(p) + design_.glassTrim; }) || (design_.glassSplit && inside(design_.glassSplit)))) r = Region::Trim;
            if (r == Region::Paint)
                for (const Feature* f : seams_)
                    if (inside([&](const DVec3& p) { return (*f)(p) - kSeam; }) && !inside([&](const DVec3& p) { return (*f)(p) + kSeam; })) r = Region::Seam;
            regions_[t] = r;
        }, 256);
    }

    Color colorOf(Region r) const {
        switch (r) {
            case Region::Trim: return carColor(CarMaterial::GlossBlack);
            case Region::Skirt: case Region::Splitter: case Region::Insert: return carColor(CarMaterial::Plastic, {0.9f, 0.9f, 0.95f});
            case Region::Cowl: case Region::Underbody: return carColor(CarMaterial::Plastic, {0.6f, 0.6f, 0.6f});
            default: return carColor(CarMaterial::Paint, design_.paint);
        }
    }

    std::uint32_t push(MeshData& mesh, const DVec3& p, const DVec3& n, float ao, Vec2 uv, Color color) const {
        mesh.vertices.push_back({{float(side_ * p.x), float(p.y - design_.centerHeight), float(p.z)}, packNormal({float(side_ * n.x), float(n.y), float(n.z)}, ao), uv, color});
        return std::uint32_t(mesh.vertices.size() - 1);
    }
    void face(MeshData& mesh, std::uint32_t a, std::uint32_t b, std::uint32_t c) const {
        if (side_ > 0) mesh.indices.insert(mesh.indices.end(), {a, b, c});
        else mesh.indices.insert(mesh.indices.end(), {a, c, b});
    }

    // Copy of a surface patch, recessed when needed.
    template <class Predicate>
    void copy(MeshData& mesh, const Predicate& selected, Color color, double depth, const std::optional<DVec3>& direction, float light, bool reversed = false) const {
        std::unordered_map<std::uint32_t, std::uint32_t> ids;
        for (std::size_t t = 0; t < triangles_.size(); ++t) {
            if (!selected(t)) continue;
            std::array<std::uint32_t, 3> id{};
            for (std::size_t k = 0; k < 3; ++k) {
                const std::uint32_t i = triangles_[t][k];
                const auto [it, fresh] = ids.try_emplace(i, 0u);
                if (fresh) {
                    const Point& q = points_[i];
                    const DVec3 offset = direction ? *direction * depth : q.n * -depth;
                    it->second = push(mesh, q.p + offset, reversed ? -q.n : q.n, q.ao * light, {float(q.p.x), float(q.p.z)}, color);
                }
                id[k] = it->second;
            }
            if (reversed) std::swap(id[1], id[2]);
            face(mesh, id[0], id[1], id[2]);
        }
    }
    void surface(MeshData& mesh, Region region, Color color, double depth) const {
        copy(mesh, [&](std::size_t t) { return regions_[t] == region; }, color, depth, std::nullopt, 1.0f);
    }

    // Areas with a recess of their own are built one by one, the rest of the region together.
    void recess(MeshData& mesh, Region region, const Recess& usual) const {
        recess(mesh, [&](std::size_t t) { return regions_[t] == region && areaOf_[t] == kNoArea; }, usual);
        for (std::size_t i = 0; i < design_.areas.size(); ++i)
            if (design_.areas[i].region == region && design_.areas[i].recess)
                recess(mesh, [&](std::size_t t) { return regions_[t] == region && areaOf_[t] == i; }, *design_.areas[i].recess);
    }

    template <class Predicate>
    void recess(MeshData& mesh, const Predicate& selected, const Recess& style) const {
        std::unordered_map<std::uint64_t, std::uint8_t> insideEdges;
        const auto key = [](std::uint32_t a, std::uint32_t b) { return (std::uint64_t(a) << 32) | b; };
        for (std::size_t t = 0; t < triangles_.size(); ++t)
            if (selected(t))
                for (std::size_t k = 0; k < 3; ++k) insideEdges[key(triangles_[t][k], triangles_[t][(k + 1) % 3])] = 1;
        struct Edge {
            std::uint32_t a, b;
            Color color;
        };
        std::vector<Edge> edges;
        std::unordered_map<std::uint32_t, DVec3> across;  // direction into the opening within the tangent plane
        for (std::size_t t = 0; t < triangles_.size(); ++t) {
            if (selected(t) || regions_[t] == Region::Removed) continue;
            for (std::size_t k = 0; k < 3; ++k) {
                const std::uint32_t a = triangles_[t][k], b = triangles_[t][(k + 1) % 3];
                if (!insideEdges.contains(key(b, a))) continue;
                edges.push_back({a, b, colorOf(regions_[t])});
                const DVec3 along = points_[b].p - points_[a].p;
                across[a] += cross(along, points_[a].n);
                across[b] += cross(along, points_[b].n);
            }
        }
        const double r = style.roll, half = std::sqrt(0.5);
        for (const Edge& e : edges) {
            std::array<std::array<std::uint32_t, 2>, 5> ring{};
            for (std::size_t side = 0; side < 2; ++side) {
                const std::uint32_t i = side == 0 ? e.a : e.b;
                const Point& q = points_[i];
                const DVec3 c = normalize(rejectFrom(across.at(i), q.n));
                const DVec3 into = style.direction.value_or(-q.n);
                const DVec3 wallNormal = normalize(rejectFrom(c, into));
                const Color wall = style.wall.value_or(e.color), edge = style.edge.value_or(e.color);
                const float ao = q.ao;
                ring[0][side] = push(mesh, q.p, q.n, ao, {}, edge);
                ring[1][side] = push(mesh, q.p + c * (r * half) - q.n * (r * (1 - half)), normalize(q.n + c), ao * 0.9f * style.edgeLight, {}, edge);
                const DVec3 lip = q.p + c * r - q.n * r;
                ring[2][side] = push(mesh, lip, wallNormal, ao * 0.75f * style.edgeLight, {}, edge);
                ring[3][side] = push(mesh, lip, wallNormal, ao * 0.75f * style.edgeLight, {}, wall);
                ring[4][side] = push(mesh, q.p + into * style.depth + c * r * 0.5, wallNormal, ao * style.innerLight, {}, wall);
            }
            for (const std::size_t k : {std::size_t(0), std::size_t(1), std::size_t(3)}) {
                face(mesh, ring[k][1], ring[k][0], ring[k + 1][0]);
                face(mesh, ring[k][1], ring[k + 1][0], ring[k + 1][1]);
            }
        }
        if (style.bottom) copy(mesh, selected, *style.bottom, style.depth, style.direction, style.innerLight);
    }

    // The inner lining of the pillars and roof is visible through the glass.
    void lining(MeshData& mesh) const {
        copy(mesh, [&](std::size_t t) {
            const Region r = regions_[t];
            if (r != Region::Paint && r != Region::Trim) return false;
            const DVec3 c = (points_[triangles_[t][0]].p + points_[triangles_[t][1]].p + points_[triangles_[t][2]].p) / 3.0;
            return c.y > 0.86 && c.z > design_.liningFrom && c.z < design_.liningTo && shape_.lowerField(c) > 0.004;
        }, carColor(CarMaterial::Cabin, {1.5f, 1.45f, 1.4f}), 0.030, std::nullopt, 0.55f, true);
    }

    const CarShape& shape_;
    const CarDesign& design_;
    double side_;
    bool fine_;
    std::vector<Point> points_;
    std::vector<std::array<std::uint32_t, 3>> triangles_;
    std::vector<Region> regions_;
    std::vector<std::uint8_t> areaOf_;  // number of the area when it has a recess of its own
    std::vector<Feature> cuts_;
    std::vector<const Feature*> seams_;
    Feature glass_;
};

}  // namespace

void buildCarBody(const CarShape& shape, CarMeshes& out, MeshDetail detail) {
    std::array<CarMeshes, 2> halves;
    parallelFor(2, [&](std::size_t i) { BodyPanels(shape, i == 0 ? 1.0 : -1.0, detail).emit(halves[i]); });
    for (const CarMeshes& half : halves) {
        out.body.append(half.body);
        out.glass.append(half.glass);
        out.interior.append(half.interior);
    }
}

}  // namespace kromka
