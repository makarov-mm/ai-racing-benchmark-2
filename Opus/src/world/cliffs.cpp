// Rock cuts along the road: layered limestone, scree at the foot, steel netting in places.
#include "core/parallel.hpp"
#include "core/random.hpp"
#include "world/builders.hpp"
#include "world/materials.hpp"
#include "world/sign_atlas.hpp"

namespace kromka {
namespace {

// Chips: every cell has its own height and tilt, so the face is faceted rather than wavy.
float chipped(float x, float y, std::uint32_t seed) {
    const int column = int(std::floor(x)), row = int(std::floor(y));
    float nearest = 1e9f, value = 0;
    for (int j = -1; j <= 1; ++j)
        for (int i = -1; i <= 1; ++i) {
            const std::uint32_t id = hash32(column + i, row + j, seed);
            const float dx = x - float(column + i) - unitFloat(id), dy = y - float(row + j) - unitFloat(hash32(int(id), 1, seed));
            const float d = std::max(std::abs(dx), std::abs(dy)) + 0.3f * std::min(std::abs(dx), std::abs(dy));
            if (d >= nearest) continue;
            nearest = d;
            value = unitFloat(hash32(int(id), 2, seed)) + dx * (unitFloat(hash32(int(id), 3, seed)) - 0.5f) * 1.6f + dy * (unitFloat(hash32(int(id), 4, seed)) - 0.5f) * 1.6f;
        }
    return value;
}

// Rock offset from the wall plane: ledges, cracks, overall batter. Always away from the road.
float rockDepth(float s, float h, float top, std::uint32_t seed) {
    const float bed = h + 0.55f * gradientNoise(s / 11.0f, 0.5f, seed) + 0.10f * s * 0.12f;  // layers dip slightly along the road
    const float layer = bed / 1.35f, index = std::floor(layer), inside = layer - index;
    const float ledge = unitFloat(hash32(int(index), int(std::floor(s / 7.5f)), seed + 1)), ledgeNext = unitFloat(hash32(int(index), int(std::floor(s / 7.5f)) + 1, seed + 1));
    const float across = smoothstep(0.35f, 0.65f, s / 7.5f - std::floor(s / 7.5f));
    const float step = lerp(ledge, ledgeNext, across) * 0.40f;
    const float joint = std::pow(std::abs(2 * inside - 1), 9.0f) * 0.16f;                       // gap between beds
    const float crack = std::pow(1 - std::abs(gradientNoise(s / 2.3f, h / 6.0f, seed + 2)), 14.0f) * 0.32f;  // vertical cracks
    const float shift = 0.6f * gradientNoise(s / 5.0f, h / 4.0f, seed + 3);
    const float bulk = 1.10f * chipped(s / 4.6f + shift, h / 3.2f, seed + 4) + 0.45f * chipped(s / 1.9f, h / 1.5f + shift, seed + 5) + 0.45f * fbm(s / 9.0f, h / 6.0f, 2, seed + 6);
    const float lean = 0.17f * h + 0.55f * smoothstep(top * 0.72f, top, h);
    return std::max(0.03f, lean + step + joint + crack + bulk * smoothstep(0.0f, 1.2f, h));
}

}  // namespace

void buildCliffs(const WorldContext& context) {
    const Track& track = context.track;
    struct Piece {
        Side side;
        double from;
        int columns;
    };
    constexpr double cell = 0.5, chunk = 32;
    // At the gallery portals the rock comes right up to the retaining wall.
    const auto isRock = [&](Side side, double s) {
        const BarrierKind kind = track.sideProfile(side, s).barrier;
        return kind == BarrierKind::Rock || (kind == BarrierKind::Gallery && side == Side::Right && (s < Track::kGalleryFrom + 1.5 || s > Track::kGalleryTo - 1.5));
    };
    std::vector<Piece> pieces;
    for (const Side side : {Side::Left, Side::Right})
        for (double s = 0; s < track.length(); s += chunk) {
            bool rock = false;
            for (double q = 0; q <= chunk; q += 2) rock |= isRock(side, s + q);
            if (rock) pieces.push_back({side, s, int(std::min(chunk, track.length() - s) / cell) + 1});
        }

    std::vector<std::array<MeshData, 3>> built(pieces.size());
    parallelFor(pieces.size(), [&](std::size_t k) {
        const Piece& piece = pieces[k];
        const double sign = sideSign(piece.side);
        const std::uint32_t seed = 320 + std::uint32_t(piece.side) * 40;
        constexpr int rows = 30;
        struct Node {
            Vec3 p;
            float ao{1}, height{};
        };
        std::vector<Node> nodes(std::size_t(piece.columns * rows));
        for (int c = 0; c < piece.columns; ++c) {
            const double s = piece.from + c * cell;
            const TrackFrame f = track.frame(s);
            const bool rock = isRock(piece.side, s);
            const float top = rock ? Terrain::cliffHeight(track, piece.side, s) : 0.0f;
            const double face = f.halfWidth + track.sideProfile(piece.side, s).barrierOffset;
            const DVec3 foot = track.surfacePoint(s, sign * face);
            const Vec3 out = toFloat(f.right * sign);
            for (int r = 0; r < rows; ++r) {
                Node& n = nodes[std::size_t(c * rows + r)];
                if (r < rows - 3) {
                    const float t = float(r) / float(rows - 4), h = -0.35f + (top + 0.35f) * t;
                    const float depth = rockDepth(float(s), std::max(h, 0.0f), std::max(top, 0.5f), seed);
                    n.p = toFloat(foot) + out * depth + Vec3{0, h, 0};
                    n.height = h;
                } else {
                    // The edge bends over to meet the slope.
                    const float back = float(r - (rows - 4)) * 1.35f;
                    const Vec3 edge = nodes[std::size_t(c * rows + rows - 4)].p;
                    n.p = edge + out * back;
                    n.p.y = std::min(edge.y + 0.10f, context.terrain.height(n.p.x, n.p.z) - (r == rows - 1 ? 0.5f : -0.06f));
                    n.height = top;
                }
            }
        }
        // Cavity shading: how far the neighbours protrude.
        const auto at = [&](int c, int r) -> Node& { return nodes[std::size_t(std::clamp(c, 0, piece.columns - 1) * rows + std::clamp(r, 0, rows - 1))]; };
        for (int c = 0; c < piece.columns; ++c)
            for (int r = 0; r < rows; ++r) {
                const TrackFrame f = track.frame(piece.from + c * cell);
                const Vec3 out = toFloat(f.right * sign);
                float hidden = 0;
                for (const auto& [dc, dr] : {std::pair{2, 0}, std::pair{-2, 0}, std::pair{0, 2}, std::pair{0, -2}, std::pair{4, 0}, std::pair{-4, 0}, std::pair{0, 4}}) hidden += std::clamp(dot(at(c, r).p - at(c + dc, r + dr).p, out) / 0.8f, 0.0f, 1.0f);
                at(c, r).ao = std::clamp(1.0f - 0.16f * hidden, 0.35f, 1.0f) * lerp(0.62f, 1.0f, saturate(at(c, r).height / 1.3f));
            }
        std::vector<Vec3> normals(nodes.size());
        for (int c = 0; c < piece.columns; ++c)
            for (int r = 0; r < rows; ++r) {
                // At chunk borders the neighbouring sections come from the same function, so the joint is invisible.
                const Vec3 along = at(c + 1, r).p - at(c - 1, r).p, up = at(c, r + 1).p - at(c, r - 1).p;
                normals[std::size_t(c * rows + r)] = normalize(cross(up, along) * float(sign), {0, 1, 0});
            }
        for (std::size_t lod = 0; lod < 3; ++lod) {
            const int stride = 1 << lod;
            MeshData& mesh = built[k][lod];
            std::vector<int> cs, rs;
            for (int c = 0; c < piece.columns; c += stride) cs.push_back(c);
            if (cs.back() != piece.columns - 1) cs.push_back(piece.columns - 1);
            for (int r = 0; r < rows - 4; r += stride) rs.push_back(r);
            for (int r = rows - 4; r < rows; ++r) rs.push_back(r);
            for (const int c : cs)
                for (const int r : rs) {
                    const Node& n = at(c, r);
                    const float sky = lerp(0.62f, 0.95f, saturate(n.height / 8.0f)), sun = context.terrain.sunVisibility(n.p + Vec3{0, 0.8f, 0});
                    const float rock = r >= rows - 3 ? 0.35f : 1.0f;
                    mesh.vertices.push_back({n.p, packNormal(normals[std::size_t(c * rows + r)], 1), {0, 0}, Color::rgb(n.ao, sun, sky, rock)});
                }
            const auto w = std::uint32_t(rs.size());
            for (std::uint32_t c = 0; c + 1 < cs.size(); ++c)
                for (std::uint32_t r = 0; r + 1 < w; ++r) {
                    const std::uint32_t a = c * w + r, b = a + 1, d = a + w, e = d + 1;
                    // Stretches of zero height are skipped: an ordinary verge is there.
                    if (at(cs[c], rows - 4).height < 0.2f && at(cs[c + 1], rows - 4).height < 0.2f) continue;
                    if (piece.side == Side::Right) mesh.indices.insert(mesh.indices.end(), {a, b, e, a, e, d});
                    else mesh.indices.insert(mesh.indices.end(), {a, e, b, a, d, e});
                }
        }
    });
    for (auto& lods : built) {
        if (lods[0].indices.empty()) continue;
        DrawChunk chunkInfo;
        for (std::size_t i = 0; i < 3; ++i) chunkInfo.lods[i] = context.add(lods[i]);
        chunkInfo.bounds = lods[0].bounds();
        chunkInfo.kind = ChunkKind::Terrain;
        chunkInfo.lodDistance = 45;
        context.out.chunks.push_back(chunkInfo);
    }

    // Rockfall netting on anchors and cables.
    struct Net {
        Side side;
        double from, to;
    };
    for (const Net& net : {Net{Side::Right, 796, 868}, Net{Side::Right, 1010, 1058}, Net{Side::Left, 1690, 1762}, Net{Side::Left, 2150, 2206}, Net{Side::Right, 1296, 1340}}) {
        const double sign = sideSign(net.side);
        const std::uint32_t seed = 320 + std::uint32_t(net.side) * 40;
        for (double from = net.from; from < net.to; from += 24) {
            MeshBuilder sheet, hardware;
            sheet.color = Color{235, 235, 238, std::uint8_t(Material::AtlasCutout)};
            hardware.color = Color{225, 225, 230, std::uint8_t(Material::GalvanizedSteel)};
            const AtlasRect uv = signRect(SignId::Mesh);
            const auto point = [&](double s, float t, float gap) {
                const TrackFrame f = track.frame(s);
                const float top = Terrain::cliffHeight(track, net.side, s) + 0.3f, h = 0.55f + (top - 0.55f) * t;
                float depth = 1e9f;
                // The net hangs on the protrusions instead of following every hollow.
                for (const float ds : {-1.2f, -0.6f, 0.0f, 0.6f, 1.2f})
                    for (const float dh : {-0.5f, 0.0f, 0.5f}) depth = std::min(depth, rockDepth(float(s) + ds, std::max(h + dh, 0.0f), std::max(top, 0.5f), seed) + 0.10f * std::abs(ds) + 0.17f * std::abs(dh));
                const DVec3 foot = track.surfacePoint(s, sign * (f.halfWidth + track.sideProfile(net.side, s).barrierOffset));
                return toFloat(foot) + toFloat(f.right * sign) * (depth - gap) + Vec3{0, h, 0};
            };
            const double to = std::min(from + 24, net.to);
            const int panels = std::max(1, int((to - from) / 2.0));
            for (int i = 0; i < panels; ++i) {
                const double a = lerp(from, to, double(i) / panels), b = lerp(from, to, double(i + 1) / panels);
                const float top = Terrain::cliffHeight(track, net.side, (a + b) / 2);
                const int rows = std::max(1, int(top / 2.0f));
                for (int r = 0; r < rows; ++r) {
                    const float t0 = float(r) / float(rows), t1 = float(r + 1) / float(rows);
                    const Vec3 p0 = point(a, t0, 0.06f), p1 = point(b, t0, 0.06f), p2 = point(b, t1, 0.06f), p3 = point(a, t1, 0.06f);
                    if (net.side == Side::Right) sheet.quad(p1, p0, p3, p2, {uv.lo.x, uv.hi.y}, {uv.hi.x, uv.lo.y});
                    else sheet.quad(p0, p1, p2, p3, {uv.lo.x, uv.hi.y}, {uv.hi.x, uv.lo.y});
                }
            }
            for (const float t : {0.0f, 0.98f}) {
                std::vector<Vec3> cable;
                for (int i = 0; i <= panels * 2; ++i) cable.push_back(point(lerp(from, to, double(i) / (panels * 2)), t, 0.09f));
                hardware.tube(cable, 0.014f, 5);
            }
            for (int i = 0; i <= panels; i += 2)
                for (const float t : {0.02f, 0.5f, 0.97f}) {
                    const double s = lerp(from, to, double(i) / panels);
                    const Vec3 p = point(s, t, 0.08f), out = toFloat(track.frame(s).right * sign);
                    hardware.cylinder(p + out * 0.10f, p - out * 0.05f, 0.075f, 0.060f, 8);
                    hardware.cylinder(p - out * 0.05f, p - out * 0.11f, 0.020f, 0.018f, 6);
                }
            context.addChunk(sheet.mesh, ChunkKind::Cutout, 1e9f, nullptr, 260, false);
            context.addChunk(hardware.mesh, ChunkKind::Prop, 1e9f, nullptr, 160);
        }
    }
}

}  // namespace kromka
