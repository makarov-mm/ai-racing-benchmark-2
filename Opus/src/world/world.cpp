#include "world/world.hpp"

#include <chrono>
#include <cstring>

#include "core/log.hpp"
#include "core/parallel.hpp"
#include "core/random.hpp"
#include "world/builders.hpp"

namespace kromka {

Vec3 worldSunDirection() {
    // Late afternoon: the sun is in the west, 17.5 degrees above the horizon.
    constexpr float azimuth = radians(262.0f), elevation = radians(17.5f);
    return {std::sin(azimuth) * std::cos(elevation), std::sin(elevation), -std::cos(azimuth) * std::cos(elevation)};
}

MeshRange WorldContext::add(const MeshData& mesh) const {
    const MeshRange range{std::uint32_t(out.mesh.indices.size()), mesh.indexCount()};
    out.mesh.append(mesh);
    return range;
}

void WorldContext::addChunk(const MeshData& mesh, ChunkKind kind, float lodDistance, const MeshData* simple, float maxDistance, bool shadow) const {
    if (mesh.indices.empty()) return;
    DrawChunk chunk;
    chunk.lods[0] = add(mesh);
    if (simple) chunk.lods[1] = add(*simple);
    chunk.bounds = mesh.bounds();
    chunk.kind = kind;
    chunk.lodDistance = lodDistance;
    chunk.maxDistance = maxDistance;
    chunk.castsShadow = shadow;
    out.chunks.push_back(chunk);
}

RoadBasis roadBasis(const Track& track, double s, double lateral, bool upright) {
    const TrackFrame f = track.frame(s);
    RoadBasis b;
    b.origin = toFloat(track.surfacePoint(s, lateral));
    b.forward = upright ? normalize(Vec3{float(f.tangent.x), 0, float(f.tangent.z)}) : toFloat(f.tangent);
    b.up = upright ? Vec3{0, 1, 0} : toFloat(track.surfaceNormal(s, lateral));
    b.right = normalize(cross(b.forward, b.up));
    b.up = cross(b.right, b.forward);
    return b;
}

float gallerySky(double s) {
    const auto inside = float(std::min(s - Track::kGalleryFrom, Track::kGalleryTo - s));
    return lerp(1.0f, 0.035f, smoothstep(-7.0f, 9.0f, inside));
}

void buildGround(const WorldContext& context, const GroundMesh& ground) {
    const Track& track = context.track;
    MeshData& mesh = context.out.mesh;
    const auto base = std::uint32_t(mesh.vertices.size());
    mesh.vertices.resize(mesh.vertices.size() + ground.vertices.size());

    // Sky and distant sun vary slowly: evaluate them at three points of every row.
    const auto rows = track.sampleCount() + 1;
    struct Light {
        float sky, sun;
    };
    std::vector<std::array<Light, 3>> light(rows);
    parallelFor(rows, [&](std::size_t i) {
        const double s = double(i) * track.step();
        for (std::size_t k = 0; k < 3; ++k) {
            const Vec3 p = toFloat(track.surfacePoint(s, (double(k) - 1) * 6.0));
            light[i][k] = {context.terrain.skyVisibility(p.x, p.z) * gallerySky(s), context.terrain.sunVisibility(p + Vec3{0, 0.6f, 0})};
        }
    }, 16);
    parallelFor(ground.vertices.size(), [&](std::size_t i) {
        const GroundVertex& v = ground.vertices[i];
        const auto row = std::min(std::size_t(double(v.s) / track.step()), rows - 1);
        const float t = std::clamp(v.lateral / 6.0f, -1.0f, 1.0f) + 1.0f;
        const auto k = std::min(std::size_t(t), std::size_t(1));
        const Light a = light[row][k], b = light[row][k + 1];
        const float f = t - float(k);
        const float sky = lerp(a.sky, b.sky, f);
        // The ground is darker at the foot of rocks and walls.
        const Side side = v.lateral < 0 ? Side::Left : Side::Right;
        const SideProfile profile = track.sideProfile(side, double(v.s));
        const float gap = float(track.frame(double(v.s)).halfWidth + profile.barrierOffset) - std::abs(v.lateral);
        const bool tall = profile.barrier != BarrierKind::Guardrail;
        const float corner = tall ? 1.0f - 0.45f * std::exp(-std::max(gap, 0.0f) / 0.7f) : 1.0f;
        const float kerb = i >= std::size_t(ground.sections.back().firstVertex + ground.sections.back().rows * GroundMesh::kColumns) ? 1.0f : 0.0f;
        mesh.vertices[base + i] = {v.position, packNormal(v.normal, 1), {v.lateral, v.s}, Color::rgb((0.4f + 0.6f * sky) * corner, lerp(a.sun, b.sun, f), sky, kerb)};
    }, 512);

    const auto addSection = [&](const GroundSection& section, std::uint32_t columns, std::array<std::uint32_t, 3> strides, float lodDistance, float maxDistance) {
        DrawChunk chunk;
        chunk.kind = ChunkKind::Ground;
        chunk.castsShadow = false;
        chunk.lodDistance = lodDistance;
        chunk.maxDistance = maxDistance;
        for (std::uint32_t i = 0; i < section.rows * columns; ++i) chunk.bounds.add(ground.vertices[section.firstVertex + i].position);
        // The winding comes from the source triangles: it is already verified for both sides.
        const GroundTriangle& sample = ground.triangles[section.firstTriangle];
        const bool flipped = sample.index[1] - sample.index[0] != 1;
        for (std::size_t lod = 0; lod < 3; ++lod) {
            chunk.lods[lod].firstIndex = std::uint32_t(mesh.indices.size());
            for (std::uint32_t r = 0; r + 1 < section.rows; r += strides[lod]) {
                const std::uint32_t next = std::min(r + strides[lod], section.rows - 1);
                for (std::uint32_t c = 0; c + 1 < columns; ++c) {
                    const std::uint32_t a = base + section.firstVertex + r * columns + c, b = a + 1, d = base + section.firstVertex + next * columns + c, e = d + 1;
                    if (flipped) mesh.indices.insert(mesh.indices.end(), {a, e, b, a, d, e});
                    else mesh.indices.insert(mesh.indices.end(), {a, b, e, a, e, d});
                }
            }
            chunk.lods[lod].indexCount = std::uint32_t(mesh.indices.size()) - chunk.lods[lod].firstIndex;
        }
        context.out.chunks.push_back(chunk);
    };
    for (const GroundSection& s : ground.sections) addSection(s, GroundMesh::kColumns, {1, 4, 16}, 90, 1e9f);
    for (const GroundSection& s : ground.kerbSections) addSection(s, 5, {1, 8, 32}, 70, 700);
}

void buildRoadMaps(const WorldContext& context) {
    const Track& track = context.track;
    WorldData& out = context.out;
    out.lapLength = float(track.length());
    out.profileWidth = std::uint32_t(track.sampleCount());
    out.profile.resize(std::size_t(out.profileWidth) * 3);
    for (std::uint32_t i = 0; i < out.profileWidth; ++i) {
        const double s = (double(i) + 0.5) * track.step();
        const TrackFrame f = track.frame(s);
        out.profile[i] = {float(f.halfWidth), float(f.curvature), float(f.bank), gallerySky(s)};
        for (const Side side : {Side::Left, Side::Right}) {
            const SideProfile p = track.sideProfile(side, s);
            const float kind = p.barrier == BarrierKind::Gallery ? 3.0f : 0.0f;
            out.profile[(1 + std::size_t(side)) * out.profileWidth + i] = {float(p.barrierOffset), float(p.kerb), float(p.drain), kind};
        }
    }

    constexpr std::uint32_t width = 4096, height = 64;
    out.roadMap = {width, height, 1, 1, {}};
    std::vector<std::uint8_t> texels(std::size_t(width) * height * 4);
    parallelFor(width, [&](std::size_t x) {
        const double s = (double(x) + 0.5) / width * track.length();
        const double line = track.racingLine(s);
        const float bend = float(std::abs(track.racingCurvature(s)));
        // Most rubber lies before corners: that is where cars brake.
        float braking = 0;
        for (double ahead = 10; ahead < 90; ahead += 10) braking = std::max(braking, float(std::abs(track.racingCurvature(s + ahead))) - bend);
        const float start = float(std::exp(-sq(wrapDelta(s, -6.0, track.length()) / 14.0)));
        const float load = saturate(0.30f + 26.0f * bend + 22.0f * braking + 0.4f * start);
        const Vec3 center = toFloat(track.surfacePoint(s, 0));
        const float forest = context.terrain.forestDensity(center.x, center.z);
        for (std::uint32_t y = 0; y < height; ++y) {
            const double d = (double(y) + 0.5) / height * 32.0 - 16.0;
            const auto track1 = float(std::exp(-sq((d - line - 0.80) / 0.42)) + std::exp(-sq((d - line + 0.80) / 0.42)));
            const auto broad = float(std::exp(-sq((d - line) / 1.9)));
            const float patchy = 0.75f + 0.5f * fbm(float(s) / 23.0f, float(d) / 5.0f, 3, 401);
            const float rubber = saturate((0.55f * track1 + 0.55f * broad) * load * patchy);
            const float e = float(std::abs(d) - track.frame(s).halfWidth);
            const float needles = saturate(forest * 1.2f - 0.15f) * smoothstep(-2.6f, -0.2f, e + 1.4f * fbm(float(s) / 7.0f, float(d) / 2.0f, 3, 402)) * (gallerySky(s) > 0.9f ? 1.0f : 0.2f);
            const float wear = saturate(0.35f + 0.6f * broad + 0.5f * fbm(float(s) / 40.0f, float(d) / 6.0f, 3, 403));
            std::uint8_t* t = &texels[(std::size_t(y) * width + x) * 4];
            const Color c = Color::rgb(float(context.water.sample(s, d).damp), rubber, needles, wear);
            t[0] = c.r; t[1] = c.g; t[2] = c.b; t[3] = c.a;
        }
    }, 16);
    out.roadMap.levels.push_back(std::move(texels));

}

void buildWater(const WorldContext& context) {
    WorldData& out = context.out;
    const std::span<const WaterField::Zone> zones = context.water.zones();
    constexpr std::uint32_t mips = 5;
    out.water = {std::uint32_t(WaterField::kColumns), std::uint32_t(WaterField::kRows), std::uint32_t(zones.size()), mips, {}};
    out.water.levels.resize(std::size_t(mips) * zones.size());
    for (const WaterField::Zone& zone : zones) out.waterFrom.push_back(float(zone.fromS));
    parallelFor(zones.size(), [&](std::size_t z) {
        std::vector<Vec2> cells = zones[z].cells;
        std::size_t columns = WaterField::kColumns, rows = WaterField::kRows;
        for (std::uint32_t mip = 0; mip < mips; ++mip) {
            std::vector<std::uint8_t>& bytes = out.water.levels[mip * zones.size() + z];
            bytes.resize(cells.size() * 4);
            for (std::size_t i = 0; i < cells.size(); ++i) {
                const std::array half{toHalf(cells[i].x), toHalf(cells[i].y)};
                std::memcpy(&bytes[i * 4], half.data(), 4);
            }
            const std::size_t width = columns / 2, height = rows / 2;
            std::vector<Vec2> next(width * height);
            for (std::size_t y = 0; y < height; ++y)
                for (std::size_t x = 0; x < width; ++x) {
                    const Vec2* a = &cells[2 * y * columns + 2 * x];
                    next[y * width + x] = (a[0] + a[1] + a[columns] + a[columns + 1]) * 0.25f;
                }
            cells = std::move(next);
            columns = width;
            rows = height;
        }
    });

    // One mirror plane per pool; neighbours that lie in practically the same plane share it.
    const Track& track = context.track;
    for (const WaterPool& pool : WaterField::pools()) {
        double s = pool.s, lateral = pool.lateral, deepest = -1;
        for (double u = -0.8; u <= 0.8; u += 0.05)
            for (double v = -0.8; v <= 0.8; v += 0.05) {
                const double x = pool.s + u * pool.halfLength, y = pool.lateral + v * pool.halfWidth, depth = context.water.depth(x, y);
                if (depth > deepest) deepest = depth, s = x, lateral = y;
            }
        const Vec3 n = toFloat(track.surfaceNormal(s, lateral)), p = toFloat(track.surfacePoint(s, lateral)) + n * float(deepest);
        const float radius = float(std::hypot(pool.halfLength, pool.halfWidth)) + 2.0f;
        if (!out.waterPlanes.empty()) {
            WaterPlane& last = out.waterPlanes.back();
            const Vec3 between = p - last.center.xyz();
            const bool sameHeight = std::abs(dot(last.plane.xyz(), between)) < 0.03f && std::abs(dot(n, between)) < 0.03f;
            if (sameHeight && dot(last.plane.xyz(), n) > std::cos(radians(0.6f)) && length(between) < 40) {
                const float whole = (length(between) + last.center.w + radius) * 0.5f;
                const Vec3 middle = last.center.xyz() + normalize(between, Vec3{1, 0, 0}) * (whole - last.center.w);
                last.center = {middle, whole};
                continue;
            }
        }
        out.waterPlanes.push_back({{n, -dot(n, p)}, {p, radius}});
    }
}

WorldData buildWorld(const Track& track, const GroundMesh& ground, const WaterField& water, const Terrain& terrain) {
    WorldData out;
    out.sunDirection = worldSunDirection();
    std::vector<Vec4> reserved;
    const WorldContext context{track, water, terrain, out, reserved};
    const auto started = std::chrono::steady_clock::now();
    const auto stage = [&](std::string_view name, auto&& work) {
        const auto before = std::chrono::steady_clock::now();
        work();
        log::info("World: {} - {:.0f} ms, {} vertices", name, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - before).count(), out.mesh.vertices.size());
    };
    stage("road", [&] { buildGround(context, ground); });
    stage("road maps", [&] {
        buildRoadMaps(context);
        buildWater(context);
    });
    stage("terrain", [&] {
        std::vector<TerrainChunk> chunks;
        terrain.buildMesh(out.mesh, chunks);
        for (const TerrainChunk& c : chunks) {
            DrawChunk chunk;
            for (std::size_t i = 0; i < 3; ++i) chunk.lods[i] = {c.firstIndex[i], c.indexCount[i]};
            chunk.bounds = c.bounds;
            chunk.kind = ChunkKind::Terrain;
            chunk.lodDistance = std::max(length(c.bounds.extent()) * 2.6f, 120.0f);
            out.chunks.push_back(chunk);
        }
        out.heightSize = 1024;
        out.heights = terrain.heightMap(out.heightSize);
    });
    stage("barriers", [&] { buildBarriers(context); });
    stage("cliffs", [&] { buildCliffs(context); });
    stage("gallery", [&] { buildGallery(context); });
    stage("roadside", [&] { buildRoadside(context); });
    stage("buildings", [&] { buildSettlement(context); });
    stage("vegetation", [&] { buildVegetation(context); });
    stage("cars", [&] { buildCars(context); });
    stage("foliage, signs, font", [&] {
        buildFoliageTextures(out);
        buildSigns(out);
        buildFont(out);
    });
    log::info("World built in {:.2f} s: {} vertices, {} triangles, {} chunks, {} plants", std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count(),
              out.mesh.vertices.size(), out.mesh.indices.size() / 3, out.chunks.size(), out.instances.size());
    return out;
}

}  // namespace kromka
