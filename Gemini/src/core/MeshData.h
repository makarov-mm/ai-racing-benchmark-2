#pragma once
// ============================================================================
// Shared Vertex, Material & Procedural Mesh Containers
// Used by Track, CarMesh, EffectsSystem, Vulkan Rasterizer, and RT BLAS/TLAS.
// ============================================================================

#include "core/Math.h"
#include <cstdint>
#include <vector>

namespace cv {

enum class MaterialId : uint32_t {
    AsphaltDry       = 0,  // Matte dry asphalt with fine aggregate, cracks & racing groove
    AsphaltWet       = 1,  // Wet/pooled asphalt with shared water-depth field (mm stored in color.a)
    RoadMarkings     = 2,  // Worn white/yellow lane paint, grid boxes, checkered line
    CurbRibbed       = 3,  // Red & white painted concrete apex curbs
    GravelShoulder   = 4,  // Gravel verge / runoff
    GrassTerrain     = 5,  // Mediterranean coastal grass & scrub terrain
    CliffLimestone   = 6,  // Layered coastal limestone rock cuts & distant peaks
    ConcreteStruct   = 7,  // Gallery walls/roof/beams/pillars, Jersey blocks, foundations
    GuardrailMetal   = 8,  // Galvanized steel guardrail beams, posts, arch truss
    SignageReflective= 9,  // 150/100/50m braking boards, chevron arrows, reflectors
    TreeBarkWood     = 10, // Pine/cypress trunks & branches
    TreeFoliagePine  = 11, // Multi-tier Mediterranean pine & cypress needles
    BuildingPlaster  = 12, // Warm coastal villa walls & terracotta roofs
    EmissiveWarmLamp = 13, // Gallery signal lights & start arch light strips

    // Car Materials (color & dynamic brake/reverse state supplied per-car via push constants / instance data!)
    CarPaintClearcoat= 14, // Metallic basecoat (vertex color) + glossy automotive clearcoat lobe
    CarMatteCarbon   = 15, // Splitter, skirts, diffuser, grilles, inner wheelwells, frames
    CarBrushedAlloy  = 16, // Alloy rims, exhaust tips, mirror accents
    CarTireRubber    = 17, // Profiled tire sidewall & tread rubber
    CarBrakeRotor    = 18, // Slotted steel brake disc
    CarBrakeCaliper  = 19, // Anodized multi-piston brake caliper
    CarInteriorTrim  = 20, // Dark cabin seats, dashboard, steering wheel
    CarLicensePlate  = 21, // Custom per-car license plate atlas UV (CV-26RS / MR-01EX / GT-02EM / RS-03YL)
    CarHeadlightEmis = 22, // Volumetric headlight projector & LED DRL signature
    CarTaillightRunning=23,// Rear LED tail light signature (normal running glow)
    CarBrakeLightEmis= 24, // Dynamic brake lamps + CHMSL strip (scales with per-car brake)
    CarReverseLight  = 25, // Dynamic white reverse lamps (scales with per-car reverse gear)
    CarTintedGlass   = 26  // Translucent tinted cabin glass with Fresnel env / RT reflection
};

struct SceneVertex {
    Vec3     pos;
    Vec3     normal;
    Vec4     tangent;   // xyz = tangent, w = handedness (+1 / -1)
    Vec2     uv;
    Vec4     color;     // rgb = vertex tint / wear / paint color, a = waterDepthNormalized (0..1 => 0..12mm)
    uint32_t materialId = 0;
};

struct InstanceData {
    Mat4  world;
    Vec4  colorTint{1.0f, 1.0f, 1.0f, 1.0f};
};

struct MeshData {
    std::vector<SceneVertex> vertices;
    std::vector<uint32_t>    indices;
    AABB                     bounds;

    void clear() {
        vertices.clear();
        indices.clear();
        bounds = AABB{};
    }

    bool empty() const { return indices.empty(); }

    void recomputeBounds() {
        bounds = AABB{};
        for (const auto& v : vertices) {
            bounds.expand(v.pos);
        }
    }

    void computeTangents() {
        std::vector<Vec3> tan1(vertices.size(), Vec3(0.0f, 0.0f, 0.0f));
        std::vector<Vec3> tan2(vertices.size(), Vec3(0.0f, 0.0f, 0.0f));

        for (size_t i = 0; i + 2 < indices.size(); i += 3) {
            uint32_t i0 = indices[i];
            uint32_t i1 = indices[i + 1];
            uint32_t i2 = indices[i + 2];
            const SceneVertex& v0 = vertices[i0];
            const SceneVertex& v1 = vertices[i1];
            const SceneVertex& v2 = vertices[i2];

            Vec3 dp1 = v1.pos - v0.pos;
            Vec3 dp2 = v2.pos - v0.pos;
            Vec2 duv1 = v1.uv - v0.uv;
            Vec2 duv2 = v2.uv - v0.uv;

            float det = duv1.x * duv2.y - duv1.y * duv2.x;
            if (std::fabs(det) < 1e-8f) continue;
            float r = 1.0f / det;
            Vec3 sdir = (dp1 * duv2.y - dp2 * duv1.y) * r;
            Vec3 tdir = (dp2 * duv1.x - dp1 * duv2.x) * r;

            tan1[i0] += sdir; tan1[i1] += sdir; tan1[i2] += sdir;
            tan2[i0] += tdir; tan2[i1] += tdir; tan2[i2] += tdir;
        }

        for (size_t i = 0; i < vertices.size(); ++i) {
            Vec3 n = vertices[i].normal.normalized();
            Vec3 t = tan1[i];
            if (t.lengthSq() < 1e-8f) {
                Vec3 ref = std::fabs(n.y) < 0.9f ? Vec3(0.0f, 1.0f, 0.0f) : Vec3(1.0f, 0.0f, 0.0f);
                t = cross(ref, n).normalized();
                vertices[i].tangent = Vec4(t, 1.0f);
            } else {
                Vec3 orthoT = (t - n * dot(n, t)).normalized();
                float w = (dot(cross(n, t), tan2[i]) < 0.0f) ? -1.0f : 1.0f;
                vertices[i].tangent = Vec4(orthoT, w);
            }
        }
    }
};

inline void appendQuad(
    MeshData& mesh,
    const Vec3& p0, const Vec3& p1, const Vec3& p2, const Vec3& p3,
    const Vec2& uv0, const Vec2& uv1, const Vec2& uv2, const Vec2& uv3,
    const Vec4& color, MaterialId mat)
{
    Vec3 n = cross(p1 - p0, p2 - p0).normalized();
    Vec3 t = (p1 - p0).normalized(Vec3(1.0f, 0.0f, 0.0f));
    uint32_t base = static_cast<uint32_t>(mesh.vertices.size());
    uint32_t mId = static_cast<uint32_t>(mat);
    mesh.vertices.push_back({p0, n, Vec4(t, 1.0f), uv0, color, mId});
    mesh.vertices.push_back({p1, n, Vec4(t, 1.0f), uv1, color, mId});
    mesh.vertices.push_back({p2, n, Vec4(t, 1.0f), uv2, color, mId});
    mesh.vertices.push_back({p3, n, Vec4(t, 1.0f), uv3, color, mId});
    mesh.indices.push_back(base + 0);
    mesh.indices.push_back(base + 1);
    mesh.indices.push_back(base + 2);
    mesh.indices.push_back(base + 0);
    mesh.indices.push_back(base + 2);
    mesh.indices.push_back(base + 3);
    mesh.bounds.expand(p0);
    mesh.bounds.expand(p1);
    mesh.bounds.expand(p2);
    mesh.bounds.expand(p3);
}

inline void appendBox(
    MeshData& mesh,
    const Vec3& center, const Vec3& right, const Vec3& up, const Vec3& back,
    const Vec3& halfExtents, const Vec4& color, MaterialId mat, float uvScale = 1.0f)
{
    Vec3 rx = right * halfExtents.x;
    Vec3 ry = up    * halfExtents.y;
    Vec3 rz = back  * halfExtents.z;

    Vec3 c000 = center - rx - ry - rz;
    Vec3 c100 = center + rx - ry - rz;
    Vec3 c110 = center + rx + ry - rz;
    Vec3 c010 = center - rx + ry - rz;
    Vec3 c001 = center - rx - ry + rz;
    Vec3 c101 = center + rx - ry + rz;
    Vec3 c111 = center + rx + ry + rz;
    Vec3 c011 = center - rx + ry + rz;

    auto q = [&](const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d, float uMax, float vMax) {
        appendQuad(mesh, a, b, c, d,
                   {0.0f, 0.0f}, {uMax * uvScale, 0.0f},
                   {uMax * uvScale, vMax * uvScale}, {0.0f, vMax * uvScale},
                   color, mat);
    };
    q(c001, c101, c111, c011, halfExtents.x * 2.0f, halfExtents.y * 2.0f);
    q(c100, c000, c010, c110, halfExtents.x * 2.0f, halfExtents.y * 2.0f);
    q(c101, c100, c110, c111, halfExtents.z * 2.0f, halfExtents.y * 2.0f);
    q(c000, c001, c011, c010, halfExtents.z * 2.0f, halfExtents.y * 2.0f);
    q(c011, c111, c110, c010, halfExtents.x * 2.0f, halfExtents.z * 2.0f);
    q(c000, c100, c101, c001, halfExtents.x * 2.0f, halfExtents.z * 2.0f);
}

inline void appendCylinder(
    MeshData& mesh,
    const Vec3& p0, const Vec3& p1,
    float r0, float r1, int slices,
    const Vec4& color, MaterialId mat, bool capEnds = true)
{
    Vec3 axis = p1 - p0;
    float len = axis.length();
    if (len < 1e-5f || slices < 3) return;
    Vec3 dir = axis / len;
    Vec3 ref = std::fabs(dir.y) < 0.9f ? Vec3(0.0f, 1.0f, 0.0f) : Vec3(1.0f, 0.0f, 0.0f);
    Vec3 uAxis = cross(ref, dir).normalized();
    Vec3 vAxis = cross(dir, uAxis).normalized();

    uint32_t base = static_cast<uint32_t>(mesh.vertices.size());
    uint32_t mId = static_cast<uint32_t>(mat);
    float slopeY = (r0 - r1) / len;

    for (int i = 0; i <= slices; ++i) {
        float ang = (static_cast<float>(i) / static_cast<float>(slices)) * kTwoPi;
        float ca = std::cos(ang);
        float sa = std::sin(ang);
        Vec3 radial = uAxis * ca + vAxis * sa;
        Vec3 tang   = (-uAxis * sa + vAxis * ca).normalized();
        Vec3 nrm    = (radial + dir * slopeY).normalized();

        Vec3 vBot = p0 + radial * r0;
        Vec3 vTop = p1 + radial * r1;
        float u = static_cast<float>(i) / static_cast<float>(slices);
        mesh.vertices.push_back({vBot, nrm, Vec4(tang, 1.0f), {u, 0.0f}, color, mId});
        mesh.vertices.push_back({vTop, nrm, Vec4(tang, 1.0f), {u, len},  color, mId});
        mesh.bounds.expand(vBot);
        mesh.bounds.expand(vTop);
    }

    for (int i = 0; i < slices; ++i) {
        uint32_t b0 = base + static_cast<uint32_t>(i * 2);
        uint32_t t0 = b0 + 1;
        uint32_t b1 = b0 + 2;
        uint32_t t1 = b0 + 3;
        mesh.indices.push_back(b0);
        mesh.indices.push_back(b1);
        mesh.indices.push_back(t1);
        mesh.indices.push_back(b0);
        mesh.indices.push_back(t1);
        mesh.indices.push_back(t0);
    }

    if (capEnds) {
        if (r0 > 1e-4f) {
            uint32_t cIdx = static_cast<uint32_t>(mesh.vertices.size());
            mesh.vertices.push_back({p0, -dir, Vec4(uAxis, 1.0f), {0.5f, 0.5f}, color, mId});
            for (int i = 0; i <= slices; ++i) {
                float ang = (static_cast<float>(i) / static_cast<float>(slices)) * kTwoPi;
                Vec3 radial = uAxis * std::cos(ang) + vAxis * std::sin(ang);
                mesh.vertices.push_back({p0 + radial * r0, -dir, Vec4(uAxis, 1.0f),
                                         {0.5f + 0.5f * std::cos(ang), 0.5f + 0.5f * std::sin(ang)}, color, mId});
            }
            for (int i = 0; i < slices; ++i) {
                mesh.indices.push_back(cIdx);
                mesh.indices.push_back(cIdx + 1 + static_cast<uint32_t>(i + 1));
                mesh.indices.push_back(cIdx + 1 + static_cast<uint32_t>(i));
            }
        }
        if (r1 > 1e-4f) {
            uint32_t cIdx = static_cast<uint32_t>(mesh.vertices.size());
            mesh.vertices.push_back({p1, dir, Vec4(uAxis, 1.0f), {0.5f, 0.5f}, color, mId});
            for (int i = 0; i <= slices; ++i) {
                float ang = (static_cast<float>(i) / static_cast<float>(slices)) * kTwoPi;
                Vec3 radial = uAxis * std::cos(ang) + vAxis * std::sin(ang);
                mesh.vertices.push_back({p1 + radial * r1, dir, Vec4(uAxis, 1.0f),
                                         {0.5f + 0.5f * std::cos(ang), 0.5f + 0.5f * std::sin(ang)}, color, mId});
            }
            for (int i = 0; i < slices; ++i) {
                mesh.indices.push_back(cIdx);
                mesh.indices.push_back(cIdx + 1 + static_cast<uint32_t>(i));
                mesh.indices.push_back(cIdx + 1 + static_cast<uint32_t>(i + 1));
            }
        }
    }
}

// Displaced organic spheroid/canopy cluster helper for natural multi-lobe pine & cypress crowns
inline void appendCanopyCluster(
    MeshData& mesh, const Vec3& center, const Vec3& radii,
    int latSteps, int lonSteps, uint32_t noiseSeed,
    const Vec4& bottomColor, const Vec4& topColor, MaterialId mat)
{
    uint32_t base = static_cast<uint32_t>(mesh.vertices.size());
    uint32_t mId  = static_cast<uint32_t>(mat);
    const int stride = lonSteps + 1;

    for (int ilat = 0; ilat <= latSteps; ++ilat) {
        float v = static_cast<float>(ilat) / static_cast<float>(latSteps);
        float phi = (v - 0.5f) * kPi;
        float cp = std::cos(phi);
        float sp = std::sin(phi);

        for (int ilon = 0; ilon <= lonSteps; ++ilon) {
            float u = static_cast<float>(ilon) / static_cast<float>(lonSteps);
            float theta = u * kTwoPi;
            // Wrap lon=lonSteps to lon=0 for seamless normal/position seam
            int wrappedLon = (ilon == lonSteps) ? 0 : ilon;
            float nVal = hash2D(ilat * 13 + 5, wrappedLon * 17 + 3, noiseSeed);
            float lump = 0.82f + 0.34f * nVal;

            Vec3 dir(cp * std::cos(theta), sp, cp * std::sin(theta));
            Vec3 localPos(dir.x * radii.x * lump, dir.y * radii.y * lump, dir.z * radii.z * lump);
            // Flatten underside slightly like real Mediterranean pine pads
            if (localPos.y < 0.0f) localPos.y *= 0.58f;

            Vec3 wp = center + localPos;
            Vec3 nrm = Vec3(dir.x / std::max(radii.x, 0.05f),
                            dir.y / std::max(radii.y, 0.05f),
                            dir.z / std::max(radii.z, 0.05f)).normalized();
            Vec3 tang(-std::sin(theta), 0.0f, std::cos(theta));
            Vec4 col = Vec4(lerp(bottomColor.xyz(), topColor.xyz(), saturate(v * 1.15f)), 0.0f);

            mesh.vertices.push_back({wp, nrm, Vec4(tang, 1.0f), {u * 2.0f, v * 2.0f}, col, mId});
            mesh.bounds.expand(wp);
        }
    }

    for (int ilat = 0; ilat < latSteps; ++ilat) {
        for (int ilon = 0; ilon < lonSteps; ++ilon) {
            uint32_t i00 = base + static_cast<uint32_t>(ilat * stride + ilon);
            uint32_t i10 = i00 + 1;
            uint32_t i01 = i00 + static_cast<uint32_t>(stride);
            uint32_t i11 = i01 + 1;
            mesh.indices.push_back(i00);
            mesh.indices.push_back(i10);
            mesh.indices.push_back(i11);
            mesh.indices.push_back(i00);
            mesh.indices.push_back(i11);
            mesh.indices.push_back(i01);
        }
    }
}

} // namespace cv
