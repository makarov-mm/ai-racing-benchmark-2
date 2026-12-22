#include "assets/WorldMeshGenerator.h"
#include <cmath>
#include <algorithm>

namespace sc {

namespace {

void addQuad(MeshData& m, const Vec3& p0, const Vec3& p1, const Vec3& p2, const Vec3& p3,
             const Vec2& uv0, const Vec2& uv1, const Vec2& uv2, const Vec2& uv3,
             const Vec4& c0, const Vec4& c1, const Vec4& c2, const Vec4& c3,
             bool flipWinding = false) {
    uint32_t base = static_cast<uint32_t>(m.vertices.size());
    Vec3 n = normalizeSafe(cross(p1 - p0, p2 - p0), {0, 1, 0});
    if (flipWinding) n = -n;
    Vec3 pts[4] = {p0, p1, p2, p3};
    Vec2 uvs[4] = {uv0, uv1, uv2, uv3};
    Vec4 cols[4] = {c0, c1, c2, c3};
    for (int k = 0; k < 4; ++k) {
        Vertex v{};
        v.px = pts[k].x; v.py = pts[k].y; v.pz = pts[k].z;
        v.nx = n.x; v.ny = n.y; v.nz = n.z;
        v.u = uvs[k].x; v.v = uvs[k].y;
        v.cr = cols[k].x; v.cg = cols[k].y; v.cb = cols[k].z; v.ca = cols[k].w;
        m.vertices.push_back(v);
    }
    if (!flipWinding) {
        m.indices.push_back(base + 0); m.indices.push_back(base + 1); m.indices.push_back(base + 2);
        m.indices.push_back(base + 0); m.indices.push_back(base + 2); m.indices.push_back(base + 3);
    } else {
        m.indices.push_back(base + 0); m.indices.push_back(base + 2); m.indices.push_back(base + 1);
        m.indices.push_back(base + 0); m.indices.push_back(base + 3); m.indices.push_back(base + 2);
    }
}

void addBoxWorld(MeshData& m, const Vec3& center, const Vec3& halfSize, const Quat& rot = Quat::identity(),
                 const Vec4& color = Vec4(1, 1, 1, 1), Vec2 uvMin = {0, 0}, Vec2 uvMax = {1, 1}) {
    struct Face { Vec3 n; Vec3 u; Vec3 v; };
    const Face faces[6] = {
        {{ 1, 0, 0}, { 0, 0,-1}, { 0, 1, 0}},
        {{-1, 0, 0}, { 0, 0, 1}, { 0, 1, 0}},
        {{ 0, 1, 0}, { 1, 0, 0}, { 0, 0,-1}},
        {{ 0,-1, 0}, { 1, 0, 0}, { 0, 0, 1}},
        {{ 0, 0, 1}, { 1, 0, 0}, { 0, 1, 0}},
        {{ 0, 0,-1}, {-1, 0, 0}, { 0, 1, 0}},
    };
    for (const auto& f : faces) {
        uint32_t base = static_cast<uint32_t>(m.vertices.size());
        Vec3 wn = rot.rotate(f.n);
        Vec3 c = f.n * halfSize;
        Vec3 du = f.u * halfSize;
        Vec3 dv = f.v * halfSize;
        Vec3 corners[4] = {
            center + rot.rotate(c - du - dv),
            center + rot.rotate(c + du - dv),
            center + rot.rotate(c + du + dv),
            center + rot.rotate(c - du + dv),
        };
        Vec2 uvs[4] = {
            {uvMin.x, uvMax.y}, {uvMax.x, uvMax.y},
            {uvMax.x, uvMin.y}, {uvMin.x, uvMin.y}
        };
        for (int k = 0; k < 4; ++k) {
            Vertex v{};
            v.px = corners[k].x; v.py = corners[k].y; v.pz = corners[k].z;
            v.nx = wn.x; v.ny = wn.y; v.nz = wn.z;
            v.u = uvs[k].x; v.v = uvs[k].y;
            v.cr = color.x; v.cg = color.y; v.cb = color.z; v.ca = color.w;
            m.vertices.push_back(v);
        }
        m.indices.push_back(base + 0); m.indices.push_back(base + 1); m.indices.push_back(base + 2);
        m.indices.push_back(base + 0); m.indices.push_back(base + 2); m.indices.push_back(base + 3);
    }
}

void addCylinderWorld(MeshData& m, const Vec3& pBot, const Vec3& pTop, float rBot, float rTop, int segs,
                      const Vec4& color = Vec4(1, 1, 1, 1)) {
    Vec3 diff = pTop - pBot;
    float len = length(diff);
    if (len < 1e-4f) return;
    Vec3 ax = diff / len;
    Vec3 ref = std::fabs(ax.y) < 0.9f ? Vec3(0, 1, 0) : Vec3(1, 0, 0);
    Vec3 u = normalize(cross(ref, ax));
    Vec3 v = cross(ax, u);

    uint32_t base = static_cast<uint32_t>(m.vertices.size());
    for (int i = 0; i <= segs; ++i) {
        float t = static_cast<float>(i) / segs;
        float a = t * TWO_PI;
        Vec3 rad = u * std::cos(a) + v * std::sin(a);
        Vec3 pb = pBot + rad * rBot;
        Vec3 pt = pTop + rad * rTop;
        Vertex vb{}, vt{};
        vb.px = pb.x; vb.py = pb.y; vb.pz = pb.z; vb.nx = rad.x; vb.ny = rad.y; vb.nz = rad.z;
        vb.u = t * 2.0f; vb.v = 0.0f; vb.cr = color.x; vb.cg = color.y; vb.cb = color.z; vb.ca = color.w;
        vt.px = pt.x; vt.py = pt.y; vt.pz = pt.z; vt.nx = rad.x; vt.ny = rad.y; vt.nz = rad.z;
        vt.u = t * 2.0f; vt.v = len * 0.5f; vt.cr = color.x; vt.cg = color.y; vt.cb = color.z; vt.ca = color.w;
        m.vertices.push_back(vb);
        m.vertices.push_back(vt);
    }
    for (int i = 0; i < segs; ++i) {
        uint32_t a = base + static_cast<uint32_t>(i * 2);
        uint32_t b = a + 1;
        uint32_t c = a + 2;
        uint32_t d = a + 3;
        m.indices.push_back(a); m.indices.push_back(c); m.indices.push_back(b);
        m.indices.push_back(b); m.indices.push_back(c); m.indices.push_back(d);
    }
}

// ============================================================================
// 1. Chunked Road, Curbs, Shoulders, Guardrails, Gallery & Roadside Hardware
// ============================================================================
void buildTrackChunks(const Track& track, WorldMeshes& world) {
    const auto& samples = track.samples();
    const int n = static_cast<int>(samples.size());
    if (n < 4) return;

    constexpr int NUM_CHUNKS = 24;
    const int stepPerChunk = (n + NUM_CHUNKS - 1) / NUM_CHUNKS;

    for (int ch = 0; ch < NUM_CHUNKS; ++ch) {
        int iStart = ch * stepPerChunk;
        int iEnd = std::min(n, (ch + 1) * stepPerChunk);
        if (iStart >= n) break;

        MeshData asphalt;   asphalt.material = MaterialId::Asphalt;
        MeshData curb;      curb.material = MaterialId::Curb;
        MeshData shoulder;  shoulder.material = MaterialId::Terrain;
        MeshData guardrail; guardrail.material = MaterialId::Guardrail;
        MeshData concrete;  concrete.material = MaterialId::Concrete;
        MeshData archLight; archLight.material = MaterialId::StartArchLight;
        MeshData signMesh;  signMesh.material = MaterialId::SignAtlas;

        for (int i = iStart; i < iEnd; ++i) {
            const TrackSample& sA = samples[static_cast<size_t>(i)];
            const TrackSample& sB = samples[static_cast<size_t>((i + 1) % n)];

            // Exact same lateral coordinates as Track::buildCollisionGeometry so visual == physical!
            auto evalAsphaltRow = [&](const TrackSample& s, Vec3 pts[5], Vec4 cols[5]) {
                float W = s.halfWidth;
                float lat[5] = {-W, -0.5f * W, 0.0f, 0.5f * W, W};
                float hy[5]  = {0.0f, 0.03f, 0.045f, 0.03f, 0.0f};
                for (int c = 0; c < 5; ++c) {
                    pts[c] = s.pos + s.right * lat[c] + s.up * hy[c];
                    // cr = racing line rubber darkening, cg = edge/line hint, cb = drainage/edge AO, ca = exact wetness!
                    float dRace = std::fabs(lat[c] - s.raceLineOffset);
                    float rubber = (1.0f - smoothstep(0.6f, 2.8f, dRace)) * 0.55f;
                    float wetness = track.getWetnessAt(s.s, lat[c]);
                    float edgeAo = (c == 0 || c == 4) ? 0.72f : 1.0f;
                    cols[c] = {rubber, lat[c] / W, edgeAo, wetness}; // cg stores normalized lateral [-1..+1] for shader road markings!
                }
            };

            Vec3 aPts[5], bPts[5];
            Vec4 aCols[5], bCols[5];
            evalAsphaltRow(sA, aPts, aCols);
            evalAsphaltRow(sB, bPts, bCols);

            float vA = sA.s * 0.14f;
            float vB = (i + 1 == n ? track.totalLength() : sB.s) * 0.14f;
            for (int c = 0; c < 4; ++c) {
                float u0 = static_cast<float>(c) * 0.65f;
                float u1 = static_cast<float>(c + 1) * 0.65f;
                // Upward normal: cross(aPts[c+1]-aPts[c], bPts[c+1]-aPts[c]) = cross(+Right, +Tangent) = +Up!
                addQuad(asphalt, aPts[c], aPts[c + 1], bPts[c + 1], bPts[c],
                        {u0, vA}, {u1, vA}, {u1, vB}, {u0, vB},
                        aCols[c], aCols[c + 1], bCols[c + 1], bCols[c]);
            }

            // Left & Right Curbs or Drainage Gutter + Gravel/Grass Shoulders
            auto buildSideStrip = [&](bool isRight) {
                float sgn = isRight ? 1.0f : -1.0f;
                bool hasCurb = isRight ? sA.rightCurb : sA.leftCurb;

                Vec3 pA0 = sA.pos + sA.right * (sgn * sA.halfWidth);
                Vec3 pB0 = sB.pos + sB.right * (sgn * sB.halfWidth);
                Vec3 pA1 = sA.pos + sA.right * (sgn * (sA.halfWidth + 0.85f)) + sA.up * (hasCurb ? 0.03f : -0.02f);
                Vec3 pB1 = sB.pos + sB.right * (sgn * (sB.halfWidth + 0.85f)) + sB.up * (hasCurb ? 0.03f : -0.02f);
                Vec3 pA2 = sA.pos + sA.right * (sgn * (sA.halfWidth + 2.35f)) - sA.up * 0.06f;
                Vec3 pB2 = sB.pos + sB.right * (sgn * (sB.halfWidth + 2.35f)) - sB.up * 0.06f;
                Vec3 pA3 = sA.pos + sA.right * (sgn * (sA.halfWidth + 8.50f)) - sA.up * 0.45f;
                Vec3 pB3 = sB.pos + sB.right * (sgn * (sB.halfWidth + 8.50f)) - sB.up * 0.45f;

                float vcA = sA.s * 0.36f;
                float vcB = (i + 1 == n ? track.totalLength() : sB.s) * 0.36f;
                if (hasCurb) {
                    if (isRight)
                        addQuad(curb, pA0, pA1, pB1, pB0, {0, vcA}, {1, vcA}, {1, vcB}, {0, vcB},
                                Vec4(1, 1, 1, 1), Vec4(1, 1, 1, 1), Vec4(1, 1, 1, 1), Vec4(1, 1, 1, 1));
                    else
                        addQuad(curb, pA1, pA0, pB0, pB1, {1, vcA}, {0, vcA}, {0, vcB}, {1, vcB},
                                Vec4(1, 1, 1, 1), Vec4(1, 1, 1, 1), Vec4(1, 1, 1, 1), Vec4(1, 1, 1, 1));
                } else {
                    Vec4 gutterCol(0.76f, 0.74f, 0.70f, 1.0f);
                    if (isRight)
                        addQuad(concrete, pA0, pA1, pB1, pB0, {0, vA}, {0.4f, vA}, {0.4f, vB}, {0, vB},
                                gutterCol, gutterCol, gutterCol, gutterCol);
                    else
                        addQuad(concrete, pA1, pA0, pB0, pB1, {0.4f, vA}, {0, vA}, {0, vB}, {0.4f, vB},
                                gutterCol, gutterCol, gutterCol, gutterCol);
                }

                // Gravel shoulder + grassy runoff skirt seamlessly tucking into terrain!
                Vec4 gravCol(0.74f, 0.68f, 0.56f, 0.0f);
                Vec4 grassCol(0.58f, 0.66f, 0.44f, 1.0f);
                if (isRight) {
                    addQuad(shoulder, pA1, pA2, pB2, pB1, {0, vA}, {0.6f, vA}, {0.6f, vB}, {0, vB}, gravCol, gravCol, gravCol, gravCol);
                    addQuad(shoulder, pA2, pA3, pB3, pB2, {0.6f, vA}, {1.6f, vA}, {1.6f, vB}, {0.6f, vB}, gravCol, grassCol, grassCol, gravCol);
                } else {
                    addQuad(shoulder, pA2, pA1, pB1, pB2, {0.6f, vA}, {0, vA}, {0, vB}, {0.6f, vB}, gravCol, gravCol, gravCol, gravCol);
                    addQuad(shoulder, pA3, pA2, pB2, pB3, {1.6f, vA}, {0.6f, vA}, {0.6f, vB}, {1.6f, vB}, grassCol, gravCol, gravCol, grassCol);
                }
            };
            buildSideStrip(false);
            buildSideStrip(true);

            // Guardrails & Concrete Jersey Barriers (outside gallery)
            if (!sA.isGallery) {
                for (int side = -1; side <= 1; side += 2) {
                    float sx = static_cast<float>(side);
                    float offA = sx * (sA.halfWidth + 2.25f);
                    float offB = sx * (sB.halfWidth + 2.25f);
                    Vec3 gA = sA.pos + sA.right * offA;
                    Vec3 gB = sB.pos + sB.right * offB;

                    // Pit wall concrete barrier near Start/Finish straight (s < 160m or s > len-90m), W-beam guardrail elsewhere!
                    bool isPitConcrete = (sA.s < 140.0f || sA.s > track.totalLength() - 80.0f) && (side > 0);
                    if (isPitConcrete) {
                        // Sculpted concrete Jersey barrier (height 1.05m, thickness 0.45m)
                        Vec3 mid = (gA + gB) * 0.5f + sA.up * 0.50f;
                        float segLen = length(gB - gA);
                        Vec3 fwd = normalizeSafe(gB - gA, sA.tangent);
                        Vec3 rgt = normalizeSafe(cross(Vec3(0, 1, 0), fwd), sA.right);
                        Quat q = Quat::fromBasis(rgt, cross(fwd, rgt), fwd);
                        addBoxWorld(concrete, mid, {0.24f, 0.52f, segLen * 0.52f}, q, {0.88f, 0.87f, 0.84f, 1.0f});
                    } else {
                        // Continuous W-beam corrugated metallic guardrail ribbon (height 0.42m..0.82m)
                        Vec3 b0 = gA + Vec3(0, 0.42f, 0);
                        Vec3 t0 = gA + Vec3(0, 0.82f, 0);
                        Vec3 b1 = gB + Vec3(0, 0.42f, 0);
                        Vec3 t1 = gB + Vec3(0, 0.82f, 0);
                        Vec3 inOff = -sA.right * (sx * 0.08f);
                        // Front (track-facing) face + top cap + back face
                        if (side > 0) {
                            addQuad(guardrail, b0 + inOff, t0 + inOff, t1 + inOff, b1 + inOff,
                                    {vA * 2.5f, 0}, {vA * 2.5f, 1}, {vB * 2.5f, 1}, {vB * 2.5f, 0},
                                    Vec4(1, 1, 1, 1), Vec4(1, 1, 1, 1), Vec4(1, 1, 1, 1), Vec4(1, 1, 1, 1));
                            addQuad(guardrail, b1, t1, t0, b0,
                                    {vB * 2.5f, 0}, {vB * 2.5f, 1}, {vA * 2.5f, 1}, {vA * 2.5f, 0},
                                    Vec4(0.85f, 0.85f, 0.85f, 1), Vec4(0.85f, 0.85f, 0.85f, 1), Vec4(0.85f, 0.85f, 0.85f, 1), Vec4(0.85f, 0.85f, 0.85f, 1));
                            addQuad(guardrail, t0 + inOff, t0, t1, t1 + inOff,
                                    {vA * 2.5f, 0}, {vA * 2.5f, 0.25f}, {vB * 2.5f, 0.25f}, {vB * 2.5f, 0},
                                    Vec4(1, 1, 1, 1), Vec4(1, 1, 1, 1), Vec4(1, 1, 1, 1), Vec4(1, 1, 1, 1));
                        } else {
                            addQuad(guardrail, b1 + inOff, t1 + inOff, t0 + inOff, b0 + inOff,
                                    {vB * 2.5f, 0}, {vB * 2.5f, 1}, {vA * 2.5f, 1}, {vA * 2.5f, 0},
                                    Vec4(1, 1, 1, 1), Vec4(1, 1, 1, 1), Vec4(1, 1, 1, 1), Vec4(1, 1, 1, 1));
                            addQuad(guardrail, b0, t0, t1, b1,
                                    {vA * 2.5f, 0}, {vA * 2.5f, 1}, {vB * 2.5f, 1}, {vB * 2.5f, 0},
                                    Vec4(0.85f, 0.85f, 0.85f, 1), Vec4(0.85f, 0.85f, 0.85f, 1), Vec4(0.85f, 0.85f, 0.85f, 1), Vec4(0.85f, 0.85f, 0.85f, 1));
                            addQuad(guardrail, t0, t0 + inOff, t1 + inOff, t1,
                                    {vA * 2.5f, 0}, {vA * 2.5f, 0.25f}, {vB * 2.5f, 0.25f}, {vB * 2.5f, 0},
                                    Vec4(1, 1, 1, 1), Vec4(1, 1, 1, 1), Vec4(1, 1, 1, 1), Vec4(1, 1, 1, 1));
                        }

                        // Guardrail I-beam post every 2 stations (~4 m) + bright reflective amber/red delineator cap!
                        if (i % 2 == 0) {
                            addBoxWorld(guardrail, gA + Vec3(0, 0.42f, 0), {0.06f, 0.46f, 0.06f},
                                        Quat::fromBasis(sA.right, Vec3(0, 1, 0), sA.tangent), {0.58f, 0.60f, 0.63f, 1.0f});
                            if (i % 6 == 0) {
                                // Orange/red roadside delineator reflector on top of post
                                Vec4 reflCol = (side > 0) ? Vec4(1.0f, 0.35f, 0.08f, 1.0f) : Vec4(1.0f, 0.85f, 0.25f, 1.0f);
                                addBoxWorld(archLight, gA + Vec3(0, 0.90f, 0), {0.055f, 0.075f, 0.03f},
                                            Quat::fromBasis(sA.right, Vec3(0, 1, 0), sA.tangent), reflCol);
                            }
                        }

                        // Catch fence mesh posts along outer coastal cliff sweep (s in 450..820m, outer left edge)
                        if (side < 0 && sA.s > 440.0f && sA.s < 840.0f && i % 4 == 0) {
                            addBoxWorld(guardrail, gA - sA.right * 0.25f + Vec3(0, 1.45f, 0), {0.045f, 1.45f, 0.045f},
                                        Quat::fromBasis(sA.right, Vec3(0, 1, 0), sA.tangent), {0.48f, 0.50f, 0.54f, 1.0f});
                            // Horizontal steel catch-fence tension wires
                            Vec3 gNext = samples[static_cast<size_t>((i + 4) % n)].pos + samples[static_cast<size_t>((i + 4) % n)].right * (sx * (sA.halfWidth + 2.5f));
                            for (int wIdx = 0; wIdx < 4; ++wIdx) {
                                float wy = 1.25f + wIdx * 0.48f;
                                addCylinderWorld(guardrail, gA - sA.right * 0.25f + Vec3(0, wy, 0),
                                                 gNext + Vec3(0, wy, 0), 0.015f, 0.015f, 4, {0.55f, 0.58f, 0.62f, 1.0f});
                            }
                        }
                    }
                }
            } else {
                // ================================================================
                // Cliffside Covered Gallery Architecture!
                //   - -Right (driver left)  = Inland mountain cliff side -> solid architectural retaining wall
                //   - +Right (driver right) = Open sea side -> low parapet wall + rhythmic arched concrete columns!
                //   - Thick concrete roof slab at y = +5.4m casting REAL crisp shadow blocking the sun!
                // ================================================================
                float galW = sA.halfWidth + 1.55f;
                float roofH = 5.4f;

                Vec3 midA = sA.pos;
                Vec3 midB = sB.pos;
                Vec3 fwd = normalizeSafe(midB - midA, sA.tangent);
                float segLen = length(midB - midA);
                Quat qSeg = Quat::fromBasis(-sA.right, Vec3(0, 1, 0), fwd);

                // Solid roof slab (darker weathered gallery concrete for dramatic interior shade vs sunlit exit!)
                Vec3 roofCenter = (midA + midB) * 0.5f + Vec3(0, roofH + 0.45f, 0);
                addBoxWorld(concrete, roofCenter, {galW + 1.1f, 0.48f, segLen * 0.55f}, qSeg, {0.34f, 0.34f, 0.36f, 1.0f});

                // Solid inland wall (-Right / driver left side)
                Vec3 inWallPos = (midA + midB) * 0.5f - sA.right * (galW + 0.45f) + Vec3(0, roofH * 0.5f, 0);
                addBoxWorld(concrete, inWallPos, {0.50f, roofH * 0.52f, segLen * 0.55f}, qSeg, {0.42f, 0.40f, 0.38f, 1.0f});

                // Sea-side low parapet wall (+Right / driver right side, height 1.15m) opening out to the Mediterranean sea
                Vec3 seaWallPos = (midA + midB) * 0.5f + sA.right * (galW + 0.35f) + Vec3(0, 0.58f, 0);
                addBoxWorld(concrete, seaWallPos, {0.38f, 0.62f, segLen * 0.55f}, qSeg, {0.48f, 0.47f, 0.45f, 1.0f});

                // Rhythmic concrete pillars on sea side (+Right) every 5 stations (~10 m) + ceiling beams
                if (i % 5 == 0) {
                    Vec3 pillarPos = midA + sA.right * (galW + 0.35f) + Vec3(0, roofH * 0.5f, 0);
                    addBoxWorld(concrete, pillarPos, {0.48f, roofH * 0.52f, 0.55f}, qSeg, {0.50f, 0.49f, 0.47f, 1.0f});
                    // Transverse concrete ceiling girder beam
                    Vec3 beamPos = midA + Vec3(0, roofH - 0.25f, 0);
                    addBoxWorld(concrete, beamPos, {galW + 0.4f, 0.28f, 0.32f}, qSeg, {0.32f, 0.32f, 0.34f, 1.0f});
                }

                // Glowing warm-amber sodium overhead gallery lights every 9 stations (~18 m)
                if (i % 9 == 2) {
                    Vec3 lampPos = midA + Vec3(0, roofH - 0.14f, 0);
                    addBoxWorld(archLight, lampPos, {0.22f, 0.08f, 1.25f}, qSeg, {1.0f, 0.72f, 0.34f, 1.0f});
                    GalleryLight gl;
                    gl.position = midA + Vec3(0, roofH - 0.65f, 0);
                    gl.color = {1.0f, 0.68f, 0.30f};
                    gl.radius = 24.0f;
                    world.galleryLights.push_back(gl);
                }

                // Illuminated orange/black safety chevron strip along inland wall (-Right)
                if (i % 6 == 0) {
                    Vec3 stripPos = midA - sA.right * (galW - 0.08f) + Vec3(0, 1.15f, 0);
                    Vec3 p0 = stripPos - fwd * 1.1f - Vec3(0, 0.24f, 0);
                    Vec3 p1 = stripPos + fwd * 1.1f - Vec3(0, 0.24f, 0);
                    Vec3 p2 = stripPos + fwd * 1.1f + Vec3(0, 0.24f, 0);
                    Vec3 p3 = stripPos - fwd * 1.1f + Vec3(0, 0.24f, 0);
                    addQuad(signMesh, p0, p1, p2, p3,
                            {0.0f, 1.0f}, {0.5f, 1.0f}, {0.5f, 0.75f}, {0.0f, 0.75f},
                            Vec4(1, 1, 1, 1), Vec4(1, 1, 1, 1), Vec4(1, 1, 1, 1), Vec4(1, 1, 1, 1));
                }
            }

            // Roadside Light Poles + Sagging Utility Cables (along Start Straight, Marina & selected bends)
            bool hasLamps = (!sA.isGallery) && ((sA.s < 430.0f) || (sA.s > track.totalLength() - 180.0f) ||
                                                (sA.s > track.hairpinApexS() - 220.0f && sA.s < track.hairpinApexS() + 140.0f));
            if (hasLamps && i % 16 == 0) {
                float side = (sA.s < 430.0f) ? -1.0f : 1.0f;
                Vec3 basePos = sA.pos + sA.right * (side * (sA.halfWidth + 2.85f));
                Vec3 topPos  = basePos + Vec3(0, 7.6f, 0);
                Vec3 armEnd  = topPos - sA.right * (side * 2.1f) + Vec3(0, 0.35f, 0);
                addCylinderWorld(guardrail, basePos, topPos, 0.11f, 0.07f, 8, {0.35f, 0.37f, 0.40f, 1.0f});
                addCylinderWorld(guardrail, topPos, armEnd, 0.06f, 0.045f, 6, {0.35f, 0.37f, 0.40f, 1.0f});
                addBoxWorld(archLight, armEnd - Vec3(0, 0.06f, 0), {0.16f, 0.05f, 0.35f},
                            Quat::fromBasis(sA.right, Vec3(0, 1, 0), sA.tangent), {1.0f, 0.88f, 0.65f, 1.0f});

                // Sagging catenary utility cable to next lamp pole (16 stations ahead!)
                int nextIdx = (i + 16) % n;
                const TrackSample& sNext = samples[static_cast<size_t>(nextIdx)];
                bool nextHasLamps = (!sNext.isGallery) && ((sNext.s < 430.0f) || (sNext.s > track.totalLength() - 180.0f) ||
                                                           (sNext.s > track.hairpinApexS() - 220.0f && sNext.s < track.hairpinApexS() + 140.0f));
                if (nextHasLamps && std::fabs(sNext.s - sA.s) < 60.0f) {
                    Vec3 p0 = topPos - Vec3(0, 0.45f, 0);
                    Vec3 p1 = sNext.pos + sNext.right * (side * (sNext.halfWidth + 2.85f)) + Vec3(0, 7.15f, 0);
                    Vec3 prevC = p0;
                    for (int seg = 1; seg <= 5; ++seg) {
                        float t = static_cast<float>(seg) / 5.0f;
                        float sag = std::sin(t * PI) * 0.85f;
                        Vec3 currC = lerp(p0, p1, t) - Vec3(0, sag, 0);
                        addCylinderWorld(guardrail, prevC, currC, 0.018f, 0.018f, 4, {0.12f, 0.13f, 0.15f, 1.0f});
                        prevC = currC;
                    }
                }
            }

            // Sharp Corner Yellow/Black Chevron Arrows (>>>) on outer guardrail!
            if (!sA.isGallery && std::fabs(sA.curvature) > 0.0115f && i % 5 == 0) {
                // Place on outer side of curve (left side for right turns curv>0, right side for left turns curv<0)
                float outerSide = (sA.curvature > 0.0f) ? -1.0f : 1.0f;
                Vec3 signPos = sA.pos + sA.right * (outerSide * (sA.halfWidth + 2.65f)) + Vec3(0, 1.35f, 0);
                // Metal post
                addCylinderWorld(guardrail, signPos - Vec3(0, 1.45f, 0), signPos, 0.045f, 0.045f, 6, {0.42f, 0.44f, 0.46f, 1.0f});
                // Face approaching drivers (-tangent tilted slightly inward)
                Vec3 faceN = normalize(-sA.tangent - sA.right * (outerSide * 0.35f));
                Vec3 faceR = normalize(cross(Vec3(0, 1, 0), faceN));
                Vec3 faceU = {0, 1, 0};
                float hw = 0.58f, hh = 0.46f;
                // Flip UV horizontally when turn direction flips so chevron arrow points into the turn!
                float uL = (sA.curvature > 0.0f) ? 0.75f : 1.0f;
                float uR = (sA.curvature > 0.0f) ? 1.0f  : 0.75f;
                addQuad(signMesh,
                        signPos - faceR * hw - faceU * hh, signPos + faceR * hw - faceU * hh,
                        signPos + faceR * hw + faceU * hh, signPos - faceR * hw + faceU * hh,
                        {uL, 0.5f}, {uR, 0.5f}, {uR, 0.0f}, {uL, 0.0f},
                        Vec4(1, 1, 1, 1), Vec4(1, 1, 1, 1), Vec4(1, 1, 1, 1), Vec4(1, 1, 1, 1));
            }
        }

        auto pushIfValid = [&](MeshData& m, bool preserveNorm) {
            if (!m.vertices.empty()) {
                computeMeshNormalsAndTangents(m, preserveNorm);
                world.staticMeshes.push_back(std::move(m));
            }
        };
        pushIfValid(asphalt, false);
        pushIfValid(curb, false);
        pushIfValid(shoulder, false);
        pushIfValid(guardrail, true);
        pushIfValid(concrete, true);
        pushIfValid(archLight, true);
        pushIfValid(signMesh, true);
    }
}

// ============================================================================
// 2. Iconic Start/Finish Arch, Countdown Lights, Grandstand & 150/100/50m Boards
// ============================================================================
void buildLandmarksAndSigns(const Track& track, WorldMeshes& world) {
    MeshData archMetal; archMetal.material = MaterialId::Guardrail;
    MeshData archSign;  archSign.material = MaterialId::SignAtlas;
    MeshData archGlow;  archGlow.material = MaterialId::StartArchLight;
    MeshData concrete;  concrete.material = MaterialId::Concrete;
    MeshData villaWall; villaWall.material = MaterialId::VillaWall;
    MeshData villaRoof; villaRoof.material = MaterialId::VillaRoof;

    // 2a. Iconic Start/Finish Arch placed right at s = 0.0 m (14 m directly ahead of Start Grid!)
    {
        TrackSample s0 = track.sampleAtS(0.0f);
        float spanHalf = s0.halfWidth + 2.4f; // ~8.2 m half-span
        float archH = 6.2f;
        Quat q = Quat::fromBasis(-s0.right, Vec3(0, 1, 0), s0.tangent);

        // Sculpted twin vertical towers with angled buttress legs
        for (int side = -1; side <= 1; side += 2) {
            float sx = static_cast<float>(side);
            Vec3 towerBase = s0.pos + s0.right * (sx * spanHalf);
            addBoxWorld(concrete,  towerBase + Vec3(0, 0.85f, 0), {0.72f, 0.90f, 1.05f}, q, {0.72f, 0.70f, 0.68f, 1.0f});
            addBoxWorld(archMetal, towerBase + Vec3(0, archH * 0.52f, 0), {0.42f, archH * 0.52f, 0.65f}, q, {0.82f, 0.84f, 0.88f, 1.0f});
            // Angled support strut
            addBoxWorld(archMetal, towerBase + s0.right * (sx * 0.55f) + Vec3(0, archH * 0.42f, 0),
                        {0.18f, archH * 0.44f, 0.24f}, q * Quat::fromAxisAngle({0, 0, 1}, sx * 0.14f), {0.45f, 0.48f, 0.52f, 1.0f});
        }

        // Overhead truss bridge box
        Vec3 bridgeCenter = s0.pos + Vec3(0, archH, 0);
        addBoxWorld(archMetal, bridgeCenter, {spanHalf + 0.5f, 0.85f, 0.85f}, q, {0.22f, 0.25f, 0.30f, 1.0f});

        // Front & Rear "SOLARIS CORSA" Banners (UV [0..0.5, 0.5..0.75] in SignAtlas)
        float bw = spanHalf - 0.5f;
        float bh = 0.76f;
        Vec3 frontFace = bridgeCenter - s0.tangent * 0.87f; // Facing Start Grid (-tangent)!
        addQuad(archSign,
                frontFace - s0.right * bw - Vec3(0, bh, 0), frontFace + s0.right * bw - Vec3(0, bh, 0),
                frontFace + s0.right * bw + Vec3(0, bh, 0), frontFace - s0.right * bw + Vec3(0, bh, 0),
                {0.0f, 0.75f}, {0.5f, 0.75f}, {0.5f, 0.50f}, {0.0f, 0.50f},
                Vec4(1, 1, 1, 1), Vec4(1, 1, 1, 1), Vec4(1, 1, 1, 1), Vec4(1, 1, 1, 1));
        Vec3 rearFace = bridgeCenter + s0.tangent * 0.87f;
        addQuad(archSign,
                rearFace + s0.right * bw - Vec3(0, bh, 0), rearFace - s0.right * bw - Vec3(0, bh, 0),
                rearFace - s0.right * bw + Vec3(0, bh, 0), rearFace + s0.right * bw + Vec3(0, bh, 0),
                {0.0f, 0.75f}, {0.5f, 0.75f}, {0.5f, 0.50f}, {0.0f, 0.50f},
                Vec4(1, 1, 1, 1), Vec4(1, 1, 1, 1), Vec4(1, 1, 1, 1), Vec4(1, 1, 1, 1));

        // 3 BRIGHT LUMINOUS LIGHT STRIPS along the arch underside & face!
        // These cast vivid glowing light ribbons across the coupe's crimson hood, roof, and trunk in the live cubemap!
        for (int sIdx = -1; sIdx <= 1; ++sIdx) {
            Vec3 stripPos = bridgeCenter + Vec3(0, -0.88f, 0) + s0.tangent * (sIdx * 0.52f);
            addBoxWorld(archGlow, stripPos, {spanHalf - 0.6f, 0.06f, 0.14f}, q, {1.0f, 0.96f, 0.88f, 1.0f});
        }
        // Bright top-edge light accent strip on the arch facing the start grid
        addBoxWorld(archGlow, frontFace + Vec3(0, bh + 0.12f, -0.02f), {spanHalf - 0.2f, 0.08f, 0.06f}, q, {1.0f, 0.92f, 0.74f, 1.0f});

        // 5 Motorsport Start Light Pods hanging beneath the arch!
        for (int k = -2; k <= 2; ++k) {
            Vec3 podPos = bridgeCenter + s0.right * (k * 0.82f) - Vec3(0, 1.18f, 0) - s0.tangent * 0.72f;
            addBoxWorld(archMetal, podPos, {0.22f, 0.30f, 0.14f}, q, {0.10f, 0.11f, 0.13f, 1.0f});
            addBoxWorld(archGlow,  podPos - s0.tangent * 0.15f, {0.14f, 0.14f, 0.03f}, q, {1.0f, 0.22f, 0.12f, 1.0f});
            world.startArchLampPositions.push_back(podPos - s0.tangent * 0.16f);
        }

        // Checkered Start/Finish Line painted strip directly on road at s = 0!
        Vec3 fl0 = s0.pos - s0.right * s0.halfWidth - s0.tangent * 0.9f + s0.up * 0.062f;
        Vec3 fl1 = s0.pos + s0.right * s0.halfWidth - s0.tangent * 0.9f + s0.up * 0.062f;
        Vec3 fl2 = s0.pos + s0.right * s0.halfWidth + s0.tangent * 0.9f + s0.up * 0.062f;
        Vec3 fl3 = s0.pos - s0.right * s0.halfWidth + s0.tangent * 0.9f + s0.up * 0.062f;
        addQuad(archSign, fl0, fl1, fl2, fl3,
                {0.75f, 0.50f}, {1.00f, 0.50f}, {1.00f, 0.75f}, {0.75f, 0.75f},
                Vec4(0.92f, 0.92f, 0.90f, 1), Vec4(0.92f, 0.92f, 0.90f, 1), Vec4(0.92f, 0.92f, 0.90f, 1), Vec4(0.92f, 0.92f, 0.90f, 1));

        // Pit-side spectator terrace & timing booth beside Start Straight (+Right side at s = +26m)
        TrackSample sPit = track.sampleAtS(26.0f);
        Quat qPit = Quat::fromBasis(-sPit.right, Vec3(0, 1, 0), sPit.tangent);
        Vec3 pitPos = sPit.pos + sPit.right * (sPit.halfWidth + 7.5f);
        addBoxWorld(villaWall, pitPos + Vec3(0, 2.2f, 0), {3.5f, 2.4f, 14.0f}, qPit, {0.92f, 0.89f, 0.83f, 1.0f});
        addBoxWorld(archMetal, pitPos + Vec3(0, 4.7f, 0) - sPit.right * 1.4f, {5.2f, 0.22f, 14.8f}, qPit, {0.22f, 0.26f, 0.34f, 1.0f});
        // Glowing race-control strip along pit awning
        addBoxWorld(archGlow,  pitPos + Vec3(0, 4.45f, 0) - sPit.right * 5.8f, {0.10f, 0.10f, 13.5f}, qPit, {1.0f, 0.90f, 0.72f, 1.0f});
    }

    // 2b. Authentic 150 m, 100 m, and 50 m Hairpin Braking Distance Boards!
    for (size_t idx = 0; idx < track.brakingMarkers().size(); ++idx) {
        const BrakingMarker& bm = track.brakingMarkers()[idx];
        Vec3 boardCenter = bm.pos + Vec3(0, 1.55f, 0);
        // Twin galvanized steel posts
        addCylinderWorld(archMetal, bm.pos - bm.right * 0.45f, boardCenter - bm.right * 0.45f, 0.045f, 0.045f, 6);
        addCylinderWorld(archMetal, bm.pos + bm.right * 0.45f, boardCenter + bm.right * 0.45f, 0.045f, 0.045f, 6);
        // Board backing
        Quat qb = Quat::fromBasis(-bm.right, Vec3(0, 1, 0), bm.forward);
        addBoxWorld(archMetal, boardCenter + bm.forward * 0.04f, {0.72f, 0.72f, 0.03f}, qb, {0.35f, 0.37f, 0.40f, 1.0f});

        // Front face facing approaching driver (-bm.forward) with exact UV quadrant for 150 / 100 / 50!
        float u0 = static_cast<float>(idx) * 0.25f;
        float u1 = u0 + 0.25f;
        Vec3 fc = boardCenter - bm.forward * 0.01f;
        addQuad(archSign,
                fc - bm.right * 0.72f - Vec3(0, 0.72f, 0), fc + bm.right * 0.72f - Vec3(0, 0.72f, 0),
                fc + bm.right * 0.72f + Vec3(0, 0.72f, 0), fc - bm.right * 0.72f + Vec3(0, 0.72f, 0),
                {u0, 0.50f}, {u1, 0.50f}, {u1, 0.00f}, {u0, 0.00f},
                Vec4(1, 1, 1, 1), Vec4(1, 1, 1, 1), Vec4(1, 1, 1, 1), Vec4(1, 1, 1, 1));
    }

    // 2c. Mediterranean Hillside Whitewashed Villas (terracotta pitched roofs!) + Coastal Lighthouse + Marina Pier!
    auto addVilla = [&](float vx, float vz, float yaw, float scale) {
        float vy = track.evalTerrainHeight(vx, vz);
        if (vy < 6.0f) return;
        Quat q = Quat::fromAxisAngle({0, 1, 0}, yaw);
        Vec3 p(vx, vy, vz);
        // Stone plinth foundation sunk deep into slope so ZERO floating!
        addBoxWorld(concrete, p + Vec3(0, -1.5f * scale, 0), {5.2f * scale, 3.0f * scale, 4.0f * scale}, q, {0.72f, 0.68f, 0.60f, 1.0f});
        // Sunlit warm whitewashed stucco main volume
        addBoxWorld(villaWall, p + Vec3(0, 2.5f * scale, 0), {4.8f * scale, 2.6f * scale, 3.6f * scale}, q, {0.95f, 0.91f, 0.83f, 1.0f});
        // Secondary side wing
        addBoxWorld(villaWall, p + q.rotate({4.2f * scale, 1.9f * scale, 1.2f * scale}), {2.6f * scale, 2.0f * scale, 2.5f * scale}, q, {0.92f, 0.87f, 0.78f, 1.0f});
        // Warm terracotta tiled pitched roof planes
        addBoxWorld(villaRoof, p + q.rotate({0.0f, 5.55f * scale, -1.7f * scale}), {5.2f * scale, 0.25f * scale, 2.3f * scale},
                    q * Quat::fromAxisAngle({1, 0, 0}, 0.34f), {0.74f, 0.34f, 0.20f, 1.0f});
        addBoxWorld(villaRoof, p + q.rotate({0.0f, 5.55f * scale,  1.7f * scale}), {5.2f * scale, 0.25f * scale, 2.3f * scale},
                    q * Quat::fromAxisAngle({1, 0, 0}, -0.34f), {0.74f, 0.34f, 0.20f, 1.0f});
        addBoxWorld(villaRoof, p + q.rotate({4.2f * scale, 4.15f * scale, 1.2f * scale}), {2.9f * scale, 0.25f * scale, 2.8f * scale},
                    q, {0.72f, 0.32f, 0.19f, 1.0f});
    };

    // Carefully placed coastal villas on scenic overlooks (checked safely off-road)
    addVilla(-72.0f,  160.0f,  0.45f, 1.3f); // Left hillside overlooking Start Straight
    addVilla(-95.0f,  295.0f, -0.30f, 1.15f);
    addVilla(155.0f,  230.0f,  1.10f, 1.4f); // Central pine ridge estate
    addVilla(225.0f,  370.0f,  2.15f, 1.2f);
    addVilla(-155.0f,  -20.0f, 0.85f, 1.35f);
    addVilla(145.0f, -210.0f, -0.75f, 1.25f);

    // Coastal Lighthouse on the sunlit headland visible ahead of Start Straight & Coastal Sweep!
    {
        float lx = 265.0f, lz = 615.0f;
        float ly = std::max(4.0f, track.evalTerrainHeight(lx, lz));
        addBoxWorld(concrete, {lx, ly - 3.0f, lz}, {4.5f, 4.0f, 4.5f}, Quat::identity(), {0.70f, 0.67f, 0.62f, 1.0f});
        addCylinderWorld(villaWall, {lx, ly + 0.5f, lz}, {lx, ly + 22.0f, lz}, 2.4f, 1.65f, 14, {0.96f, 0.95f, 0.92f, 1.0f});
        addCylinderWorld(villaRoof, {lx, ly + 11.0f, lz}, {lx, ly + 15.0f, lz}, 2.08f, 1.94f, 14, {0.78f, 0.18f, 0.14f, 1.0f});
        addCylinderWorld(archGlow,  {lx, ly + 22.0f, lz}, {lx, ly + 24.4f, lz}, 1.45f, 1.45f, 12, {1.0f, 0.92f, 0.68f, 1.0f});
        addCylinderWorld(villaRoof, {lx, ly + 24.4f, lz}, {lx, ly + 26.8f, lz}, 1.75f, 0.15f, 12, {0.74f, 0.22f, 0.16f, 1.0f});
    }

    // Marina Stone/Timber Pier in the Hairpin Cove (Y = 1.4m above sea!)
    {
        Vec3 pierCenter(-30.0f, 1.35f, -535.0f);
        addBoxWorld(concrete, pierCenter, {4.5f, 1.4f, 24.0f}, Quat::fromAxisAngle({0, 1, 0}, 0.22f), {0.74f, 0.70f, 0.62f, 1.0f});
        // Small marina boathouse & beacon
        addBoxWorld(villaWall, pierCenter + Vec3(0, 3.0f, -15.0f), {3.2f, 1.8f, 4.2f}, Quat::fromAxisAngle({0, 1, 0}, 0.22f));
        addBoxWorld(villaRoof, pierCenter + Vec3(0, 5.0f, -15.0f), {3.6f, 0.3f, 4.6f}, Quat::fromAxisAngle({0, 1, 0}, 0.22f));
    }

    auto push = [&](MeshData& m) {
        if (!m.vertices.empty()) {
            computeMeshNormalsAndTangents(m, true);
            world.staticMeshes.push_back(std::move(m));
        }
    };
    push(archMetal);
    push(archSign);
    push(archGlow);
    push(concrete);
    push(villaWall);
    push(villaRoof);
}

// ============================================================================
// 3. Chunked Coastal Mountain Terrain, Distant Horizon Mountains & Sea
// ============================================================================
void buildTerrainAndSea(const Track& track, WorldMeshes& world) {
    // 3a. Main Terrain Heightfield divided into 8x8 frustum-culled chunks (dense 256x256 grid!)
    const float minX = -680.0f, maxX = 960.0f;
    const float minZ = -840.0f, maxZ = 940.0f;
    constexpr int CHUNKS = 8;
    constexpr int CELLS_PER_CHUNK = 32; // 256x256 (~6.4m resolution — crisp curves, zero road poke-through!)

    const float chunkW = (maxX - minX) / CHUNKS;
    const float chunkD = (maxZ - minZ) / CHUNKS;

    for (int cz = 0; cz < CHUNKS; ++cz) {
        for (int cx = 0; cx < CHUNKS; ++cx) {
            MeshData tm;
            tm.material = MaterialId::Terrain;

            float x0 = minX + cx * chunkW;
            float z0 = minZ + cz * chunkD;
            float dx = chunkW / CELLS_PER_CHUNK;
            float dz = chunkD / CELLS_PER_CHUNK;

            int stride = CELLS_PER_CHUNK + 1;
            tm.vertices.reserve(static_cast<size_t>(stride * stride));

            for (int iz = 0; iz <= CELLS_PER_CHUNK; ++iz) {
                float z = z0 + iz * dz;
                for (int ix = 0; ix <= CELLS_PER_CHUNK; ++ix) {
                    float x = x0 + ix * dx;
                    float roadBlend = 0.0f, cliffF = 0.0f;
                    float y = track.evalTerrainHeight(x, z, &roadBlend, &cliffF);

                    // Compute analytic central-difference normal for crisp lighting & slope blending
                    float eps = 2.0f;
                    float hL = track.evalTerrainHeight(x - eps, z);
                    float hR = track.evalTerrainHeight(x + eps, z);
                    float hD = track.evalTerrainHeight(x, z - eps);
                    float hU = track.evalTerrainHeight(x, z + eps);
                    Vec3 n = normalize(Vec3(hL - hR, 2.0f * eps, hD - hU));

                    // Vertex color packs terrain blending weights for shader:
                    //   cr = limestone cliff rock weight (steep slopes + rock cuts!)
                    //   cg = coastal sand / pale shore rock near sea level (y < 4.5m)
                    //   cb = sunlit grass variation tint
                    //   ca = ambient occlusion
                    float slopeRock = smoothstep(0.84f, 0.56f, n.y);
                    float rockWeight = saturate(std::max(slopeRock, cliffF));
                    float shoreWeight = (1.0f - smoothstep(0.5f, 6.0f, y));
                    float grassVar = noise::fbm2D(x * 0.015f, z * 0.015f, 3, 444u);

                    Vertex v{};
                    v.px = x; v.py = y; v.pz = z;
                    v.nx = n.x; v.ny = n.y; v.nz = n.z;
                    v.u = x * 0.045f; v.v = z * 0.045f;
                    v.cr = rockWeight;
                    v.cg = shoreWeight;
                    v.cb = grassVar;
                    v.ca = 1.0f;
                    tm.vertices.push_back(v);
                }
            }

            tm.indices.reserve(static_cast<size_t>(CELLS_PER_CHUNK * CELLS_PER_CHUNK * 6));
            for (int iz = 0; iz < CELLS_PER_CHUNK; ++iz) {
                for (int ix = 0; ix < CELLS_PER_CHUNK; ++ix) {
                    uint32_t a = static_cast<uint32_t>(iz * stride + ix);
                    uint32_t b = a + 1;
                    uint32_t c = a + static_cast<uint32_t>(stride);
                    uint32_t d = c + 1;
                    // +Y upward winding: (c-a) x (b-a) -> (0,0,+dz) x (+dx,0,0) = (0, +dx*dz, 0)!
                    tm.indices.push_back(a); tm.indices.push_back(c); tm.indices.push_back(b);
                    tm.indices.push_back(b); tm.indices.push_back(c); tm.indices.push_back(d);
                }
            }

            computeMeshNormalsAndTangents(tm, true);
            world.staticMeshes.push_back(std::move(tm));
        }
    }

    // 3b. Outer Distant Coastal Mountain Ring (radius 1100m -> 6200m so ZERO end of world EVER visible!)
    {
        MeshData dm;
        dm.material = MaterialId::CliffRock;
        constexpr int ANG_SEGS = 96;
        constexpr int RAD_RINGS = 10;
        const float radii[RAD_RINGS] = {880.0f, 1150.0f, 1500.0f, 1950.0f, 2500.0f, 3200.0f, 4000.0f, 4900.0f, 5800.0f, 6800.0f};
        Vec2 center(120.0f, 60.0f);

        for (int r = 0; r < RAD_RINGS; ++r) {
            float rad = radii[r];
            float tRad = static_cast<float>(r) / (RAD_RINGS - 1);
            for (int a = 0; a <= ANG_SEGS; ++a) {
                float ang = (static_cast<float>(a) / ANG_SEGS) * TWO_PI;
                float x = center.x + std::cos(ang) * rad;
                float z = center.y + std::sin(ang) * rad;

                // Keep open sparkling Mediterranean sea vista clear straight ahead of Start Straight (+Z, ang ~ PI/2),
                // framed by dramatic coastal headlands to the left & right and alpine ranges inland to the West (-X)!
                float inlandFactor  = smoothstep(-0.15f, -0.75f, std::cos(ang)); // Western mountain massif
                float eastCape      = std::exp(-std::pow(ang - 0.58f, 2.0f) / 0.10f) * smoothstep(0.45f, 0.85f, tRad) * 0.55f;
                float westHeadland  = std::exp(-std::pow(ang - 2.28f, 2.0f) / 0.14f) * smoothstep(0.45f, 0.85f, tRad) * 0.72f;
                float mask = saturate(inlandFactor + eastCape + westHeadland);

                float n1 = noise::fbm2D(x * 0.00075f, z * 0.00075f, 4, 707u);
                float ridge = 1.0f - std::fabs(2.0f * n1 - 1.0f);
                float edgeFade = std::sin(tRad * PI);
                float h = lerpf(-22.0f, 45.0f + (ridge * 290.0f + n1 * 180.0f) * edgeFade, mask);
                if (r == 0) h = std::min(h, track.evalTerrainHeight(x, z) - 4.0f);

                Vertex v{};
                v.px = x; v.py = h; v.pz = z;
                v.u = x * 0.004f; v.v = z * 0.004f;
                v.cr = 0.72f; v.cg = 0.74f; v.cb = 0.78f; v.ca = 1.0f;
                dm.vertices.push_back(v);
            }
        }
        int stride = ANG_SEGS + 1;
        for (int r = 0; r < RAD_RINGS - 1; ++r) {
            for (int a = 0; a < ANG_SEGS; ++a) {
                uint32_t i0 = static_cast<uint32_t>(r * stride + a);
                uint32_t i1 = i0 + 1;
                uint32_t i2 = i0 + static_cast<uint32_t>(stride);
                uint32_t i3 = i2 + 1;
                dm.indices.push_back(i0); dm.indices.push_back(i1); dm.indices.push_back(i2);
                dm.indices.push_back(i1); dm.indices.push_back(i3); dm.indices.push_back(i2);
            }
        }
        computeMeshNormalsAndTangents(dm, false);
        world.distantMountains = std::move(dm);
    }

    // 3c. Vast Animated Mediterranean Sea Plane (Y = 0.0m, 14 km across!)
    {
        MeshData sea;
        sea.material = MaterialId::SeaWater;
        constexpr int N = 48;
        const float halfSize = 7200.0f;
        for (int iz = 0; iz <= N; ++iz) {
            float tz = static_cast<float>(iz) / N * 2.0f - 1.0f;
            // Non-linear distribution: denser near coastline for accurate coastal water depth color!
            float z = signf(tz) * std::pow(std::fabs(tz), 1.65f) * halfSize + 150.0f;
            for (int ix = 0; ix <= N; ++ix) {
                float tx = static_cast<float>(ix) / N * 2.0f - 1.0f;
                float x = signf(tx) * std::pow(std::fabs(tx), 1.65f) * halfSize + 150.0f;
                // Compute shallow water factor near shore (terrain height close to 0)
                float th = (std::fabs(x) < 1200.0f && std::fabs(z) < 1200.0f) ? track.evalTerrainHeight(x, z) : -20.0f;
                float shallow = saturate(1.0f - (-th / 12.0f));
                Vertex v{};
                v.px = x; v.py = 0.0f; v.pz = z;
                v.nx = 0.0f; v.ny = 1.0f; v.nz = 0.0f;
                v.tx = 1.0f; v.ty = 0.0f; v.tz = 0.0f; v.tw = 1.0f;
                v.u = x * 0.025f; v.v = z * 0.025f;
                v.cr = shallow; v.cg = 1.0f; v.cb = 1.0f; v.ca = 1.0f;
                sea.vertices.push_back(v);
            }
        }
        int stride = N + 1;
        for (int iz = 0; iz < N; ++iz) {
            for (int ix = 0; ix < N; ++ix) {
                uint32_t a = static_cast<uint32_t>(iz * stride + ix);
                uint32_t b = a + 1;
                uint32_t c = a + static_cast<uint32_t>(stride);
                uint32_t d = c + 1;
                sea.indices.push_back(a); sea.indices.push_back(c); sea.indices.push_back(b);
                sea.indices.push_back(b); sea.indices.push_back(c); sea.indices.push_back(d);
            }
        }
        computeMeshNormalsAndTangents(sea, true);
        world.seaMesh = std::move(sea);
    }
}

// ============================================================================
// 4. Instanced Mediterranean Vegetation (Umbrella Pines, Cypresses, Shrubs, Rocks)
// ============================================================================
void buildInstancedVegetation(const Track& track, WorldMeshes& world, uint64_t seed) {
    Rng rng(seed ^ 0xF011A6EULL);

    // 4a. Prototype Mesh: Mediterranean Umbrella Stone Pine (sculpted leaning trunk + branching + layered foliage cards)
    InstancedPropBatch pineTrunks;
    pineTrunks.mesh.material = MaterialId::WoodBark;
    {
        // Slightly curved trunk + 3 upper crown branches
        addCylinderWorld(pineTrunks.mesh, {0, -0.4f, 0}, {0.18f, 3.6f, 0.08f}, 0.34f, 0.22f, 7);
        addCylinderWorld(pineTrunks.mesh, {0.18f, 3.5f, 0.08f}, {0.35f, 7.2f, -0.05f}, 0.22f, 0.14f, 7);
        addCylinderWorld(pineTrunks.mesh, {0.26f, 5.8f, 0.0f},  { 1.85f, 7.6f,  0.75f}, 0.13f, 0.06f, 5);
        addCylinderWorld(pineTrunks.mesh, {0.26f, 6.0f, 0.0f},  {-1.75f, 7.7f,  0.55f}, 0.13f, 0.06f, 5);
        addCylinderWorld(pineTrunks.mesh, {0.26f, 6.1f, 0.0f},  { 0.10f, 7.8f, -1.80f}, 0.13f, 0.06f, 5);
        computeMeshNormalsAndTangents(pineTrunks.mesh, true);
    }

    InstancedPropBatch pineCanopy;
    pineCanopy.mesh.material = MaterialId::PineFoliage;
    pineCanopy.mesh.doubleSided = true;
    {
        // Iconic wide umbrella pine dome built from 14 intersecting angled alpha-tested needle cluster cards!
        auto addCanopyDisc = [&](const Vec3& c, float rad, float tiltX, float tiltZ, const Vec4& col) {
            Quat q = Quat::fromAxisAngle({1, 0, 0}, tiltX) * Quat::fromAxisAngle({0, 0, 1}, tiltZ);
            Vec3 r = q.rotate({rad, 0, 0});
            Vec3 f = q.rotate({0, 0, rad});
            addQuad(pineCanopy.mesh, c - r - f, c - r + f, c + r + f, c + r - f,
                    {0, 0}, {0, 1}, {1, 1}, {1, 0}, col, col, col, col);
        };
        // Fuller volumetric umbrella pine crown: domed multi-angle canopy clusters + denser vertical volume cards
        // (eliminates flat-disc edge look from roadside & chase camera angles!)
        addCanopyDisc({ 0.25f, 9.2f,  0.00f}, 2.8f,  0.10f, -0.08f, {1.04f, 1.08f, 0.98f, 1.0f});
        addCanopyDisc({ 0.30f, 8.6f,  0.10f}, 3.6f, -0.14f,  0.12f, {0.94f, 0.98f, 0.88f, 1.0f});
        addCanopyDisc({ 1.65f, 8.1f,  0.85f}, 2.5f,  0.34f, -0.36f, {0.95f, 1.00f, 0.89f, 1.0f});
        addCanopyDisc({-1.55f, 8.2f,  0.65f}, 2.6f,  0.30f,  0.38f, {0.88f, 0.94f, 0.84f, 1.0f});
        addCanopyDisc({ 0.15f, 8.1f, -1.65f}, 2.5f, -0.36f,  0.10f, {0.86f, 0.92f, 0.83f, 1.0f});
        addCanopyDisc({ 0.25f, 8.0f,  1.60f}, 2.3f,  0.38f, -0.12f, {0.90f, 0.95f, 0.86f, 1.0f});
        addCanopyDisc({ 0.20f, 7.2f,  0.05f}, 3.3f,  0.06f,  0.04f, {0.62f, 0.70f, 0.60f, 1.0f});
        // 6 intersecting angled vertical & pitched dome volume cards for lush silhouettes from every angle
        for (int k = 0; k < 6; ++k) {
            float a = static_cast<float>(k) * (PI / 3.0f);
            Vec3 r{std::cos(a) * 3.35f, 0.0f, std::sin(a) * 3.35f};
            Vec3 u{0.0f, 1.85f, 0.0f};
            Vec3 c{0.25f + std::cos(a + 1.1f) * 0.45f, 8.25f, std::sin(a + 1.1f) * 0.45f};
            float shade = (k % 2 == 0) ? 0.92f : 0.78f;
            Vec4 col(0.84f * shade, 0.92f * shade, 0.80f * shade, 1.0f);
            addQuad(pineCanopy.mesh, c - r - u, c + r - u, c + r + u, c - r + u,
                    {0, 0}, {1, 0}, {1, 1}, {0, 1}, col, col, col, col);
        }
        computeMeshNormalsAndTangents(pineCanopy.mesh, true);
    }

    // 4b. Prototype Mesh: Tall Slender Italian Cypress (iconic Riviera vertical silhouette!)
    InstancedPropBatch cypressBatch;
    cypressBatch.mesh.material = MaterialId::PineFoliage;
    cypressBatch.mesh.doubleSided = true;
    {
        for (int tier = 0; tier < 5; ++tier) {
            float y = 1.6f + tier * 1.9f;
            float w = lerpf(1.25f, 0.48f, static_cast<float>(tier) / 4.0f);
            float h = 1.65f;
            for (int k = 0; k < 3; ++k) {
                float a = static_cast<float>(k) * (PI / 3.0f) + tier * 0.4f;
                Vec3 r{std::cos(a) * w, 0.0f, std::sin(a) * w};
                Vec3 u{0.0f, h, 0.0f};
                Vec3 c{0.0f, y, 0.0f};
                float shade = lerpf(0.65f, 1.05f, static_cast<float>(tier) / 4.0f);
                Vec4 col(0.76f * shade, 0.92f * shade, 0.72f * shade, 1.0f);
                addQuad(cypressBatch.mesh, c - r - u, c + r - u, c + r + u, c - r + u,
                        {0, 0}, {1, 0}, {1, 1}, {0, 1}, col, col, col, col);
            }
        }
        computeMeshNormalsAndTangents(cypressBatch.mesh, true);
    }

    // 4c. Prototype Mesh: Coastal Shrub / Olive Bush
    InstancedPropBatch bushBatch;
    bushBatch.mesh.material = MaterialId::PineFoliage;
    bushBatch.mesh.doubleSided = true;
    {
        for (int k = 0; k < 4; ++k) {
            float a = static_cast<float>(k) * (PI * 0.25f);
            Vec3 r{std::cos(a) * 1.45f, 0.0f, std::sin(a) * 1.45f};
            Vec3 u{0.0f, 1.05f, 0.0f};
            Vec3 c{0.0f, 0.85f, 0.0f};
            Vec4 col(0.88f, 0.94f, 0.72f, 1.0f);
            addQuad(bushBatch.mesh, c - r - u, c + r - u, c + r + u, c - r + u,
                    {0, 0}, {1, 0}, {1, 1}, {0, 1}, col, col, col, col);
        }
        addQuad(bushBatch.mesh, {-1.3f, 1.25f, -1.3f}, {-1.3f, 1.25f, 1.3f}, {1.3f, 1.25f, 1.3f}, {1.3f, 1.25f, -1.3f},
                {0, 0}, {0, 1}, {1, 1}, {1, 0},
                Vec4(0.96f, 1.0f, 0.80f, 1), Vec4(0.96f, 1.0f, 0.80f, 1), Vec4(0.96f, 1.0f, 0.80f, 1), Vec4(0.96f, 1.0f, 0.80f, 1));
        computeMeshNormalsAndTangents(bushBatch.mesh, true);
    }

    // 4d. Prototype Mesh: Faceted Pale Limestone Boulder
    InstancedPropBatch boulderBatch;
    boulderBatch.mesh.material = MaterialId::CliffRock;
    {
        // Sculpted icosahedral/faceted coastal rock boulder
        addBoxWorld(boulderBatch.mesh, {0, 0.35f, 0}, {1.15f, 0.75f, 0.95f}, Quat::fromAxisAngle({0.3f, 1.0f, 0.2f}, 0.4f));
        addBoxWorld(boulderBatch.mesh, {0.4f, 0.55f, 0.3f}, {0.75f, 0.58f, 0.70f}, Quat::fromAxisAngle({-0.4f, 0.8f, 0.3f}, 0.9f));
        computeMeshNormalsAndTangents(boulderBatch.mesh, false);
    }

    // Helper: strictly validates that a candidate (x, z) is safely off the road + shoulder corridor and above sea!
    auto tryPlace = [&](float x, float z, float minRoadClearance, float& outY, float& outSlopeY) -> bool {
        float y = track.evalTerrainHeight(x, z);
        if (y < 2.2f) return false; // Never underwater or on wet beach surf
        TrackProjection pr = track.projectPoint({x, y, z});
        float absLat = std::fabs(pr.lateral);
        if (absLat < pr.sample.halfWidth + minRoadClearance) return false; // ZERO trees on road/shoulders!
        if (pr.sample.galleryBlend > 0.2f && absLat < pr.sample.halfWidth + 10.0f) return false;

        // Check local terrain slope so trees don't perch on sheer vertical cliffs
        float hL = track.evalTerrainHeight(x - 1.5f, z);
        float hR = track.evalTerrainHeight(x + 1.5f, z);
        float hD = track.evalTerrainHeight(x, z - 1.5f);
        float hU = track.evalTerrainHeight(x, z + 1.5f);
        Vec3 n = normalize(Vec3(hL - hR, 3.0f, hD - hU));
        outY = y;
        outSlopeY = n.y;
        return true;
    };

    // High-density curated placement along the ENTIRE track corridor (especially first 300m, S-bends, Hairpin!)
    const auto& samples = track.samples();
    for (size_t i = 0; i < samples.size(); i += 3) {
        const TrackSample& s = samples[i];
        // Extra lushness along first 350m, Pine Canyon S-bends, and Marina Hairpin!
        bool extraLush = (s.s < 380.0f) || (s.s > 720.0f && s.s < 1260.0f) || (s.s > track.hairpinApexS() - 180.0f && s.s < track.hairpinApexS() + 180.0f);
        int tries = extraLush ? 3 : 2;
        for (int t = 0; t < tries; ++t) {
            float side = (rng.nextFloat() < 0.5f) ? -1.0f : 1.0f;
            float dist = s.halfWidth + rng.range(7.0f, 52.0f);
            Vec3 p = s.pos + s.right * (side * dist) + s.tangent * rng.range(-4.0f, 4.0f);
            float ty = 0.0f, slopeY = 1.0f;
            if (!tryPlace(p.x, p.z, 6.2f, ty, slopeY)) continue;

            float kind = rng.nextFloat();
            if (slopeY < 0.72f) {
                // Steep limestone rock cut -> place pale boulders!
                if (kind < 0.45f) {
                    float sc = rng.range(0.8f, 2.6f);
                    Quat q = Quat::fromAxisAngle({0, 1, 0}, rng.range(0.0f, TWO_PI));
                    InstanceTransform inst;
                    inst.model = Mat4::fromTRS({p.x, ty - 0.35f, p.z}, q, {sc, sc * rng.range(0.65f, 1.15f), sc});
                    float shade = rng.range(0.84f, 1.10f);
                    inst.colorTint = {shade, shade * 0.98f, shade * 0.94f, 1.0f};
                    boulderBatch.instances.push_back(inst);
                }
                continue;
            }

            if (kind < 0.46f) {
                // Mediterranean Umbrella Stone Pine
                float sc = rng.range(0.85f, 1.55f);
                Quat q = Quat::fromAxisAngle({0, 1, 0}, rng.range(0.0f, TWO_PI)) *
                         Quat::fromAxisAngle({1, 0, 0}, rng.range(-0.08f, 0.08f)) *
                         Quat::fromAxisAngle({0, 0, 1}, rng.range(-0.08f, 0.08f));
                Mat4 m = Mat4::fromTRS({p.x, ty - 0.45f, p.z}, q, {sc, sc * rng.range(0.90f, 1.18f), sc});
                Vec4 tint(rng.range(0.82f, 1.12f), rng.range(0.86f, 1.14f), rng.range(0.78f, 1.04f), 1.0f);
                pineTrunks.instances.push_back({m, {1, 1, 1, 1}});
                pineCanopy.instances.push_back({m, tint});
            } else if (kind < 0.68f) {
                // Slender Italian Cypress
                float sc = rng.range(0.80f, 1.45f);
                Quat q = Quat::fromAxisAngle({0, 1, 0}, rng.range(0.0f, TWO_PI));
                Mat4 m = Mat4::fromTRS({p.x, ty - 0.35f, p.z}, q, {sc * 0.85f, sc * rng.range(1.05f, 1.35f), sc * 0.85f});
                Vec4 tint(rng.range(0.74f, 1.00f), rng.range(0.84f, 1.08f), rng.range(0.72f, 0.96f), 1.0f);
                cypressBatch.instances.push_back({m, tint});
            } else if (kind < 0.90f) {
                // Coastal Olive / Scrub Bush
                float sc = rng.range(0.70f, 1.60f);
                Quat q = Quat::fromAxisAngle({0, 1, 0}, rng.range(0.0f, TWO_PI));
                Mat4 m = Mat4::fromTRS({p.x, ty - 0.30f, p.z}, q, {sc, sc * rng.range(0.75f, 1.15f), sc});
                Vec4 tint(rng.range(0.85f, 1.15f), rng.range(0.88f, 1.12f), rng.range(0.72f, 0.95f), 1.0f);
                bushBatch.instances.push_back({m, tint});
            } else {
                // Limestone Boulder
                float sc = rng.range(0.7f, 2.2f);
                Quat q = Quat::fromAxisAngle({0, 1, 0}, rng.range(0.0f, TWO_PI));
                Mat4 m = Mat4::fromTRS({p.x, ty - 0.35f, p.z}, q, {sc, sc * 0.8f, sc});
                boulderBatch.instances.push_back({m, {0.95f, 0.93f, 0.88f, 1.0f}});
            }
        }
    }

    // Broad hillside forest scatter so surrounding Mediterranean ridges look lush & organic!
    for (int k = 0; k < 520; ++k) {
        float x = rng.range(-540.0f, 680.0f);
        float z = rng.range(-660.0f, 660.0f);
        float ty = 0.0f, slopeY = 1.0f;
        if (!tryPlace(x, z, 12.0f, ty, slopeY)) continue;
        if (slopeY < 0.74f) continue;

        float sc = rng.range(1.0f, 1.85f);
        Quat q = Quat::fromAxisAngle({0, 1, 0}, rng.range(0.0f, TWO_PI));
        Mat4 m = Mat4::fromTRS({x, ty - 0.55f, z}, q, {sc, sc * rng.range(0.92f, 1.25f), sc});
        if (rng.nextFloat() < 0.72f) {
            Vec4 tint(rng.range(0.78f, 1.10f), rng.range(0.84f, 1.12f), rng.range(0.76f, 1.02f), 1.0f);
            pineTrunks.instances.push_back({m, {1, 1, 1, 1}});
            pineCanopy.instances.push_back({m, tint});
        } else {
            Vec4 tint(rng.range(0.74f, 0.98f), rng.range(0.82f, 1.06f), rng.range(0.72f, 0.94f), 1.0f);
            cypressBatch.instances.push_back({m, tint});
        }
    }

    auto finalizeBatch = [&](InstancedPropBatch& b) {
        if (b.instances.empty()) return;
        for (const auto& inst : b.instances) {
            Vec3 p = inst.model.col[3].xyz();
            b.totalBounds.expand(p - Vec3(6.0f, 2.0f, 6.0f));
            b.totalBounds.expand(p + Vec3(6.0f, 14.0f, 6.0f));
        }
        world.instancedBatches.push_back(std::move(b));
    };
    finalizeBatch(pineTrunks);
    finalizeBatch(pineCanopy);
    finalizeBatch(cypressBatch);
    finalizeBatch(bushBatch);
    finalizeBatch(boulderBatch);
}

} // namespace

WorldMeshes generateWorldMeshes(const Track& track, uint64_t seed) {
    WorldMeshes world;
    buildTrackChunks(track, world);
    buildLandmarksAndSigns(track, world);
    buildTerrainAndSea(track, world);
    buildInstancedVegetation(track, world, seed);
    return world;
}

} // namespace sc
