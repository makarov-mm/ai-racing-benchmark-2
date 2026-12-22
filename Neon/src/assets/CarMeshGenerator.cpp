#include "assets/CarMeshGenerator.h"
#include "physics/VehicleParams.h"
#include <cmath>
#include <algorithm>

namespace sc {

void computeMeshNormalsAndTangents(MeshData& mesh, bool preserveExistingNormals) {
    if (mesh.vertices.empty() || mesh.indices.empty()) return;

    if (!preserveExistingNormals) {
        for (auto& v : mesh.vertices) { v.nx = v.ny = v.nz = 0.0f; }
        for (size_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
            uint32_t i0 = mesh.indices[i], i1 = mesh.indices[i + 1], i2 = mesh.indices[i + 2];
            Vec3 p0{mesh.vertices[i0].px, mesh.vertices[i0].py, mesh.vertices[i0].pz};
            Vec3 p1{mesh.vertices[i1].px, mesh.vertices[i1].py, mesh.vertices[i1].pz};
            Vec3 p2{mesh.vertices[i2].px, mesh.vertices[i2].py, mesh.vertices[i2].pz};
            Vec3 fn = cross(p1 - p0, p2 - p0);
            for (uint32_t id : {i0, i1, i2}) {
                mesh.vertices[id].nx += fn.x;
                mesh.vertices[id].ny += fn.y;
                mesh.vertices[id].nz += fn.z;
            }
        }
        for (auto& v : mesh.vertices) {
            Vec3 n = normalizeSafe({v.nx, v.ny, v.nz}, {0.0f, 1.0f, 0.0f});
            v.nx = n.x; v.ny = n.y; v.nz = n.z;
        }
    }

    std::vector<Vec3> tan1(mesh.vertices.size(), Vec3(0.0f));
    std::vector<Vec3> tan2(mesh.vertices.size(), Vec3(0.0f));
    for (size_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
        uint32_t i0 = mesh.indices[i], i1 = mesh.indices[i + 1], i2 = mesh.indices[i + 2];
        const Vertex& v0 = mesh.vertices[i0];
        const Vertex& v1 = mesh.vertices[i1];
        const Vertex& v2 = mesh.vertices[i2];
        Vec3 e1{v1.px - v0.px, v1.py - v0.py, v1.pz - v0.pz};
        Vec3 e2{v2.px - v0.px, v2.py - v0.py, v2.pz - v0.pz};
        float du1 = v1.u - v0.u, dv1 = v1.v - v0.v;
        float du2 = v2.u - v0.u, dv2 = v2.v - v0.v;
        float det = du1 * dv2 - du2 * dv1;
        if (std::fabs(det) < 1e-8f) continue;
        float r = 1.0f / det;
        Vec3 sdir = (e1 * dv2 - e2 * dv1) * r;
        Vec3 tdir = (e2 * du1 - e1 * du2) * r;
        tan1[i0] += sdir; tan1[i1] += sdir; tan1[i2] += sdir;
        tan2[i0] += tdir; tan2[i1] += tdir; tan2[i2] += tdir;
    }

    mesh.bounds = {};
    for (size_t i = 0; i < mesh.vertices.size(); ++i) {
        auto& v = mesh.vertices[i];
        mesh.bounds.expand({v.px, v.py, v.pz});
        Vec3 n{v.nx, v.ny, v.nz};
        Vec3 t = tan1[i];
        Vec3 ortho = t - n * dot(n, t);
        if (lengthSq(ortho) < 1e-8f) {
            Vec3 up = std::fabs(n.y) < 0.9f ? Vec3(0, 1, 0) : Vec3(1, 0, 0);
            ortho = normalize(cross(up, n));
            v.tx = ortho.x; v.ty = ortho.y; v.tz = ortho.z; v.tw = 1.0f;
        } else {
            ortho = normalize(ortho);
            float w = (dot(cross(n, ortho), tan2[i]) < 0.0f) ? -1.0f : 1.0f;
            v.tx = ortho.x; v.ty = ortho.y; v.tz = ortho.z; v.tw = w;
        }
    }
}

namespace {

void appendBox(MeshData& m, const Vec3& center, const Vec3& halfSize, const Quat& rot = Quat::identity(),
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

void appendQuad(MeshData& m, const Vec3& p0, const Vec3& p1, const Vec3& p2, const Vec3& p3,
                const Vec2& uv0, const Vec2& uv1, const Vec2& uv2, const Vec2& uv3,
                const Vec4& color = Vec4(1, 1, 1, 1)) {
    uint32_t base = static_cast<uint32_t>(m.vertices.size());
    Vec3 n = normalizeSafe(cross(p1 - p0, p2 - p0), {0, 1, 0});
    Vec3 pts[4] = {p0, p1, p2, p3};
    Vec2 uvs[4] = {uv0, uv1, uv2, uv3};
    for (int k = 0; k < 4; ++k) {
        Vertex v{};
        v.px = pts[k].x; v.py = pts[k].y; v.pz = pts[k].z;
        v.nx = n.x; v.ny = n.y; v.nz = n.z;
        v.u = uvs[k].x; v.v = uvs[k].y;
        v.cr = color.x; v.cg = color.y; v.cb = color.z; v.ca = color.w;
        m.vertices.push_back(v);
    }
    m.indices.push_back(base + 0); m.indices.push_back(base + 1); m.indices.push_back(base + 2);
    m.indices.push_back(base + 0); m.indices.push_back(base + 2); m.indices.push_back(base + 3);
}

void appendCylinder(MeshData& m, const Vec3& center, const Vec3& axisDir, float radius0, float radius1,
                    float halfLen, int segs, bool capEnds, const Vec4& color = Vec4(1, 1, 1, 1)) {
    Vec3 ax = normalize(axisDir);
    Vec3 ref = std::fabs(ax.y) < 0.9f ? Vec3(0, 1, 0) : Vec3(1, 0, 0);
    Vec3 u = normalize(cross(ref, ax));
    Vec3 v = cross(ax, u);

    uint32_t base = static_cast<uint32_t>(m.vertices.size());
    for (int i = 0; i <= segs; ++i) {
        float t = static_cast<float>(i) / segs;
        float ang = t * TWO_PI;
        float ca = std::cos(ang), sa = std::sin(ang);
        Vec3 radial = u * ca + v * sa;
        Vec3 p0 = center - ax * halfLen + radial * radius0;
        Vec3 p1 = center + ax * halfLen + radial * radius1;

        Vertex v0{}, v1{};
        v0.px = p0.x; v0.py = p0.y; v0.pz = p0.z; v0.nx = radial.x; v0.ny = radial.y; v0.nz = radial.z;
        v0.u = t; v0.v = 0.0f; v0.cr = color.x; v0.cg = color.y; v0.cb = color.z; v0.ca = color.w;
        v1.px = p1.x; v1.py = p1.y; v1.pz = p1.z; v1.nx = radial.x; v1.ny = radial.y; v1.nz = radial.z;
        v1.u = t; v1.v = 1.0f; v1.cr = color.x; v1.cg = color.y; v1.cb = color.z; v1.ca = color.w;
        m.vertices.push_back(v0);
        m.vertices.push_back(v1);
    }
    for (int i = 0; i < segs; ++i) {
        uint32_t a = base + static_cast<uint32_t>(i * 2);
        uint32_t b = a + 1;
        uint32_t c = a + 2;
        uint32_t d = a + 3;
        m.indices.push_back(a); m.indices.push_back(c); m.indices.push_back(b);
        m.indices.push_back(b); m.indices.push_back(c); m.indices.push_back(d);
    }

    if (capEnds) {
        for (int end = 0; end < 2; ++end) {
            float sign = (end == 0) ? -1.0f : 1.0f;
            float r = (end == 0) ? radius0 : radius1;
            if (r < 1e-4f) continue;
            Vec3 cPos = center + ax * (sign * halfLen);
            Vec3 n = ax * sign;
            uint32_t cIdx = static_cast<uint32_t>(m.vertices.size());
            Vertex cv{};
            cv.px = cPos.x; cv.py = cPos.y; cv.pz = cPos.z;
            cv.nx = n.x; cv.ny = n.y; cv.nz = n.z;
            cv.u = 0.5f; cv.v = 0.5f; cv.cr = color.x; cv.cg = color.y; cv.cb = color.z; cv.ca = color.w;
            m.vertices.push_back(cv);
            for (int i = 0; i <= segs; ++i) {
                float ang = (static_cast<float>(i) / segs) * TWO_PI;
                float ca = std::cos(ang), sa = std::sin(ang);
                Vec3 p = cPos + (u * ca + v * sa) * r;
                Vertex pv{};
                pv.px = p.x; pv.py = p.y; pv.pz = p.z;
                pv.nx = n.x; pv.ny = n.y; pv.nz = n.z;
                pv.u = 0.5f + 0.5f * ca; pv.v = 0.5f + 0.5f * sa;
                pv.cr = color.x; pv.cg = color.y; pv.cb = color.z; pv.ca = color.w;
                m.vertices.push_back(pv);
            }
            for (int i = 0; i < segs; ++i) {
                uint32_t p1 = cIdx + 1 + static_cast<uint32_t>(i);
                uint32_t p2 = p1 + 1;
                if (end == 1) { m.indices.push_back(cIdx); m.indices.push_back(p1); m.indices.push_back(p2); }
                else          { m.indices.push_back(cIdx); m.indices.push_back(p2); m.indices.push_back(p1); }
            }
        }
    }
}

struct BodyStation {
    float z;
    float halfWBot;
    float halfWMid;
    float halfWShld;
    float halfWRoof;
    float yBot;
    float yMid;
    float yShld;
    float yTop;
    float hasCabin;
};

struct CarDesignSpec {
    CarArchetype archetype = CarArchetype::PlayerRed;
    CarPaintPalette palette{};
    std::vector<BodyStation> stations;

    // Key longitudinal layout anchors
    float zRear = -2.22f;
    float zFront = 2.28f;
    float zFrontWheel = 1.30f;
    float zRearWheel = -1.36f;
    float wheelArchY = -0.12f;
    float wheelArchR = 0.435f;
    float wheelRadius = 0.34f;
    float rimRadius = 0.235f;
    float wheelHalfW = 0.135f;
    float trackFrontHalf = 0.81f;
    float trackRearHalf = 0.82f;

    float zTrunkEnd = -1.42f;
    float zRearGlassStart = -1.45f;
    float zRearGlassEnd = -0.76f;
    float zRoofStart = -0.78f;
    float zRoofEnd = 0.34f;
    float zWindshieldStart = 0.32f;
    float zWindshieldEnd = 0.78f;
    float zHoodStart = 0.74f;
    float zSideWinStart = -1.12f;
    float zSideWinEnd = 0.62f;

    float plateV0 = 0.500f;
    float plateV1 = 0.625f;
    bool hasDoorCove = true;
    float coveDepth = 0.032f;
};

CarDesignSpec makeDesignSpec(CarArchetype arch) {
    VehicleParams vp = VehicleParams::forArchetype(arch);
    CarDesignSpec sp;
    sp.archetype = arch;
    sp.wheelRadius = vp.wheelRadius;
    sp.wheelArchR = vp.wheelRadius + 0.095f;
    sp.zFrontWheel = vp.wheelbase * 0.5f - vp.cogLongitudinalBias;
    sp.zRearWheel  = -vp.wheelbase * 0.5f - vp.cogLongitudinalBias;
    sp.trackFrontHalf = vp.trackFront * 0.5f;
    sp.trackRearHalf  = vp.trackRear * 0.5f;
    // Static wheel hub Y relative to CoG matches VehiclePhysics equilibrium
    float staticComp = (vp.mass * 9.81f * 0.25f) / (0.5f * (vp.suspSpringFront + vp.suspSpringRear));
    float staticLen = clampf(vp.suspRestLength - staticComp, vp.suspMinLength, vp.suspRestLength);
    sp.wheelArchY = vp.suspMountY - staticLen;

    switch (arch) {
        case CarArchetype::PlayerRed:
            // Solara GT-8: Balanced sculpted RWD sports coupe (4.50 x 1.92 x 1.29 m)
            // Deep rich crimson paint that never washes to salmon-pink in bright sun!
            sp.palette.baseColorLinear    = {0.42f, 0.013f, 0.016f};
            sp.palette.rimColorLinear     = {0.78f, 0.80f, 0.84f};
            sp.palette.caliperColorLinear = {0.76f, 0.05f, 0.04f};
            sp.palette.metallic = 0.64f; sp.palette.roughness = 0.13f; sp.palette.clearcoat = 1.0f;
            sp.zRear = -2.22f; sp.zFront = 2.28f;
            sp.rimRadius = 0.235f; sp.wheelHalfW = 0.135f;
            sp.zTrunkEnd = -1.42f; sp.zRearGlassStart = -1.45f; sp.zRearGlassEnd = -0.76f;
            sp.zRoofStart = -0.78f; sp.zRoofEnd = 0.34f;
            sp.zWindshieldStart = 0.32f; sp.zWindshieldEnd = 0.78f; sp.zHoodStart = 0.74f;
            sp.zSideWinStart = -1.12f; sp.zSideWinEnd = 0.62f;
            sp.plateV0 = 0.500f; sp.plateV1 = 0.625f;
            sp.stations = {
                {-2.22f, 0.72f, 0.80f, 0.76f, 0.56f, -0.18f, 0.08f, 0.30f, 0.34f, 0.0f},
                {-2.12f, 0.84f, 0.92f, 0.88f, 0.64f, -0.25f, 0.14f, 0.38f, 0.42f, 0.0f},
                {-1.88f, 0.90f, 0.96f, 0.92f, 0.68f, -0.28f, 0.18f, 0.43f, 0.46f, 0.0f},
                {-1.50f, 0.91f, 0.96f, 0.92f, 0.66f, -0.30f, 0.21f, 0.46f, 0.55f, 0.35f},
                {-1.12f, 0.90f, 0.95f, 0.89f, 0.63f, -0.30f, 0.19f, 0.44f, 0.69f, 0.85f},
                {-0.65f, 0.87f, 0.90f, 0.85f, 0.60f, -0.31f, 0.16f, 0.40f, 0.81f, 1.0f},
                {-0.15f, 0.86f, 0.89f, 0.84f, 0.59f, -0.31f, 0.15f, 0.38f, 0.83f, 1.0f},
                { 0.32f, 0.87f, 0.90f, 0.85f, 0.58f, -0.31f, 0.14f, 0.36f, 0.76f, 1.0f},
                { 0.72f, 0.89f, 0.93f, 0.88f, 0.64f, -0.30f, 0.15f, 0.35f, 0.43f, 0.2f},
                { 1.12f, 0.90f, 0.95f, 0.90f, 0.65f, -0.30f, 0.17f, 0.36f, 0.37f, 0.0f},
                { 1.54f, 0.89f, 0.94f, 0.88f, 0.62f, -0.29f, 0.14f, 0.30f, 0.31f, 0.0f},
                { 1.94f, 0.84f, 0.88f, 0.82f, 0.56f, -0.28f, 0.08f, 0.21f, 0.22f, 0.0f},
                { 2.18f, 0.72f, 0.78f, 0.72f, 0.46f, -0.26f, 0.01f, 0.11f, 0.12f, 0.0f},
                { 2.28f, 0.56f, 0.62f, 0.56f, 0.34f, -0.24f, -0.06f, 0.02f, 0.03f, 0.0f},
            };
            break;

        case CarArchetype::BlueExpert:
            // Apex V10 MR: Ultra-low, wide cab-forward mid-engine supercar (4.48 x 2.02 x 1.17 m)
            // Short steeply sloping nose, muscular rear haunches, slatted mid-engine deck, dark diffuser!
            sp.palette.baseColorLinear    = {0.018f, 0.088f, 0.48f};
            sp.palette.rimColorLinear     = {0.34f, 0.36f, 0.40f}; // Dark gunmetal forged alloy
            sp.palette.caliperColorLinear = {0.92f, 0.66f, 0.04f}; // Gold ceramic calipers
            sp.palette.metallic = 0.74f; sp.palette.roughness = 0.12f; sp.palette.clearcoat = 1.0f;
            sp.zRear = -2.22f; sp.zFront = 2.26f;
            sp.rimRadius = 0.245f; sp.wheelHalfW = 0.145f;
            sp.zTrunkEnd = -1.16f; sp.zRearGlassStart = -1.20f; sp.zRearGlassEnd = -0.58f;
            sp.zRoofStart = -0.60f; sp.zRoofEnd = 0.56f;
            sp.zWindshieldStart = 0.54f; sp.zWindshieldEnd = 1.18f; sp.zHoodStart = 1.14f;
            sp.zSideWinStart = -0.78f; sp.zSideWinEnd = 0.94f;
            sp.plateV0 = 0.625f; sp.plateV1 = 0.750f;
            sp.coveDepth = 0.075f; // Deep dramatic mid-engine side air intake scoop!
            sp.stations = {
                {-2.22f, 0.84f, 0.94f, 0.90f, 0.64f, -0.20f, 0.06f, 0.29f, 0.32f, 0.0f},
                {-2.08f, 0.94f, 1.01f, 0.97f, 0.70f, -0.28f, 0.13f, 0.36f, 0.40f, 0.0f},
                {-1.72f, 0.96f, 1.01f, 0.98f, 0.72f, -0.31f, 0.16f, 0.40f, 0.45f, 0.0f},
                {-1.30f, 0.96f, 1.01f, 0.97f, 0.68f, -0.31f, 0.17f, 0.41f, 0.49f, 0.20f},
                {-0.90f, 0.93f, 0.97f, 0.92f, 0.62f, -0.31f, 0.15f, 0.39f, 0.62f, 0.80f},
                {-0.45f, 0.90f, 0.93f, 0.87f, 0.57f, -0.31f, 0.12f, 0.34f, 0.72f, 1.0f}, // Low 1.17m roof!
                { 0.10f, 0.89f, 0.92f, 0.86f, 0.56f, -0.31f, 0.11f, 0.32f, 0.73f, 1.0f}, // Cab-forward crown!
                { 0.58f, 0.90f, 0.93f, 0.87f, 0.56f, -0.31f, 0.10f, 0.30f, 0.64f, 1.0f}, // Forward A-pillar!
                { 1.12f, 0.92f, 0.96f, 0.91f, 0.62f, -0.30f, 0.11f, 0.28f, 0.32f, 0.1f}, // Short nose cowl
                { 1.50f, 0.91f, 0.96f, 0.90f, 0.60f, -0.29f, 0.08f, 0.24f, 0.25f, 0.0f},
                { 1.88f, 0.86f, 0.91f, 0.84f, 0.54f, -0.28f, 0.03f, 0.14f, 0.15f, 0.0f},
                { 2.14f, 0.72f, 0.78f, 0.72f, 0.44f, -0.27f, -0.05f, 0.04f, 0.05f, 0.0f},
                { 2.26f, 0.54f, 0.60f, 0.54f, 0.32f, -0.25f, -0.10f, -0.02f, -0.01f, 0.0f},
            };
            break;

        case CarArchetype::GreenIntermediate:
            // Verdant GT-S: Long-hood grand tourer fastback (4.66 x 1.90 x 1.32 m, WB 2.76 m)
            // Sweeping elongated hood, set-back tapered roof, graceful fastback tail, paired round lamps!
            sp.palette.baseColorLinear    = {0.014f, 0.21f, 0.075f};
            sp.palette.rimColorLinear     = {0.84f, 0.85f, 0.88f}; // Bright silver multi-spoke GT wheels
            sp.palette.caliperColorLinear = {0.20f, 0.22f, 0.24f};
            sp.palette.metallic = 0.68f; sp.palette.roughness = 0.14f; sp.palette.clearcoat = 1.0f;
            sp.zRear = -2.26f; sp.zFront = 2.40f;
            sp.rimRadius = 0.240f; sp.wheelHalfW = 0.135f;
            sp.zTrunkEnd = -1.66f; sp.zRearGlassStart = -1.68f; sp.zRearGlassEnd = -0.82f;
            sp.zRoofStart = -0.84f; sp.zRoofEnd = 0.08f;
            sp.zWindshieldStart = 0.06f; sp.zWindshieldEnd = 0.58f; sp.zHoodStart = 0.54f;
            sp.zSideWinStart = -1.32f; sp.zSideWinEnd = 0.42f;
            sp.plateV0 = 0.750f; sp.plateV1 = 0.875f;
            sp.coveDepth = 0.022f;
            sp.stations = {
                {-2.26f, 0.74f, 0.82f, 0.78f, 0.54f, -0.19f, 0.09f, 0.31f, 0.35f, 0.0f},
                {-2.12f, 0.84f, 0.91f, 0.87f, 0.60f, -0.25f, 0.15f, 0.39f, 0.43f, 0.0f},
                {-1.82f, 0.88f, 0.95f, 0.90f, 0.62f, -0.28f, 0.19f, 0.44f, 0.49f, 0.0f},
                {-1.48f, 0.89f, 0.95f, 0.90f, 0.60f, -0.30f, 0.21f, 0.46f, 0.60f, 0.55f},
                {-1.08f, 0.88f, 0.93f, 0.87f, 0.56f, -0.30f, 0.19f, 0.44f, 0.76f, 0.92f}, // Set-back fastback!
                {-0.58f, 0.86f, 0.90f, 0.84f, 0.54f, -0.30f, 0.17f, 0.41f, 0.85f, 1.0f}, // Tapered GT roof crown
                {-0.10f, 0.86f, 0.90f, 0.84f, 0.55f, -0.30f, 0.16f, 0.39f, 0.84f, 1.0f},
                { 0.18f, 0.87f, 0.91f, 0.86f, 0.56f, -0.30f, 0.16f, 0.38f, 0.74f, 0.95f}, // Set-back windshield header
                { 0.58f, 0.88f, 0.93f, 0.88f, 0.64f, -0.29f, 0.17f, 0.38f, 0.45f, 0.15f}, // Long hood begins!
                { 1.05f, 0.89f, 0.94f, 0.89f, 0.64f, -0.29f, 0.18f, 0.38f, 0.40f, 0.0f},
                { 1.56f, 0.88f, 0.94f, 0.88f, 0.62f, -0.29f, 0.16f, 0.34f, 0.36f, 0.0f},
                { 2.02f, 0.84f, 0.89f, 0.83f, 0.56f, -0.27f, 0.11f, 0.25f, 0.27f, 0.0f},
                { 2.28f, 0.74f, 0.80f, 0.74f, 0.48f, -0.25f, 0.04f, 0.15f, 0.16f, 0.0f},
                { 2.40f, 0.58f, 0.64f, 0.58f, 0.36f, -0.23f, -0.03f, 0.05f, 0.06f, 0.0f},
            };
            break;

        case CarArchetype::YellowRookie:
        default:
            // Volta RS-H: Compact, tall, upright performance hatchback (4.12 x 1.84 x 1.44 m, WB 2.54 m)
            // Short stubby rear overhang, near-vertical hatch tailgate, roof spoiler, tall vertical lamps!
            sp.palette.baseColorLinear    = {0.86f, 0.58f, 0.018f};
            sp.palette.rimColorLinear     = {0.86f, 0.86f, 0.88f}; // Rally bright silver-white 6-spoke
            sp.palette.caliperColorLinear = {0.82f, 0.06f, 0.05f};
            sp.palette.metallic = 0.28f; sp.palette.roughness = 0.15f; sp.palette.clearcoat = 1.0f;
            sp.zRear = -1.94f; sp.zFront = 2.18f;
            sp.rimRadius = 0.225f; sp.wheelHalfW = 0.125f;
            sp.zTrunkEnd = -1.92f; sp.zRearGlassStart = -1.90f; sp.zRearGlassEnd = -1.56f;
            sp.zRoofStart = -1.58f; sp.zRoofEnd = 0.44f;
            sp.zWindshieldStart = 0.42f; sp.zWindshieldEnd = 0.96f; sp.zHoodStart = 0.92f;
            sp.zSideWinStart = -1.62f; sp.zSideWinEnd = 0.78f;
            sp.plateV0 = 0.875f; sp.plateV1 = 1.000f;
            sp.coveDepth = 0.015f;
            sp.stations = {
                {-1.94f, 0.78f, 0.86f, 0.82f, 0.66f, -0.18f, 0.14f, 0.44f, 0.52f, 0.10f}, // Stubby vertical hatch tail!
                {-1.84f, 0.84f, 0.90f, 0.86f, 0.68f, -0.26f, 0.18f, 0.48f, 0.74f, 0.75f}, // Steep hatch glass!
                {-1.58f, 0.86f, 0.92f, 0.88f, 0.70f, -0.28f, 0.20f, 0.49f, 0.95f, 1.0f},  // Full-height rear roof! (1.44m!)
                {-1.22f, 0.86f, 0.92f, 0.87f, 0.70f, -0.29f, 0.21f, 0.48f, 0.96f, 1.0f},  // Flat tall hatch roofline!
                {-0.65f, 0.85f, 0.90f, 0.86f, 0.69f, -0.29f, 0.19f, 0.46f, 0.97f, 1.0f},
                {-0.05f, 0.85f, 0.90f, 0.85f, 0.68f, -0.29f, 0.18f, 0.44f, 0.96f, 1.0f},
                { 0.44f, 0.86f, 0.90f, 0.86f, 0.66f, -0.29f, 0.17f, 0.43f, 0.90f, 1.0f},  // Tall upright windshield top
                { 0.94f, 0.87f, 0.91f, 0.87f, 0.68f, -0.28f, 0.18f, 0.43f, 0.50f, 0.15f}, // Short high hood cowl
                { 1.32f, 0.87f, 0.92f, 0.87f, 0.66f, -0.28f, 0.18f, 0.41f, 0.44f, 0.0f},
                { 1.72f, 0.84f, 0.89f, 0.83f, 0.62f, -0.27f, 0.14f, 0.34f, 0.36f, 0.0f},
                { 2.02f, 0.76f, 0.82f, 0.76f, 0.54f, -0.25f, 0.06f, 0.22f, 0.24f, 0.0f},
                { 2.18f, 0.62f, 0.68f, 0.62f, 0.42f, -0.22f, -0.02f, 0.10f, 0.12f, 0.0f},
            };
            break;
    }
    return sp;
}

BodyStation sampleStation(const CarDesignSpec& sp, float z) {
    const auto& kStations = sp.stations;
    const int N = static_cast<int>(kStations.size());
    if (z <= kStations[0].z) return kStations[0];
    if (z >= kStations[static_cast<size_t>(N - 1)].z) return kStations[static_cast<size_t>(N - 1)];

    int seg = 0;
    for (int i = 0; i < N - 1; ++i) {
        if (z >= kStations[static_cast<size_t>(i)].z && z <= kStations[static_cast<size_t>(i + 1)].z) {
            seg = i;
            break;
        }
    }
    float t = (z - kStations[static_cast<size_t>(seg)].z) /
              std::max(1e-5f, kStations[static_cast<size_t>(seg + 1)].z - kStations[static_cast<size_t>(seg)].z);
    auto cr = [&](float v0, float v1, float v2, float v3) {
        float t2 = t * t, t3 = t2 * t;
        return 0.5f * ((2.0f * v1) + (-v0 + v2) * t +
                       (2.0f * v0 - 5.0f * v1 + 4.0f * v2 - v3) * t2 +
                       (-v0 + 3.0f * v1 - 3.0f * v2 + v3) * t3);
    };
    const auto& s0 = kStations[static_cast<size_t>(std::max(0, seg - 1))];
    const auto& s1 = kStations[static_cast<size_t>(seg)];
    const auto& s2 = kStations[static_cast<size_t>(std::min(N - 1, seg + 1))];
    const auto& s3 = kStations[static_cast<size_t>(std::min(N - 1, seg + 2))];

    BodyStation out;
    out.z         = z;
    out.halfWBot  = cr(s0.halfWBot,  s1.halfWBot,  s2.halfWBot,  s3.halfWBot);
    out.halfWMid  = cr(s0.halfWMid,  s1.halfWMid,  s2.halfWMid,  s3.halfWMid);
    out.halfWShld = cr(s0.halfWShld, s1.halfWShld, s2.halfWShld, s3.halfWShld);
    out.halfWRoof = cr(s0.halfWRoof, s1.halfWRoof, s2.halfWRoof, s3.halfWRoof);
    out.yBot      = cr(s0.yBot,      s1.yBot,      s2.yBot,      s3.yBot);
    out.yMid      = cr(s0.yMid,      s1.yMid,      s2.yMid,      s3.yMid);
    out.yShld     = cr(s0.yShld,     s1.yShld,     s2.yShld,     s3.yShld);
    out.yTop      = cr(s0.yTop,      s1.yTop,      s2.yTop,      s3.yTop);
    out.hasCabin  = lerpf(s1.hasCabin, s2.hasCabin, smoothstep(0.0f, 1.0f, t));
    return out;
}

float wheelArchLift(const CarDesignSpec& sp, float z, float yBase) {
    const float archZ[2] = {sp.zFrontWheel, sp.zRearWheel};
    float maxY = yBase;
    for (float az : archZ) {
        float dz = z - az;
        if (std::fabs(dz) < sp.wheelArchR) {
            float ay = sp.wheelArchY + std::sqrt(std::max(0.0f, sp.wheelArchR * sp.wheelArchR - dz * dz));
            maxY = std::max(maxY, ay);
        }
    }
    return maxY;
}

Vec2 evalLowerBodyProfile(const CarDesignSpec& sp, const BodyStation& st, float s) {
    float sillY = wheelArchLift(sp, st.z, st.yBot);
    float archLiftAmount = std::max(0.0f, sillY - st.yBot);
    float flareX = smoothstep(0.0f, 0.25f, archLiftAmount) * 0.034f;

    Vec2 p0{st.halfWBot + flareX * 0.5f, sillY};
    Vec2 p1{st.halfWMid + flareX, std::max(st.yMid, sillY + 0.07f)};
    Vec2 p2{st.halfWShld, std::max(st.yShld, sillY + 0.14f)};
    Vec2 p3{st.halfWRoof, lerpf(st.yShld + 0.04f, st.yTop, 0.70f)};
    Vec2 p4{0.0f, st.yTop};

    if (s <= 0.33f) {
        return lerp(p0, p1, smoothstep(0.0f, 1.0f, s / 0.33f));
    } else if (s <= 0.66f) {
        return lerp(p1, p2, (s - 0.33f) / 0.33f);
    } else if (s <= 0.85f) {
        return lerp(p2, p3, (s - 0.66f) / 0.19f);
    } else {
        float t = (s - 0.85f) / 0.15f;
        Vec2 q = lerp(p3, p4, t);
        q.y += std::sin(t * HALF_PI) * 0.020f;
        return q;
    }
}

void buildSculptedBodyAndGlass(const CarDesignSpec& sp, MeshData& paintMesh, MeshData& glassMesh, MeshData& trimMesh) {
    std::vector<float> zList;
    for (int i = 0; i <= 54; ++i) {
        float u = static_cast<float>(i) / 54.0f;
        zList.push_back(lerpf(sp.zRear, sp.zFront, u));
    }

    constexpr int FLANK_ROWS = 10;
    for (int side = -1; side <= 1; side += 2) {
        float sx = static_cast<float>(side);
        uint32_t base = static_cast<uint32_t>(paintMesh.vertices.size());
        int nZ = static_cast<int>(zList.size());

        for (int iz = 0; iz < nZ; ++iz) {
            BodyStation st = sampleStation(sp, zList[static_cast<size_t>(iz)]);
            for (int r = 0; r <= FLANK_ROWS; ++r) {
                float s = (static_cast<float>(r) / FLANK_ROWS) * 0.66f;
                Vec2 p = evalLowerBodyProfile(sp, st, s);
                float doorMask = smoothstep(sp.zRearWheel + 0.45f, sp.zRearWheel + 0.85f, st.z) *
                                 (1.0f - smoothstep(sp.zFrontWheel - 0.85f, sp.zFrontWheel - 0.45f, st.z));
                float cove = doorMask * std::sin((s / 0.66f) * PI) * sp.coveDepth;
                p.x -= cove;

                Vertex v{};
                v.px = sx * p.x;
                v.py = p.y;
                v.pz = st.z;
                v.u = (st.z - sp.zRear) * 0.22f;
                v.v = s;
                v.cr = 1.0f; v.cg = 1.0f; v.cb = 1.0f; v.ca = 1.0f;
                paintMesh.vertices.push_back(v);
            }
        }
        int stride = FLANK_ROWS + 1;
        for (int iz = 0; iz < nZ - 1; ++iz) {
            for (int r = 0; r < FLANK_ROWS; ++r) {
                uint32_t a = base + static_cast<uint32_t>(iz * stride + r);
                uint32_t b = a + 1;
                uint32_t c = a + static_cast<uint32_t>(stride);
                uint32_t d = c + 1;
                if (side > 0) {
                    paintMesh.indices.push_back(a); paintMesh.indices.push_back(c); paintMesh.indices.push_back(b);
                    paintMesh.indices.push_back(b); paintMesh.indices.push_back(c); paintMesh.indices.push_back(d);
                } else {
                    paintMesh.indices.push_back(a); paintMesh.indices.push_back(b); paintMesh.indices.push_back(c);
                    paintMesh.indices.push_back(b); paintMesh.indices.push_back(d); paintMesh.indices.push_back(c);
                }
            }
        }
    }

    auto buildTopPanel = [&](MeshData& dst, float zStart, float zEnd, int zSegs, float halfWScale, float yLift, bool isGlass) {
        if (zEnd <= zStart + 0.02f) return;
        constexpr int X_SEGS = 14;
        uint32_t base = static_cast<uint32_t>(dst.vertices.size());
        for (int iz = 0; iz <= zSegs; ++iz) {
            float tz = static_cast<float>(iz) / zSegs;
            float z = lerpf(zStart, zEnd, tz);
            BodyStation st = sampleStation(sp, z);
            float wOuter = isGlass ? st.halfWRoof * halfWScale : lerpf(st.halfWShld, st.halfWRoof, st.hasCabin) * halfWScale;
            float yEdge  = isGlass ? lerpf(st.yShld, st.yTop, 0.72f) : lerpf(st.yShld, st.yTop - 0.05f, st.hasCabin);
            float yCenter = st.yTop + yLift;
            if (!isGlass && z >= sp.zHoodStart) {
                wOuter = st.halfWShld;
                yEdge = st.yShld;
            }
            if (!isGlass && z <= sp.zTrunkEnd) {
                wOuter = st.halfWShld;
                yEdge = st.yShld;
            }
            for (int ix = 0; ix <= X_SEGS; ++ix) {
                float u = static_cast<float>(ix) / X_SEGS * 2.0f - 1.0f;
                float ax = std::fabs(u);
                float x = u * wOuter;
                float arch = std::cos(ax * HALF_PI);
                float domePow = (sp.archetype == CarArchetype::YellowRookie) ? 0.55f : 0.75f;
                float y = lerpf(yEdge, yCenter, std::pow(std::max(0.0f, arch), domePow));
                if (!isGlass && z > sp.zHoodStart + 0.12f && z < sp.zFront - 0.28f) {
                    float ridge = std::exp(-std::pow((ax - 0.55f) / 0.14f, 2.0f)) * 0.014f;
                    y += ridge;
                }
                Vertex v{};
                v.px = x; v.py = y; v.pz = z;
                v.u = (u * 0.5f + 0.5f); v.v = tz;
                v.cr = 1.0f; v.cg = 1.0f; v.cb = 1.0f; v.ca = 1.0f;
                dst.vertices.push_back(v);
            }
        }
        int stride = X_SEGS + 1;
        for (int iz = 0; iz < zSegs; ++iz) {
            for (int ix = 0; ix < X_SEGS; ++ix) {
                uint32_t a = base + static_cast<uint32_t>(iz * stride + ix);
                uint32_t b = a + 1;
                uint32_t c = a + static_cast<uint32_t>(stride);
                uint32_t d = c + 1;
                dst.indices.push_back(a); dst.indices.push_back(c); dst.indices.push_back(b);
                dst.indices.push_back(b); dst.indices.push_back(c); dst.indices.push_back(d);
            }
        }
    };

    // Hood, Roof, Rear Deck/Engine Cover, Windshield, Rear Window
    buildTopPanel(paintMesh, sp.zHoodStart, sp.zFront, 18, 1.0f, 0.01f, false);
    buildTopPanel(paintMesh, sp.zRoofStart, sp.zRoofEnd, 14, 0.98f, 0.015f, false);
    if (sp.archetype != CarArchetype::YellowRookie) {
        buildTopPanel(paintMesh, sp.zRear, sp.zTrunkEnd, 10, 1.0f, 0.01f, false);
    }
    buildTopPanel(glassMesh, sp.zWindshieldStart, sp.zWindshieldEnd, 8, 1.04f, 0.005f, true);
    buildTopPanel(glassMesh, sp.zRearGlassStart, sp.zRearGlassEnd, 10, 1.02f, 0.005f, true);

    // Side windows, structural pillars, door seams & wheel-well liners
    for (int side = -1; side <= 1; side += 2) {
        float sx = static_cast<float>(side);
        constexpr int WZ = 10;
        uint32_t base = static_cast<uint32_t>(glassMesh.vertices.size());
        for (int i = 0; i <= WZ; ++i) {
            float tz = static_cast<float>(i) / WZ;
            float z = lerpf(sp.zSideWinStart, sp.zSideWinEnd, tz);
            BodyStation st = sampleStation(sp, z);
            Vec3 bot{sx * (st.halfWShld - 0.03f), st.yShld + 0.01f, z};
            Vec3 top{sx * (st.halfWRoof * 0.96f), st.yTop - 0.04f, z};
            Vertex vb{}, vt{};
            vb.px = bot.x; vb.py = bot.y; vb.pz = bot.z; vb.u = tz; vb.v = 1.0f; vb.cr = vb.cg = vb.cb = vb.ca = 1.0f;
            vt.px = top.x; vt.py = top.y; vt.pz = top.z; vt.u = tz; vt.v = 0.0f; vt.cr = vt.cg = vt.cb = vt.ca = 1.0f;
            glassMesh.vertices.push_back(vb);
            glassMesh.vertices.push_back(vt);
        }
        for (int i = 0; i < WZ; ++i) {
            uint32_t a = base + static_cast<uint32_t>(i * 2);
            uint32_t b = a + 1;
            uint32_t c = a + 2;
            uint32_t d = a + 3;
            if (side > 0) {
                glassMesh.indices.push_back(a); glassMesh.indices.push_back(c); glassMesh.indices.push_back(b);
                glassMesh.indices.push_back(b); glassMesh.indices.push_back(c); glassMesh.indices.push_back(d);
            } else {
                glassMesh.indices.push_back(a); glassMesh.indices.push_back(b); glassMesh.indices.push_back(c);
                glassMesh.indices.push_back(b); glassMesh.indices.push_back(d); glassMesh.indices.push_back(c);
            }
        }

        auto addPillar = [&](MeshData& dst, const Vec3& p0, const Vec3& p1, float thickX, float thickZ) {
            Vec3 mid = (p0 + p1) * 0.5f;
            Vec3 dir = p1 - p0;
            float len = length(dir);
            Vec3 fwd = normalizeSafe(dir, {0, 1, 0});
            Vec3 right = normalizeSafe(cross(Vec3(0, 0, 1), fwd), {1, 0, 0});
            Vec3 up = cross(fwd, right);
            Quat q = Quat::fromBasis(right, up, fwd);
            appendBox(dst, mid, {thickX, thickZ, len * 0.52f}, q);
        };

        BodyStation sA0 = sampleStation(sp, sp.zWindshieldEnd - 0.03f);
        BodyStation sA1 = sampleStation(sp, sp.zRoofEnd);
        float zB = lerpf(sp.zRoofStart, sp.zRoofEnd, 0.52f);
        BodyStation sB0 = sampleStation(sp, zB);
        BodyStation sC0 = sampleStation(sp, sp.zRoofStart);
        BodyStation sC1 = sampleStation(sp, sp.zRearGlassStart + 0.03f);

        addPillar(paintMesh, {sx * (sA0.halfWShld - 0.04f), sA0.yShld, sp.zWindshieldEnd - 0.03f},
                             {sx * (sA1.halfWRoof * 0.94f), sA1.yTop - 0.045f, sp.zRoofEnd}, 0.025f, 0.024f);
        addPillar(trimMesh,  {sx * (sB0.halfWShld - 0.04f), sB0.yShld + 0.01f, zB},
                             {sx * (sB0.halfWRoof * 0.94f), sB0.yTop - 0.050f, zB - 0.05f}, 0.022f, 0.032f);
        float cThick = (sp.archetype == CarArchetype::YellowRookie) ? 0.052f : 0.034f;
        addPillar(paintMesh, {sx * (sC0.halfWRoof * 0.93f), sC0.yTop - 0.050f, sp.zRoofStart},
                             {sx * (sC1.halfWShld - 0.04f), sC1.yShld - 0.005f, sp.zRearGlassStart + 0.03f}, cThick, 0.032f);
        addPillar(paintMesh, {sx * (sA1.halfWRoof * 0.94f), sA1.yTop - 0.040f, sp.zRoofEnd},
                             {sx * (sC0.halfWRoof * 0.94f), sC0.yTop - 0.040f, sp.zRoofStart}, 0.026f, 0.024f);
        addPillar(trimMesh,  {sx * (sA0.halfWShld - 0.02f), sA0.yShld + 0.005f, sp.zSideWinEnd},
                             {sx * (sC1.halfWShld - 0.02f), sC1.yShld + 0.005f, sp.zSideWinStart}, 0.016f, 0.014f);

        // Door panel seam grooves
        BodyStation sMid = sampleStation(sp, 0.0f);
        appendBox(trimMesh, {sx * (sMid.halfWMid - 0.01f), 0.05f, sp.zSideWinEnd - 0.08f}, {0.010f, 0.30f, 0.008f});
        appendBox(trimMesh, {sx * (sMid.halfWMid - 0.00f), 0.06f, sp.zRoofStart + 0.14f},  {0.010f, 0.31f, 0.008f});

        // Dark wheel-well liners (recessed open arches so alloy spokes, rotors & calipers read cleanly!)
        const float archZ[2] = {sp.zFrontWheel, sp.zRearWheel};
        const float trackH[2] = {sp.trackFrontHalf, sp.trackRearHalf};
        for (int w = 0; w < 2; ++w) {
            appendCylinder(trimMesh, {sx * (trackH[w] - 0.16f), sp.wheelArchY + 0.01f, archZ[w]},
                           {1, 0, 0}, sp.wheelArchR - 0.015f, sp.wheelArchR - 0.015f, 0.14f, 20, false);
        }
    }

    // Underbody tray & front/rear bumper fascia enclosures
    BodyStation stRear = sampleStation(sp, sp.zRear + 0.04f);
    BodyStation stFront = sampleStation(sp, sp.zFront - 0.05f);
    float underLen = (sp.zFront - sp.zRear) * 0.44f;
    float underMidZ = (sp.zFront + sp.zRear) * 0.5f;
    appendBox(trimMesh, {0.0f, -0.285f, underMidZ}, {stRear.halfWBot * 1.02f, 0.025f, underLen});
    appendBox(trimMesh, {0.0f, stFront.yMid - 0.08f, sp.zFront - 0.06f}, {stFront.halfWBot * 0.90f, 0.12f, 0.06f});
    for (int k = 0; k < 4; ++k) {
        appendBox(trimMesh, {0.0f, stFront.yMid - 0.15f + k * 0.046f, sp.zFront - 0.02f}, {stFront.halfWBot * 0.82f, 0.009f, 0.022f});
    }

    if (sp.archetype == CarArchetype::YellowRookie) {
        // Solid painted lower tailgate & chunky dark hatchback rear bumper!
        appendBox(paintMesh, {0.0f, 0.24f, sp.zRear + 0.03f}, {stRear.halfWShld * 0.96f, 0.22f, 0.05f});
        appendBox(trimMesh,  {0.0f, -0.06f, sp.zRear + 0.02f}, {stRear.halfWMid * 0.98f, 0.14f, 0.07f});
    } else if (sp.archetype == CarArchetype::GreenIntermediate) {
        // Painted emerald GT rear fascia panel with dark lower valance
        appendBox(paintMesh, {0.0f, 0.17f, sp.zRear + 0.03f}, {stRear.halfWMid * 0.93f, 0.16f, 0.05f});
        appendBox(trimMesh,  {0.0f, -0.08f, sp.zRear + 0.03f}, {stRear.halfWBot * 0.94f, 0.09f, 0.05f});
    } else {
        appendBox(trimMesh, {0.0f, stRear.yMid + 0.06f, sp.zRear + 0.03f}, {stRear.halfWMid * 0.94f, 0.14f, 0.05f});
    }
}

void buildArchetypeDetailsAndOptics(const CarDesignSpec& sp,
                                    MeshData& paint, MeshData& trim, MeshData& aluminum,
                                    MeshData& plate, MeshData& headlight, MeshData& taillight, MeshData& revLight)
{
    BodyStation stRear = sampleStation(sp, sp.zRear + 0.05f);
    BodyStation stFront = sampleStation(sp, sp.zFront - 0.15f);

    // Front splitter & side skirts
    appendBox(trim, {0.0f, stFront.yBot + 0.01f, sp.zFront - 0.08f}, {stFront.halfWBot * 1.08f, 0.020f, 0.16f});
    for (int side = -1; side <= 1; side += 2) {
        float sx = static_cast<float>(side);
        BodyStation sMid = sampleStation(sp, 0.0f);
        appendBox(trim, {sx * (sMid.halfWBot + 0.03f), -0.27f, 0.0f}, {0.052f, 0.024f, sp.zFrontWheel - 0.45f});

        // Side mirrors on stalks
        float zMir = sp.zSideWinEnd - 0.16f;
        BodyStation sMir = sampleStation(sp, zMir);
        appendBox(trim,  {sx * (sMir.halfWShld + 0.03f), sMir.yShld + 0.02f, zMir}, {0.075f, 0.018f, 0.032f},
                  Quat::fromAxisAngle({0, 0, 1}, sx * 0.30f));
        appendBox(paint, {sx * (sMir.halfWShld + 0.12f), sMir.yShld + 0.065f, zMir - 0.02f}, {0.078f, 0.044f, 0.062f},
                  Quat::fromAxisAngle({0, 1, 0}, -sx * 0.18f));
        appendBox(trim,  {sx * (sMir.halfWShld + 0.12f), sMir.yShld + 0.065f, zMir - 0.075f}, {0.066f, 0.034f, 0.012f},
                  Quat::fromAxisAngle({0, 1, 0}, -sx * 0.18f));

        // Door handles
        appendBox(aluminum, {sx * (sMid.halfWMid + 0.005f), sMid.yShld - 0.14f, sp.zRoofStart + 0.44f}, {0.018f, 0.018f, 0.095f});
    }

    // Archetype-specific aero, side intakes, rear lamps, exhausts & front headlights!
    if (sp.archetype == CarArchetype::PlayerRed) {
        // Solara GT-8: Pedestal GT rear wing, 4-fin diffuser, quad exhaust, full-width tail lightbar + wrap pods
        appendBox(trim, {0.0f, -0.21f, -2.18f}, {0.74f, 0.095f, 0.12f}, Quat::fromAxisAngle({1, 0, 0}, -0.22f));
        for (float fx : {-0.38f, -0.14f, 0.14f, 0.38f}) appendBox(trim, {fx, -0.22f, -2.23f}, {0.014f, 0.085f, 0.13f});
        appendBox(paint, {0.0f, 0.565f, -2.04f}, {0.76f, 0.022f, 0.14f}, Quat::fromAxisAngle({1, 0, 0}, -0.10f));
        for (int side = -1; side <= 1; side += 2) {
            float sx = static_cast<float>(side);
            appendBox(trim, {sx * 0.42f, 0.485f, -2.02f}, {0.022f, 0.085f, 0.09f});
            appendBox(trim, {sx * 0.77f, 0.560f, -2.04f}, {0.012f, 0.068f, 0.16f});
            for (int t = 0; t < 2; ++t) {
                float ex = sx * (0.52f + t * 0.115f);
                appendCylinder(aluminum, {ex, -0.215f, -2.26f}, {0, 0, 1}, 0.046f, 0.046f, 0.075f, 16, false);
                appendCylinder(trim,     {ex, -0.215f, -2.27f}, {0, 0, 1}, 0.036f, 0.036f, 0.070f, 16, true);
            }
            Quat hlRot = Quat::fromAxisAngle({0, 1, 0}, -sx * 0.28f) * Quat::fromAxisAngle({1, 0, 0}, 0.25f);
            appendBox(trim,      {sx * 0.67f, 0.14f, 1.97f}, {0.16f, 0.055f, 0.16f}, hlRot);
            appendBox(headlight, {sx * 0.68f, 0.148f, 2.02f}, {0.13f, 0.028f, 0.11f}, hlRot);
            appendBox(headlight, {sx * 0.68f, 0.178f, 2.01f}, {0.15f, 0.010f, 0.14f}, hlRot);

            appendBox(taillight, {sx * 0.62f, 0.21f, -2.205f}, {0.22f, 0.046f, 0.055f}, Quat::fromAxisAngle({0, 1, 0}, sx * 0.14f));
            appendBox(taillight, {sx * 0.855f, 0.21f, -2.11f}, {0.040f, 0.042f, 0.11f});
            appendBox(revLight,  {sx * 0.34f, 0.205f, -2.228f}, {0.075f, 0.022f, 0.022f});
        }
        appendBox(taillight, {0.0f, 0.235f, -2.226f}, {0.58f, 0.012f, 0.018f});
        appendBox(taillight, {0.0f, 0.74f, -0.84f}, {0.18f, 0.014f, 0.020f});
    }
    else if (sp.archetype == CarArchetype::BlueExpert) {
        // Apex V10 MR: Side mid-engine air intakes, rear slatted engine deck louvres, aggressive wide dark diffuser,
        // high twin center titanium exhausts, razor-slim horizontal tail lamps, low ducktail lip (no pedestal wing)!
        for (int side = -1; side <= 1; side += 2) {
            float sx = static_cast<float>(side);
            // Dramatic dark side intake blade & cavity ahead of wide rear haunches!
            appendBox(trim, {sx * 0.93f, 0.11f, -0.68f}, {0.075f, 0.22f, 0.32f}, Quat::fromAxisAngle({0, 1, 0}, -sx * 0.14f));
            appendBox(paint, {sx * 0.995f, 0.14f, -0.78f}, {0.028f, 0.24f, 0.14f}, Quat::fromAxisAngle({0, 1, 0}, -sx * 0.16f));
            // Sharp low wedge headlights
            Quat hlRot = Quat::fromAxisAngle({0, 1, 0}, -sx * 0.30f) * Quat::fromAxisAngle({1, 0, 0}, 0.22f);
            appendBox(trim,      {sx * 0.72f, 0.09f, 1.94f}, {0.17f, 0.042f, 0.18f}, hlRot);
            appendBox(headlight, {sx * 0.73f, 0.098f, 2.00f}, {0.15f, 0.018f, 0.13f}, hlRot);
            // Razor-slim horizontal supercar tail lamp blades!
            appendBox(taillight, {sx * 0.66f, 0.26f, -2.21f}, {0.26f, 0.022f, 0.045f});
            appendBox(revLight,  {sx * 0.34f, 0.23f, -2.22f}, {0.065f, 0.016f, 0.020f});
        }
        // Dark slatted mid-engine deck louvre panel behind rear glass!
        for (int sl = 0; sl < 5; ++sl) {
            float zs = -1.26f - sl * 0.14f;
            appendBox(trim, {0.0f, 0.44f - sl * 0.018f, zs}, {0.58f, 0.014f, 0.045f}, Quat::fromAxisAngle({1, 0, 0}, 0.18f));
        }
        // Subtle integrated ducktail lip
        appendBox(paint, {0.0f, 0.36f, -2.18f}, {0.86f, 0.024f, 0.09f}, Quat::fromAxisAngle({1, 0, 0}, -0.28f));
        // Wide aggressive 6-fin dark motorsport diffuser + high center twin titanium exhausts!
        appendBox(trim, {0.0f, -0.18f, -2.18f}, {0.90f, 0.125f, 0.14f}, Quat::fromAxisAngle({1, 0, 0}, -0.24f));
        for (float fx : {-0.72f, -0.46f, -0.22f, 0.22f, 0.46f, 0.72f}) {
            appendBox(trim, {fx, -0.19f, -2.25f}, {0.015f, 0.11f, 0.15f});
        }
        for (float ex : {-0.13f, 0.13f}) {
            appendCylinder(aluminum, {ex, -0.05f, -2.27f}, {0, 0, 1}, 0.055f, 0.055f, 0.08f, 16, false);
            appendCylinder(trim,     {ex, -0.05f, -2.28f}, {0, 0, 1}, 0.044f, 0.044f, 0.075f, 16, true);
        }
        appendBox(taillight, {0.0f, 0.265f, -2.225f}, {0.82f, 0.010f, 0.015f});
    }
    else if (sp.archetype == CarArchetype::GreenIntermediate) {
        // Verdant GT-S: Classic long-hood grand tourer with twin paired round tail lamps,
        // clean ducktail trunk (no tall wing!), chrome side fender vents, outboard dual exhausts!
        appendBox(trim, {0.0f, -0.20f, -2.22f}, {0.72f, 0.085f, 0.11f}, Quat::fromAxisAngle({1, 0, 0}, -0.18f));
        for (float fx : {-0.32f, 0.0f, 0.32f}) appendBox(trim, {fx, -0.21f, -2.26f}, {0.012f, 0.070f, 0.10f});
        for (int side = -1; side <= 1; side += 2) {
            float sx = static_cast<float>(side);
            // Classic brushed aluminum fender vent behind front wheel
            appendBox(aluminum, {sx * 0.92f, 0.20f, 0.68f}, {0.018f, 0.032f, 0.16f});
            // Swept oval GT headlights
            Quat hlRot = Quat::fromAxisAngle({0, 1, 0}, -sx * 0.24f) * Quat::fromAxisAngle({1, 0, 0}, 0.20f);
            appendBox(trim,      {sx * 0.66f, 0.17f, 2.08f}, {0.15f, 0.055f, 0.17f}, hlRot);
            appendBox(headlight, {sx * 0.67f, 0.178f, 2.13f}, {0.12f, 0.036f, 0.12f}, hlRot);

            // Signature PAIRED ROUND GT TAILLAMPS (two distinct glowing rings per side!)
            for (int r = 0; r < 2; ++r) {
                float lx = sx * (0.52f + r * 0.20f);
                appendCylinder(trim,      {lx, 0.22f, -2.23f}, {0, 0, 1}, 0.072f, 0.072f, 0.035f, 16, true);
                appendCylinder(taillight, {lx, 0.22f, -2.255f}, {0, 0, 1}, 0.062f, 0.062f, 0.020f, 16, true);
            }
            appendBox(revLight, {sx * 0.36f, 0.13f, -2.255f}, {0.065f, 0.018f, 0.020f});

            // Outboard polished dual exhausts
            appendCylinder(aluminum, {sx * 0.56f, -0.20f, -2.30f}, {0, 0, 1}, 0.050f, 0.050f, 0.08f, 16, false);
            appendCylinder(trim,     {sx * 0.56f, -0.20f, -2.31f}, {0, 0, 1}, 0.040f, 0.040f, 0.075f, 16, true);
        }
        // Clean chrome GT trunk trim strip (no pedestal wing!)
        appendBox(aluminum, {0.0f, 0.30f, -2.25f}, {0.36f, 0.014f, 0.015f});
        appendBox(taillight, {0.0f, 0.77f, -0.90f}, {0.20f, 0.014f, 0.020f});
    }
    else {
        // Volta RS-H: Compact upright hot hatchback with prominent ROOF SPOILER,
        // TALL VERTICAL tail lamps flanking the tailgate, chunky dark rear valance & twin central exhaust!
        // Prominent roof-edge hatchback rally spoiler at top of tailgate (y ~ +0.96 m)!
        appendBox(paint, {0.0f, 0.94f, -1.78f}, {0.68f, 0.032f, 0.18f}, Quat::fromAxisAngle({1, 0, 0}, -0.14f));
        for (int side = -1; side <= 1; side += 2) {
            float sx = static_cast<float>(side);
            appendBox(trim, {sx * 0.69f, 0.90f, -1.76f}, {0.024f, 0.075f, 0.17f});

            // Tall upright hot-hatch headlights
            Quat hlRot = Quat::fromAxisAngle({0, 1, 0}, -sx * 0.22f) * Quat::fromAxisAngle({1, 0, 0}, 0.18f);
            appendBox(trim,      {sx * 0.64f, 0.24f, 1.92f}, {0.14f, 0.072f, 0.14f}, hlRot);
            appendBox(headlight, {sx * 0.65f, 0.248f, 1.97f}, {0.12f, 0.048f, 0.10f}, hlRot);

            // Signature TALL VERTICAL TAIL LAMPS along rear hatch pillars!
            appendBox(trim,      {sx * 0.76f, 0.44f, -1.91f}, {0.088f, 0.25f, 0.065f});
            appendBox(taillight, {sx * 0.76f, 0.44f, -1.945f}, {0.068f, 0.22f, 0.035f});
            appendBox(revLight,  {sx * 0.76f, 0.24f, -1.955f}, {0.056f, 0.035f, 0.022f});
        }
        // High-mount third brake light inside roof spoiler!
        appendBox(taillight, {0.0f, 0.935f, -1.96f}, {0.22f, 0.016f, 0.018f});
        // Chunky rally lower diffuser + twin central exhausts
        appendBox(trim, {0.0f, -0.19f, -1.93f}, {0.72f, 0.085f, 0.10f});
        for (float ex : {-0.10f, 0.10f}) {
            appendCylinder(aluminum, {ex, -0.19f, -2.01f}, {0, 0, 1}, 0.044f, 0.044f, 0.075f, 14, false);
            appendCylinder(trim,     {ex, -0.19f, -2.02f}, {0, 0, 1}, 0.034f, 0.034f, 0.070f, 14, true);
        }
    }

    // Custom License Plate on rear fascia (unique per car from SignAtlas!)
    float plateY = (sp.archetype == CarArchetype::YellowRookie) ? 0.14f : 0.04f;
    float plateZ = sp.zRear - 0.028f;
    appendQuad(plate,
               { 0.24f, plateY - 0.06f, plateZ}, {-0.24f, plateY - 0.06f, plateZ},
               {-0.24f, plateY + 0.06f, plateZ}, { 0.24f, plateY + 0.06f, plateZ},
               {0.50f, sp.plateV1}, {0.75f, sp.plateV1}, {0.75f, sp.plateV0}, {0.50f, sp.plateV0});
    appendBox(aluminum, {0.0f, stFront.yMid + 0.02f, sp.zFront - 0.01f}, {0.10f, 0.014f, 0.014f});
}

void buildArchetypeWheel(const CarDesignSpec& sp, CarMeshes& out) {
    const float R_OUTER = sp.wheelRadius;
    const float R_RIM   = sp.rimRadius;
    const float HALF_W  = sp.wheelHalfW;

    // 1. Profiled Tire (rounded sidewall + grooved tread)
    MeshData tireMesh;
    tireMesh.material = MaterialId::CarTire;
    {
        const Vec2 profile[12] = {
            {-HALF_W * 0.86f, R_RIM - 0.005f},
            {-HALF_W * 0.96f, lerpf(R_RIM, R_OUTER, 0.28f)},
            {-HALF_W * 1.02f, lerpf(R_RIM, R_OUTER, 0.62f)},
            {-HALF_W * 0.96f, lerpf(R_RIM, R_OUTER, 0.88f)},
            {-HALF_W * 0.84f, R_OUTER},
            {-HALF_W * 0.32f, R_OUTER + 0.003f},
            { HALF_W * 0.32f, R_OUTER + 0.003f},
            { HALF_W * 0.84f, R_OUTER},
            { HALF_W * 0.96f, lerpf(R_RIM, R_OUTER, 0.88f)},
            { HALF_W * 1.02f, lerpf(R_RIM, R_OUTER, 0.62f)},
            { HALF_W * 0.96f, lerpf(R_RIM, R_OUTER, 0.28f)},
            { HALF_W * 0.86f, R_RIM - 0.005f},
        };
        constexpr int RAD_SEGS = 32;
        constexpr int P_CNT = 12;
        for (int i = 0; i <= RAD_SEGS; ++i) {
            float v = static_cast<float>(i) / RAD_SEGS * 4.0f;
            float ang = (static_cast<float>(i) / RAD_SEGS) * TWO_PI;
            float ca = std::cos(ang), sa = std::sin(ang);
            for (int p = 0; p < P_CNT; ++p) {
                Vertex vt{};
                vt.px = profile[p].x;
                vt.py = profile[p].y * ca;
                vt.pz = profile[p].y * sa;
                vt.u = static_cast<float>(p) / (P_CNT - 1);
                vt.v = v;
                vt.cr = vt.cg = vt.cb = vt.ca = 1.0f;
                tireMesh.vertices.push_back(vt);
            }
        }
        for (int i = 0; i < RAD_SEGS; ++i) {
            for (int p = 0; p < P_CNT - 1; ++p) {
                uint32_t a = static_cast<uint32_t>(i * P_CNT + p);
                uint32_t b = a + 1;
                uint32_t c = a + P_CNT;
                uint32_t d = c + 1;
                tireMesh.indices.push_back(a); tireMesh.indices.push_back(c); tireMesh.indices.push_back(b);
                tireMesh.indices.push_back(b); tireMesh.indices.push_back(c); tireMesh.indices.push_back(d);
            }
        }
    }
    computeMeshNormalsAndTangents(tireMesh, false);
    out.wheelRotating.push_back(std::move(tireMesh));

    // 2. Archetype-Distinct Alloy Rim Design!
    MeshData rimMesh;
    rimMesh.material = MaterialId::CarAluminum;
    {
        Vec4 rc(sp.palette.rimColorLinear.x, sp.palette.rimColorLinear.y, sp.palette.rimColorLinear.z, 1.0f);
        appendCylinder(rimMesh, {0.0f, 0.0f, 0.0f}, {1, 0, 0}, R_RIM, R_RIM, HALF_W * 0.86f, 28, false, rc);
        appendCylinder(rimMesh, {HALF_W * 0.82f, 0.0f, 0.0f}, {1, 0, 0}, R_RIM + 0.008f, R_RIM - 0.012f, 0.018f, 28, false, rc);
        appendCylinder(rimMesh, {HALF_W * 0.42f, 0.0f, 0.0f}, {1, 0, 0}, 0.066f, 0.056f, 0.048f, 16, true, rc);

        auto addSpoke = [&](float aIn, float aOut, float wY, float wZ, float dishIn = 0.56f, float dishOut = 0.78f) {
            Vec3 p0{HALF_W * dishIn,  std::cos(aIn)  * 0.060f, std::sin(aIn)  * 0.060f};
            Vec3 p1{HALF_W * dishOut, std::cos(aOut) * (R_RIM - 0.012f), std::sin(aOut) * (R_RIM - 0.012f)};
            Vec3 mid = (p0 + p1) * 0.5f;
            Vec3 dir = p1 - p0;
            Vec3 fwd = normalize(dir);
            Vec3 right = normalize(cross(Vec3(1, 0, 0), fwd));
            Vec3 up = cross(fwd, right);
            Quat q = Quat::fromBasis(right, up, fwd);
            appendBox(rimMesh, mid, {wY, wZ, length(dir) * 0.52f}, q, rc);
        };

        if (sp.archetype == CarArchetype::PlayerRed) {
            // 5 Twin Y-Spokes (10 spokes)
            for (int s = 0; s < 5; ++s) {
                float baseA = (static_cast<float>(s) / 5.0f) * TWO_PI;
                addSpoke(baseA - 0.14f, baseA - 0.30f, 0.013f, 0.016f);
                addSpoke(baseA + 0.14f, baseA + 0.30f, 0.013f, 0.016f);
                float ba = baseA + PI / 5.0f;
                appendCylinder(rimMesh, {HALF_W * 0.72f, std::cos(ba) * 0.044f, std::sin(ba) * 0.044f}, {1, 0, 0}, 0.009f, 0.009f, 0.016f, 6, true, rc);
            }
        } else if (sp.archetype == CarArchetype::BlueExpert) {
            // Forged Deep-Dish 5-Spoke Star Wheels + Center-Lock Nut!
            for (int s = 0; s < 5; ++s) {
                float baseA = (static_cast<float>(s) / 5.0f) * TWO_PI;
                addSpoke(baseA, baseA, 0.018f, 0.026f, 0.46f, 0.78f);
            }
            appendCylinder(rimMesh, {HALF_W * 0.68f, 0.0f, 0.0f}, {1, 0, 0}, 0.036f, 0.028f, 0.022f, 6, true, {0.82f, 0.10f, 0.08f, 1.0f});
        } else if (sp.archetype == CarArchetype::GreenIntermediate) {
            // Classic Silver 16-Spoke Multi-Spoke GT Wheels!
            for (int s = 0; s < 16; ++s) {
                float baseA = (static_cast<float>(s) / 16.0f) * TWO_PI;
                addSpoke(baseA, baseA + 0.05f, 0.009f, 0.011f, 0.58f, 0.78f);
            }
            for (int b = 0; b < 5; ++b) {
                float ba = (static_cast<float>(b) / 5.0f) * TWO_PI;
                appendCylinder(rimMesh, {HALF_W * 0.72f, std::cos(ba) * 0.042f, std::sin(ba) * 0.042f}, {1, 0, 0}, 0.008f, 0.008f, 0.016f, 6, true, rc);
            }
        } else {
            // Rally 6-Spoke Thick Motorsport Wheels!
            for (int s = 0; s < 6; ++s) {
                float baseA = (static_cast<float>(s) / 6.0f) * TWO_PI;
                addSpoke(baseA, baseA, 0.019f, 0.024f, 0.62f, 0.80f);
                float ba = baseA + PI / 6.0f;
                appendCylinder(rimMesh, {HALF_W * 0.74f, std::cos(ba) * 0.042f, std::sin(ba) * 0.042f}, {1, 0, 0}, 0.009f, 0.009f, 0.016f, 6, true, rc);
            }
        }
    }
    computeMeshNormalsAndTangents(rimMesh, true);
    out.wheelRotating.push_back(std::move(rimMesh));

    // 3. Slotted Ventilated Steel Brake Rotor
    MeshData rotorMesh;
    rotorMesh.material = MaterialId::CarBrakeDisc;
    appendCylinder(rotorMesh, {HALF_W * 0.18f, 0.0f, 0.0f}, {1, 0, 0}, R_RIM * 0.76f, R_RIM * 0.76f, 0.018f, 24, true);
    computeMeshNormalsAndTangents(rotorMesh, true);
    out.wheelRotating.push_back(std::move(rotorMesh));

    // 4. Non-Rotating Painted Brake Caliper
    MeshData calMesh;
    calMesh.material = MaterialId::CarCaliper;
    Vec4 calCol(sp.palette.caliperColorLinear.x, sp.palette.caliperColorLinear.y, sp.palette.caliperColorLinear.z, 1.0f);
    appendBox(calMesh, {HALF_W * 0.24f, 0.03f, -R_RIM * 0.66f}, {0.038f, 0.078f, 0.048f}, Quat::identity(), calCol);
    computeMeshNormalsAndTangents(calMesh, true);
    out.wheelCaliper.push_back(std::move(calMesh));
}

} // namespace

CarMeshes generateCarMeshes(CarArchetype archetype) {
    CarDesignSpec sp = makeDesignSpec(archetype);
    CarMeshes out;
    out.archetype = archetype;
    out.palette = sp.palette;

    MeshData paint;     paint.material = MaterialId::CarPaint;
    MeshData glass;     glass.material = MaterialId::CarGlass; glass.transparent = true; glass.doubleSided = true;
    MeshData trim;      trim.material = MaterialId::CarPlastic;
    MeshData interior;  interior.material = MaterialId::CarInterior;
    MeshData aluminum;  aluminum.material = MaterialId::CarAluminum;
    MeshData plate;     plate.material = MaterialId::CarPlate;
    MeshData headlight; headlight.material = MaterialId::CarHeadlight;
    MeshData taillight; taillight.material = MaterialId::CarTaillight;
    MeshData revLight;  revLight.material = MaterialId::CarReverseLight;

    buildSculptedBodyAndGlass(sp, paint, glass, trim);
    buildArchetypeDetailsAndOptics(sp, paint, trim, aluminum, plate, headlight, taillight, revLight);

    // Cabin interior (fitted cleanly to each archetype's greenhouse z-range!)
    float cabMidZ = 0.5f * (sp.zRoofStart + sp.zRoofEnd);
    float dashZ = sp.zWindshieldEnd - 0.22f;
    float seatZ = cabMidZ - 0.14f;
    out.steeringWheelLocalPos = {0.34f, 0.27f, dashZ - 0.20f};

    appendBox(interior, {0.0f, -0.22f, cabMidZ}, {0.70f, 0.04f, 0.85f});
    appendBox(interior, {0.0f,  0.14f, sp.zRoofStart - 0.16f}, {0.66f, 0.26f, 0.10f});
    appendBox(interior, {0.0f,  0.24f, dashZ}, {0.70f, 0.13f, 0.22f});
    appendBox(interior, { 0.34f, 0.35f, dashZ - 0.04f}, {0.18f, 0.060f, 0.15f});
    appendBox(interior, {0.0f,  0.02f, cabMidZ}, {0.14f, 0.16f, 0.62f});

    for (int side = -1; side <= 1; side += 2) {
        float sx = side * 0.35f;
        appendBox(interior, {sx, -0.06f, seatZ}, {0.21f, 0.060f, 0.22f});
        Quat backRot = Quat::fromAxisAngle({1, 0, 0}, -0.24f);
        appendBox(interior, {sx, 0.20f, seatZ - 0.24f}, {0.20f, 0.25f, 0.055f}, backRot);
        appendBox(interior, {sx, 0.48f, seatZ - 0.31f}, {0.11f, 0.090f, 0.055f}, backRot);
    }

    // Steering wheel submesh
    MeshData swMesh;
    swMesh.material = MaterialId::CarInterior;
    {
        constexpr int RIM_SEGS = 20;
        float R = 0.160f, tube = 0.017f;
        for (int i = 0; i < RIM_SEGS; ++i) {
            float a0 = (static_cast<float>(i) / RIM_SEGS) * TWO_PI;
            float a1 = (static_cast<float>(i + 1) / RIM_SEGS) * TWO_PI;
            Vec3 p0{std::cos(a0) * R, std::sin(a0) * R, 0.0f};
            Vec3 p1{std::cos(a1) * R, std::sin(a1) * R, 0.0f};
            Vec3 mid = (p0 + p1) * 0.5f;
            Vec3 dir = normalize(p1 - p0);
            Vec3 n = normalize(cross(Vec3(0, 0, 1), dir));
            appendBox(swMesh, mid, {tube, tube, length(p1 - p0) * 0.55f}, Quat::fromBasis(n, Vec3(0, 0, 1), dir));
        }
        appendCylinder(swMesh, {0, 0, 0}, {0, 0, 1}, 0.046f, 0.046f, 0.024f, 12, true);
        appendBox(swMesh, {-0.075f, 0.0f, 0.0f}, {0.075f, 0.014f, 0.012f});
        appendBox(swMesh, { 0.075f, 0.0f, 0.0f}, {0.075f, 0.014f, 0.012f});
        appendBox(swMesh, { 0.0f, -0.075f, 0.0f}, {0.015f, 0.075f, 0.012f});
    }
    computeMeshNormalsAndTangents(swMesh, true);
    out.steeringWheel.push_back(std::move(swMesh));

    computeMeshNormalsAndTangents(paint, false);
    computeMeshNormalsAndTangents(glass, false);
    computeMeshNormalsAndTangents(trim, true);
    computeMeshNormalsAndTangents(interior, true);
    computeMeshNormalsAndTangents(aluminum, true);
    computeMeshNormalsAndTangents(plate, true);
    computeMeshNormalsAndTangents(headlight, true);
    computeMeshNormalsAndTangents(taillight, true);
    computeMeshNormalsAndTangents(revLight, true);

    out.chassisOpaque.push_back(std::move(paint));
    out.chassisOpaque.push_back(std::move(trim));
    out.chassisOpaque.push_back(std::move(interior));
    out.chassisOpaque.push_back(std::move(aluminum));
    out.chassisOpaque.push_back(std::move(plate));
    out.chassisOpaque.push_back(std::move(headlight));
    out.chassisOpaque.push_back(std::move(taillight));
    out.chassisOpaque.push_back(std::move(revLight));
    out.chassisTransparent.push_back(std::move(glass));

    buildArchetypeWheel(sp, out);

    // Contact shadow quad matched to vehicle length & width
    MeshData sh;
    sh.material = MaterialId::CarPlastic;
    sh.transparent = true;
    float hw = sp.trackRearHalf + 0.36f;
    float hl = (sp.zFront - sp.zRear) * 0.54f;
    float yc = -0.43f;
    appendQuad(sh,
               {-hw, yc, -hl}, { hw, yc, -hl}, { hw, yc,  hl}, {-hw, yc,  hl},
               {0, 0}, {1, 0}, {1, 1}, {0, 1});
    computeMeshNormalsAndTangents(sh, true);
    out.contactShadow = std::move(sh);

    return out;
}

} // namespace sc
