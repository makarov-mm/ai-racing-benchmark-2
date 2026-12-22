#include "core/CarMesh.h"
#include <cmath>
#include <algorithm>
#include <vector>

namespace cv {

namespace {

// Cross-section profile station in chassis CoM coordinates (-Z = front, +Z = rear, +Y = up; road ~ -0.48 m)
struct BodyStation {
    float z            = 0.0f;
    float floorCenterY = -0.34f;
    float sillOutX     =  0.86f;
    float sillY        = -0.33f;
    float midBodyX     =  0.92f;
    float midBodyY     = -0.02f;
    float shoulderX    =  0.88f;
    float shoulderY    =  0.25f;
    float roofRailX    =  0.60f;
    float roofRailY    =  0.27f;
    float centerTopY   =  0.28f;
    bool  inCabinGlass = false;
};

float archCutoutHeight(float z, float axleZ, float archRadius, float axleY, float baseSillY) {
    float dz = z - axleZ;
    if (std::fabs(dz) >= archRadius) return baseSillY;
    float h = axleY + std::sqrt(std::max(0.0f, archRadius * archRadius - dz * dz));
    return std::max(baseSillY, h);
}

BodyStation evalCoupeStation(float z, const VehicleConfig& cfg) {
    // Aurelia V6RS: balanced front-mid sports coupe (4.52 x 1.90 x 1.29 m)
    BodyStation st;
    st.z = z;

    st.floorCenterY = -0.345f;
    if (z < -1.85f) {
        float t = saturate((-1.85f - z) / 0.41f);
        st.floorCenterY = -0.345f + 0.045f * t * t;
    } else if (z > 1.55f) {
        float t = saturate((z - 1.55f) / 0.71f);
        st.floorCenterY = -0.345f + 0.16f * t;
    }

    float noseTaper  = smoothstepf(-2.26f, -1.62f, z);
    float tailTaper  = 1.0f - 0.13f * smoothstepf(1.55f, 2.26f, z);
    float frontFlare = 0.055f * std::exp(-((z - cfg.frontAxleZ) * (z - cfg.frontAxleZ)) / (0.48f * 0.48f));
    float doorPinch  = -0.042f * std::exp(-(z * z) / (0.62f * 0.62f));
    float rearHaunch = 0.078f * std::exp(-((z - cfg.rearAxleZ) * (z - cfg.rearAxleZ)) / (0.58f * 0.58f));

    float baseHalfW = clampf((0.66f + 0.225f * noseTaper) * tailTaper + frontFlare + doorPinch + rearHaunch, 0.58f, 0.955f);
    st.midBodyX  = baseHalfW;
    st.shoulderX = baseHalfW * 0.94f;
    st.sillOutX  = baseHalfW * 0.93f;

    float hoodY     = -0.22f + 0.47f * std::pow(smoothstepf(-2.26f, -0.78f, z), 0.68f);
    float cabinRise = smoothstepf(-0.76f, -0.08f, z);
    float cabinFall = smoothstepf( 0.26f,  1.56f, z);
    if (z < -0.76f) {
        st.centerTopY = hoodY;
    } else if (z <= 0.26f) {
        st.centerTopY = lerpf(hoodY, 0.808f, cabinRise);
    } else if (z <= 1.56f) {
        st.centerTopY = lerpf(0.808f, 0.425f, cabinFall);
    } else {
        float deckT    = saturate((z - 1.56f) / 0.70f);
        float ducktail = 0.052f * std::exp(-((z - 2.18f) * (z - 2.18f)) / (0.11f * 0.11f));
        st.centerTopY  = lerpf(0.425f, 0.375f, deckT) + ducktail;
    }

    float frontCrest = 0.045f * std::exp(-((z - cfg.frontAxleZ) * (z - cfg.frontAxleZ)) / (0.46f * 0.46f));
    float rearCrest  = 0.068f * std::exp(-((z - cfg.rearAxleZ)  * (z - cfg.rearAxleZ))  / (0.55f * 0.55f));
    float baseShoulderY = -0.18f + 0.40f * smoothstepf(-2.26f, -1.45f, z)
                        + 0.16f * smoothstepf(-0.60f, 1.40f, z)
                        + frontCrest + rearCrest;
    st.shoulderY = std::min(baseShoulderY, st.centerTopY + 0.03f);
    st.midBodyY  = lerpf(-0.22f, st.shoulderY, 0.52f);

    float cabinMask = smoothstepf(-0.74f, -0.18f, z) * (1.0f - smoothstepf(0.45f, 1.52f, z));
    st.inCabinGlass = (z > -0.72f && z < 1.48f);
    st.roofRailX    = lerpf(st.shoulderX * 0.68f, 0.585f, cabinMask);
    st.roofRailY    = lerpf(st.centerTopY - 0.012f, st.centerTopY - 0.028f, cabinMask);
    return st;
}

BodyStation evalMidEngineStation(float z, const VehicleConfig& cfg) {
    // Tempesta MR-X (Blue / Expert): Low (1.15 m), wide (1.98 m) cab-forward mid-engine sports car
    BodyStation st;
    st.z = z;

    st.floorCenterY = -0.355f;
    if (z < -1.80f) {
        float t = saturate((-1.80f - z) / 0.42f);
        st.floorCenterY = -0.355f + 0.055f * t * t;
    } else if (z > 1.38f) {
        float t = saturate((z - 1.38f) / 0.84f);
        st.floorCenterY = -0.355f + 0.23f * t; // Tall ground-effect diffuser upsweep
    }

    float noseTaper   = smoothstepf(-2.22f, -1.48f, z);
    float tailTaper   = 1.0f - 0.08f * smoothstepf(1.65f, 2.22f, z);
    float frontFlare  = 0.072f * std::exp(-((z - cfg.frontAxleZ) * (z - cfg.frontAxleZ)) / (0.44f * 0.44f));
    // Deep mid-engine side air intake pinch right behind cockpit doors
    float sideScoop   = -0.095f * std::exp(-((z - 0.16f) * (z - 0.16f)) / (0.46f * 0.46f));
    float rearHaunch  = 0.115f * std::exp(-((z - cfg.rearAxleZ) * (z - cfg.rearAxleZ)) / (0.56f * 0.56f));

    float baseHalfW = clampf((0.68f + 0.23f * noseTaper) * tailTaper + frontFlare + sideScoop + rearHaunch, 0.56f, 0.99f);
    st.midBodyX  = baseHalfW;
    st.shoulderX = baseHalfW * 0.93f;
    st.sillOutX  = std::max(baseHalfW * 0.95f, 0.88f * noseTaper * tailTaper);

    // Short plunging wedge nose -> forward teardrop canopy -> long low louvered mid-engine deck
    float noseY     = -0.28f + 0.40f * std::pow(smoothstepf(-2.22f, -1.06f, z), 0.78f);
    float cabinRise = smoothstepf(-1.06f, -0.36f, z);
    float cabinFall = smoothstepf(-0.02f,  1.18f, z);
    if (z < -1.06f) {
        st.centerTopY = noseY;
    } else if (z <= -0.02f) {
        st.centerTopY = lerpf(noseY, 0.668f, cabinRise); // 0.668 + 0.48 = 1.148 m total height!
    } else if (z <= 1.18f) {
        st.centerTopY = lerpf(0.668f, 0.345f, cabinFall);
    } else {
        float deckT = saturate((z - 1.18f) / 1.04f);
        float lip   = 0.038f * std::exp(-((z - 2.15f) * (z - 2.15f)) / (0.09f * 0.09f));
        st.centerTopY = lerpf(0.345f, 0.315f, deckT) + lip;
    }

    float frontCrest = 0.070f * std::exp(-((z - cfg.frontAxleZ) * (z - cfg.frontAxleZ)) / (0.42f * 0.42f));
    float rearCrest  = 0.095f * std::exp(-((z - cfg.rearAxleZ)  * (z - cfg.rearAxleZ))  / (0.54f * 0.54f));
    float baseShoulderY = -0.24f + 0.35f * smoothstepf(-2.22f, -1.35f, z)
                        + 0.17f * smoothstepf(-0.30f, 1.15f, z)
                        + frontCrest + rearCrest;
    st.shoulderY = std::min(baseShoulderY, st.centerTopY + 0.045f);
    st.midBodyY  = lerpf(-0.24f, st.shoulderY, 0.48f);

    float cabinMask = smoothstepf(-1.04f, -0.44f, z) * (1.0f - smoothstepf(0.10f, 1.12f, z));
    st.inCabinGlass = (z > -1.02f && z < 1.08f);
    // Teardrop canopy narrower than wide mid-engine rear haunches
    st.roofRailX    = lerpf(st.shoulderX * 0.60f, 0.515f, cabinMask);
    st.roofRailY    = lerpf(st.centerTopY - 0.010f, st.centerTopY - 0.025f, cabinMask);
    return st;
}

BodyStation evalFastbackGTStation(float z, const VehicleConfig& cfg) {
    // Maranello GT4 (Green / Intermediate): Long-hood fastback GT, cab-rearward tapered roof, Kamm ducktail
    BodyStation st;
    st.z = z;

    st.floorCenterY = -0.340f;
    if (z < -1.92f) {
        float t = saturate((-1.92f - z) / 0.41f);
        st.floorCenterY = -0.340f + 0.045f * t * t;
    } else if (z > 1.68f) {
        float t = saturate((z - 1.68f) / 0.65f);
        st.floorCenterY = -0.340f + 0.15f * t;
    }

    float noseTaper  = smoothstepf(-2.33f, -1.68f, z);
    float tailTaper  = 1.0f - 0.17f * smoothstepf(1.38f, 2.33f, z); // Classic tapered Kamm tail
    float frontFlare = 0.058f * std::exp(-((z - cfg.frontAxleZ) * (z - cfg.frontAxleZ)) / (0.52f * 0.52f));
    float waistSweep = -0.036f * std::exp(-((z + 0.10f) * (z + 0.10f)) / (0.72f * 0.72f));
    float rearHaunch = 0.084f * std::exp(-((z - cfg.rearAxleZ) * (z - cfg.rearAxleZ)) / (0.60f * 0.60f));

    float baseHalfW = clampf((0.64f + 0.235f * noseTaper) * tailTaper + frontFlare + waistSweep + rearHaunch, 0.56f, 0.945f);
    st.midBodyX  = baseHalfW;
    st.shoulderX = baseHalfW * 0.945f;
    st.sillOutX  = baseHalfW * 0.925f;

    // Very long sculpted front hood (z = -2.33 .. -0.44), cab-rearward roof peak at z = +0.42, sweeping fastback to integrated Kamm ducktail
    float powerDome = 0.036f * std::exp(-((z + 1.25f) * (z + 1.25f)) / (0.62f * 0.62f));
    float hoodY     = -0.19f + 0.46f * std::pow(smoothstepf(-2.33f, -0.44f, z), 0.62f) + powerDome;
    float cabinRise = smoothstepf(-0.44f,  0.24f, z);
    float cabinFall = smoothstepf( 0.54f,  1.95f, z);
    if (z < -0.44f) {
        st.centerTopY = hoodY;
    } else if (z <= 0.54f) {
        st.centerTopY = lerpf(hoodY, 0.832f, cabinRise);
    } else if (z <= 1.95f) {
        st.centerTopY = lerpf(0.832f, 0.445f, cabinFall);
    } else {
        float deckT = saturate((z - 1.95f) / 0.38f);
        float kammDucktail = 0.088f * std::exp(-((z - 2.26f) * (z - 2.26f)) / (0.10f * 0.10f));
        st.centerTopY = lerpf(0.445f, 0.420f, deckT) + kammDucktail;
    }

    float frontCrest = 0.048f * std::exp(-((z - cfg.frontAxleZ) * (z - cfg.frontAxleZ)) / (0.50f * 0.50f));
    float rearCrest  = 0.078f * std::exp(-((z - cfg.rearAxleZ)  * (z - cfg.rearAxleZ))  / (0.58f * 0.58f));
    float baseShoulderY = -0.16f + 0.41f * smoothstepf(-2.33f, -1.35f, z)
                        + 0.15f * smoothstepf(-0.20f, 1.55f, z)
                        + frontCrest + rearCrest;
    st.shoulderY = std::min(baseShoulderY, st.centerTopY + 0.02f);
    st.midBodyY  = lerpf(-0.21f, st.shoulderY, 0.54f);

    // Tapered fastback greenhouse narrowing smoothly toward the rear deck
    float cabinMask   = smoothstepf(-0.42f, 0.18f, z) * (1.0f - smoothstepf(0.75f, 1.88f, z));
    float rearTaper   = smoothstepf(0.25f, 1.85f, z);
    float targetRoofX = lerpf(0.575f, 0.395f, rearTaper);
    st.inCabinGlass   = (z > -0.40f && z < 1.84f);
    st.roofRailX      = lerpf(st.shoulderX * 0.66f, targetRoofX, cabinMask);
    st.roofRailY      = lerpf(st.centerTopY - 0.012f, st.centerTopY - 0.030f, cabinMask);
    return st;
}

BodyStation evalHotHatchStation(float z, const VehicleConfig& cfg) {
    // Fulmine RS3 (Yellow / Rookie): Compact (4.12 m), upright (1.44 m) rally hot hatchback, short rear overhang
    BodyStation st;
    st.z = z;

    st.floorCenterY = -0.325f;
    if (z < -1.72f) {
        float t = saturate((-1.72f - z) / 0.34f);
        st.floorCenterY = -0.325f + 0.040f * t * t;
    } else if (z > 1.66f) {
        float t = saturate((z - 1.66f) / 0.40f);
        st.floorCenterY = -0.325f + 0.12f * t;
    }

    float noseTaper = smoothstepf(-2.06f, -1.52f, z);
    float tailTaper = 1.0f - 0.09f * smoothstepf(1.68f, 2.06f, z);
    // Box-flared rally hatchback wheel arches
    float frontBoxFlare = 0.070f * std::exp(-((z - cfg.frontAxleZ) * (z - cfg.frontAxleZ)) / (0.42f * 0.42f));
    float rearBoxFlare  = 0.074f * std::exp(-((z - cfg.rearAxleZ)  * (z - cfg.rearAxleZ))  / (0.44f * 0.44f));

    float baseHalfW = clampf((0.67f + 0.185f * noseTaper) * tailTaper + frontBoxFlare + rearBoxFlare, 0.58f, 0.915f);
    st.midBodyX  = baseHalfW;
    st.shoulderX = baseHalfW * 0.95f;
    st.sillOutX  = baseHalfW * 0.94f;

    // Short higher hood -> steep windshield -> long tall flat hatchback roof -> steep rear tailgate!
    float hoodY     = -0.14f + 0.46f * std::pow(smoothstepf(-2.06f, -0.88f, z), 0.62f);
    float cabinRise = smoothstepf(-0.88f, -0.26f, z);
    if (z < -0.88f) {
        st.centerTopY = hoodY;
    } else if (z <= -0.26f) {
        st.centerTopY = lerpf(hoodY, 0.955f, cabinRise); // 0.955 + 0.48 = 1.435 m upright height!
    } else if (z <= 1.54f) {
        // Long nearly-flat hatchback roof extending over rear axle!
        float roofT = saturate((z + 0.26f) / 1.80f);
        st.centerTopY = lerpf(0.955f, 0.905f, roofT * roofT);
    } else {
        // Steep upright hatchback rear window & tailgate dropping to short bumper overhang
        float hatchT = smoothstepf(1.54f, 2.00f, z);
        st.centerTopY = lerpf(0.905f, 0.34f, hatchT);
    }

    float baseShoulderY = -0.10f + 0.38f * smoothstepf(-2.06f, -1.35f, z)
                        + 0.18f * smoothstepf(-0.70f, 1.75f, z);
    st.shoulderY = std::min(baseShoulderY, st.centerTopY - 0.02f);
    st.midBodyY  = lerpf(-0.20f, st.shoulderY, 0.52f);

    float cabinMask = smoothstepf(-0.86f, -0.30f, z) * (1.0f - smoothstepf(1.52f, 1.98f, z));
    st.inCabinGlass = (z > -0.84f && z < 1.96f);
    st.roofRailX    = lerpf(st.shoulderX * 0.78f, 0.635f, cabinMask);
    st.roofRailY    = lerpf(st.centerTopY - 0.014f, st.centerTopY - 0.028f, cabinMask);
    return st;
}

BodyStation evalBodyStation(CarArchetype arch, float z, const VehicleConfig& cfg) {
    BodyStation st;
    switch (arch) {
        case CarArchetype::BlueMidEngine:   st = evalMidEngineStation(z, cfg);  break;
        case CarArchetype::GreenFastbackGT: st = evalFastbackGTStation(z, cfg); break;
        case CarArchetype::YellowHotHatch:  st = evalHotHatchStation(z, cfg);   break;
        case CarArchetype::PlayerRedCoupe:
        default:                            st = evalCoupeStation(z, cfg);      break;
    }

    // Real 3D circular wheel arch cutouts fitted to each car's frontAxleZ & rearAxleZ
    const float axleY    = -0.145f;
    const float baseSill = st.floorCenterY + 0.012f;
    const float frontR   = (arch == CarArchetype::YellowHotHatch) ? 0.395f : 0.408f;
    const float rearR    = (arch == CarArchetype::BlueMidEngine)  ? 0.425f :
                           ((arch == CarArchetype::YellowHotHatch) ? 0.398f : 0.418f);
    float sY = archCutoutHeight(z, cfg.frontAxleZ, frontR, axleY, baseSill);
    sY       = archCutoutHeight(z, cfg.rearAxleZ,  rearR,  axleY, sY);
    st.sillY = std::min(sY, st.shoulderY - 0.045f);
    if (st.sillY > baseSill + 0.02f) {
        st.midBodyY = std::max(st.midBodyY, lerpf(st.sillY, st.shoulderY, 0.42f));
    }
    return st;
}

void smoothNormalsRange(MeshData& mesh, size_t vStart, size_t iStart) {
    for (size_t v = vStart; v < mesh.vertices.size(); ++v) {
        mesh.vertices[v].normal = Vec3(0.0f, 0.0f, 0.0f);
    }
    for (size_t i = iStart; i + 2 < mesh.indices.size(); i += 3) {
        uint32_t i0 = mesh.indices[i];
        uint32_t i1 = mesh.indices[i + 1];
        uint32_t i2 = mesh.indices[i + 2];
        if (i0 < vStart || i1 < vStart || i2 < vStart) continue;
        Vec3 fn = cross(mesh.vertices[i1].pos - mesh.vertices[i0].pos,
                        mesh.vertices[i2].pos - mesh.vertices[i0].pos);
        mesh.vertices[i0].normal += fn;
        mesh.vertices[i1].normal += fn;
        mesh.vertices[i2].normal += fn;
    }
    for (size_t v = vStart; v < mesh.vertices.size(); ++v) {
        mesh.vertices[v].normal = mesh.vertices[v].normal.normalized(Vec3(0.0f, 1.0f, 0.0f));
    }
}

} // namespace

CarModelMeshes CarMeshBuilder::build(const VehicleConfig& baseCfg, CarArchetype archetype) {
    VehicleConfig cfg = baseCfg;
    cfg.applyArchetypeGeometry(archetype);
    const CarArchetypeSpec spec = getCarArchetypeSpec(archetype);

    CarModelMeshes out;

    const Vec4 paintColor{spec.paintColorLin.x, spec.paintColorLin.y, spec.paintColorLin.z, 1.0f};
    const Vec4 carbonCol {0.105f, 0.110f, 0.120f, 0.0f};
    const Vec4 alloyCol  {0.84f,  0.86f,  0.89f,  0.0f};
    const Vec4 darkRimCol{0.24f,  0.26f,  0.29f,  0.0f};
    const Vec4 cabinCol  {0.135f, 0.132f, 0.142f, 0.0f};
    const Vec4 seatCol   = (archetype == CarArchetype::BlueMidEngine)  ? Vec4(0.14f, 0.17f, 0.24f, 0.0f) :
                           (archetype == CarArchetype::GreenFastbackGT)? Vec4(0.28f, 0.19f, 0.11f, 0.0f) :
                           (archetype == CarArchetype::YellowHotHatch) ? Vec4(0.16f, 0.16f, 0.17f, 0.0f) :
                                                                         Vec4(0.20f, 0.16f, 0.14f, 0.0f);

    // Per-archetype UV slice inside stacked 4-plate atlas (each row is 0.25 of V)
    const int   plateRow = static_cast<int>(archetype) & 3;
    const float plateV0  = static_cast<float>(plateRow) * 0.25f + 0.005f;
    const float plateV1  = static_cast<float>(plateRow + 1) * 0.25f - 0.005f;

    const float halfLen = cfg.bodyLengthM * 0.5f;
    const float zFront  = -halfLen;
    const float zRear   =  halfLen;

    // Archetype glazing longitudinal boundaries
    float winSideZ0 = -0.58f, winSideZ1 = 1.12f;
    float winWindZ0 = -0.70f, winWindZ1 = -0.12f;
    float winRearZ0 =  0.44f, winRearZ1 =  1.45f;
    bool  rearDeckIsGlass = true;

    if (archetype == CarArchetype::BlueMidEngine) {
        winSideZ0 = -0.88f; winSideZ1 =  0.48f;
        winWindZ0 = -1.00f; winWindZ1 = -0.36f;
        winRearZ0 =  0.08f; winRearZ1 =  0.96f; // Narrow smoked engine-bay cover glass
    } else if (archetype == CarArchetype::GreenFastbackGT) {
        winSideZ0 = -0.30f; winSideZ1 =  1.36f;
        winWindZ0 = -0.38f; winWindZ1 =  0.22f;
        winRearZ0 =  0.66f; winRearZ1 =  1.78f;
    } else if (archetype == CarArchetype::YellowHotHatch) {
        winSideZ0 = -0.74f; winSideZ1 =  1.46f;
        winWindZ0 = -0.82f; winWindZ1 = -0.26f;
        winRearZ0 =  1.52f; winRearZ1 =  1.94f; // Steep rear hatchback glass!
        out.steeringWheelPivot = Vec3(-0.35f, 0.30f, -0.44f);
    }

    // ========================================================================
    // 1. Sculpted Lofted Clearcoat Body Shell (64 longitudinal stations)
    // ========================================================================
    const int numZ = 64;
    std::vector<BodyStation> stations(numZ);
    for (int iz = 0; iz < numZ; ++iz) {
        float t = static_cast<float>(iz) / static_cast<float>(numZ - 1);
        float z = lerpf(zFront, zRear, t);
        stations[iz] = evalBodyStation(archetype, z, cfg);
    }

    {
        size_t skinVertStart = out.bodyOpaque.vertices.size();
        size_t skinIdxStart  = out.bodyOpaque.indices.size();
        const int kCols = 11;

        for (int iz = 0; iz < numZ; ++iz) {
            const BodyStation& s = stations[iz];
            float shInX = lerpf(s.shoulderX, s.roofRailX, 0.22f);
            float shInY = lerpf(s.shoulderY, s.roofRailY, 0.18f);

            Vec3 rowPts[kCols] = {
                {-s.sillOutX,  s.sillY,      s.z},
                {-s.midBodyX,  s.midBodyY,   s.z},
                {-s.shoulderX, s.shoulderY,  s.z},
                {-shInX,       shInY,        s.z},
                {-s.roofRailX, s.roofRailY,  s.z},
                { 0.0f,        s.centerTopY, s.z},
                { s.roofRailX, s.roofRailY,  s.z},
                { shInX,       shInY,        s.z},
                { s.shoulderX, s.shoulderY,  s.z},
                { s.midBodyX,  s.midBodyY,   s.z},
                { s.sillOutX,  s.sillY,      s.z}
            };

            float vCoord = (s.z - zFront) * 0.45f;
            for (int ic = 0; ic < kCols; ++ic) {
                float uCoord = static_cast<float>(ic) / static_cast<float>(kCols - 1);
                out.bodyOpaque.vertices.push_back({
                    rowPts[ic],
                    Vec3(0.0f, 1.0f, 0.0f),
                    Vec4(1.0f, 0.0f, 0.0f, 1.0f),
                    Vec2(uCoord, vCoord),
                    paintColor,
                    static_cast<uint32_t>(MaterialId::CarPaintClearcoat)
                });
                out.bodyOpaque.bounds.expand(rowPts[ic]);
            }
        }

        for (int iz = 0; iz < numZ - 1; ++iz) {
            const BodyStation& s0 = stations[iz];
            const BodyStation& s1 = stations[iz + 1];
            bool glassZone = (s0.inCabinGlass && s1.inCabinGlass);

            for (int ic = 0; ic < kCols - 1; ++ic) {
                uint32_t a0 = static_cast<uint32_t>(skinVertStart + iz * kCols + ic);
                uint32_t a1 = a0 + 1;
                uint32_t b0 = a0 + static_cast<uint32_t>(kCols);
                uint32_t b1 = b0 + 1;

                bool isSideWindowStrip = (ic == 3 || ic == 6) && (s0.z > winSideZ0 && s1.z < winSideZ1);
                bool isWindshieldStrip = (ic == 4 || ic == 5) && (s0.z > winWindZ0 && s1.z < winWindZ1);
                bool isRearGlassStrip  = rearDeckIsGlass && (ic == 4 || ic == 5) && (s0.z > winRearZ0 && s1.z < winRearZ1);

                if (glassZone && (isSideWindowStrip || isWindshieldStrip || isRearGlassStrip)) {
                    const Vec3& p0 = out.bodyOpaque.vertices[a0].pos;
                    const Vec3& p1 = out.bodyOpaque.vertices[a1].pos;
                    const Vec3& p2 = out.bodyOpaque.vertices[b1].pos;
                    const Vec3& p3 = out.bodyOpaque.vertices[b0].pos;
                    appendQuad(out.bodyGlass, p0, p3, p2, p1,
                               {0, 0}, {0, 1}, {1, 1}, {1, 0},
                               Vec4(0.07f, 0.09f, 0.11f, 0.58f), MaterialId::CarTintedGlass);
                } else {
                    out.bodyOpaque.indices.push_back(a0);
                    out.bodyOpaque.indices.push_back(b0);
                    out.bodyOpaque.indices.push_back(b1);
                    out.bodyOpaque.indices.push_back(a0);
                    out.bodyOpaque.indices.push_back(b1);
                    out.bodyOpaque.indices.push_back(a1);
                }
            }
        }
        smoothNormalsRange(out.bodyOpaque, skinVertStart, skinIdxStart);
        smoothNormalsRange(out.bodyGlass,  0,             0);
    }

    // ========================================================================
    // 2. Pillars, Window Frames, Rolled Fender Flanges & Closed 3D Wheelwells
    // ========================================================================
    for (int iz = 0; iz < numZ - 1; ++iz) {
        const BodyStation& s0 = stations[iz];
        const BodyStation& s1 = stations[iz + 1];

        for (float side : {-1.0f, 1.0f}) {
            Vec3 lip0(side * s0.sillOutX, s0.sillY, s0.z);
            Vec3 lip1(side * s1.sillOutX, s1.sillY, s1.z);
            Vec3 in0 (side * (s0.sillOutX - 0.055f), s0.sillY - 0.008f, s0.z);
            Vec3 in1 (side * (s1.sillOutX - 0.055f), s1.sillY - 0.008f, s1.z);

            if (side > 0.0f) {
                appendQuad(out.bodyOpaque, lip0, lip1, in1, in0, {0,0}, {1,0}, {1,1}, {0,1}, paintColor, MaterialId::CarPaintClearcoat);
            } else {
                appendQuad(out.bodyOpaque, lip1, lip0, in0, in1, {0,0}, {1,0}, {1,1}, {0,1}, paintColor, MaterialId::CarPaintClearcoat);
            }

            bool inWheelWell = (std::fabs(s0.z - cfg.frontAxleZ) < 0.44f) || (std::fabs(s0.z - cfg.rearAxleZ) < 0.45f);
            if (inWheelWell) {
                Vec3 tub0(side * 0.44f, s0.sillY - 0.015f, s0.z);
                Vec3 tub1(side * 0.44f, s1.sillY - 0.015f, s1.z);
                Vec3 flr0(side * 0.44f, s0.floorCenterY,   s0.z);
                Vec3 flr1(side * 0.44f, s1.floorCenterY,   s1.z);
                if (side > 0.0f) {
                    appendQuad(out.bodyOpaque, in0, in1, tub1, tub0, {0,0}, {1,0}, {1,1}, {0,1}, carbonCol, MaterialId::CarMatteCarbon);
                    appendQuad(out.bodyOpaque, tub0, tub1, flr1, flr0, {0,0}, {1,0}, {1,1}, {0,1}, carbonCol, MaterialId::CarMatteCarbon);
                } else {
                    appendQuad(out.bodyOpaque, in1, in0, tub0, tub1, {0,0}, {1,0}, {1,1}, {0,1}, carbonCol, MaterialId::CarMatteCarbon);
                    appendQuad(out.bodyOpaque, tub1, tub0, flr0, flr1, {0,0}, {1,0}, {1,1}, {0,1}, carbonCol, MaterialId::CarMatteCarbon);
                }
            } else {
                Vec3 flr0(side * (s0.sillOutX - 0.06f), s0.floorCenterY, s0.z);
                Vec3 flr1(side * (s1.sillOutX - 0.06f), s1.floorCenterY, s1.z);
                if (side > 0.0f) {
                    appendQuad(out.bodyOpaque, in0, in1, flr1, flr0, {0,0}, {1,0}, {1,1}, {0,1}, carbonCol, MaterialId::CarMatteCarbon);
                } else {
                    appendQuad(out.bodyOpaque, in1, in0, flr0, flr1, {0,0}, {1,0}, {1,1}, {0,1}, carbonCol, MaterialId::CarMatteCarbon);
                }
            }

            if (s0.inCabinGlass && s1.inCabinGlass) {
                Vec3 r0(side * s0.roofRailX, s0.roofRailY, s0.z);
                Vec3 r1(side * s1.roofRailX, s1.roofRailY, s1.z);
                bool isPaintedPillar = (s0.z < winWindZ1 || s0.z > winRearZ0);
                appendCylinder(out.bodyOpaque, r0, r1, 0.023f, 0.023f, 6,
                               isPaintedPillar ? paintColor : carbonCol,
                               isPaintedPillar ? MaterialId::CarPaintClearcoat : MaterialId::CarMatteCarbon, false);
                if (s0.z > winSideZ0 - 0.02f && s1.z < winSideZ1 + 0.02f) {
                    Vec3 sh0(side * lerpf(s0.shoulderX, s0.roofRailX, 0.22f), lerpf(s0.shoulderY, s0.roofRailY, 0.18f), s0.z);
                    Vec3 sh1(side * lerpf(s1.shoulderX, s1.roofRailX, 0.22f), lerpf(s1.shoulderY, s1.roofRailY, 0.18f), s1.z);
                    appendCylinder(out.bodyOpaque, sh0, sh1, 0.015f, 0.015f, 5, carbonCol, MaterialId::CarMatteCarbon, false);
                }
            }
        }

        Vec3 uL0(-s0.sillOutX + 0.06f, s0.floorCenterY, s0.z);
        Vec3 uR0( s0.sillOutX - 0.06f, s0.floorCenterY, s0.z);
        Vec3 uL1(-s1.sillOutX + 0.06f, s1.floorCenterY, s1.z);
        Vec3 uR1( s1.sillOutX - 0.06f, s1.floorCenterY, s1.z);
        appendQuad(out.bodyOpaque, uL0, uR0, uR1, uL1, {0,0}, {1,0}, {1,1}, {0,1}, carbonCol, MaterialId::CarMatteCarbon);
    }

    // Transverse front & rear bulkheads closing all 4 wheelwell cavities (eliminates rear wheelwell sky leaks!)
    for (float axleZ : {cfg.frontAxleZ, cfg.rearAxleZ}) {
        for (float endOff : {-0.435f, 0.435f}) {
            float zWall = clampf(axleZ + endOff, zFront + 0.05f, zRear - 0.05f);
            BodyStation sw = evalBodyStation(archetype, zWall, cfg);
            for (float side : {-1.0f, 1.0f}) {
                float xIn  = side * 0.44f;
                float xOut = side * (sw.sillOutX - 0.045f);
                Vec3 ctr((xIn + xOut) * 0.5f, (sw.floorCenterY + sw.shoulderY * 0.78f) * 0.5f, zWall);
                appendBox(out.bodyOpaque, ctr, Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                          Vec3(std::fabs(xOut - xIn) * 0.52f, (sw.shoulderY * 0.78f - sw.floorCenterY) * 0.52f, 0.022f),
                          carbonCol, MaterialId::CarMatteCarbon);
            }
        }
    }

    // B-pillars
    {
        float bPillarZ = (archetype == CarArchetype::BlueMidEngine)   ? -0.02f :
                         (archetype == CarArchetype::GreenFastbackGT) ?  0.56f :
                         (archetype == CarArchetype::YellowHotHatch)  ?  0.22f : 0.24f;
        BodyStation sb = evalBodyStation(archetype, bPillarZ, cfg);
        for (float side : {-1.0f, 1.0f}) {
            Vec3 bBot(side * lerpf(sb.shoulderX, sb.roofRailX, 0.24f), lerpf(sb.shoulderY, sb.roofRailY, 0.20f), bPillarZ);
            Vec3 bTop(side * sb.roofRailX, sb.roofRailY, bPillarZ + 0.04f);
            appendBox(out.bodyOpaque, (bBot + bTop) * 0.5f, Vec3(1,0,0), (bTop - bBot).normalized(), Vec3(0,0,1),
                      Vec3(0.018f, (bTop - bBot).length() * 0.5f, 0.052f), carbonCol, MaterialId::CarMatteCarbon);
        }
        if (archetype == CarArchetype::YellowHotHatch) {
            // Hatchback rear C-pillar framing side rear quarter glass
            BodyStation sc = evalBodyStation(archetype, 1.05f, cfg);
            for (float side : {-1.0f, 1.0f}) {
                Vec3 cBot(side * lerpf(sc.shoulderX, sc.roofRailX, 0.24f), lerpf(sc.shoulderY, sc.roofRailY, 0.20f), 1.05f);
                Vec3 cTop(side * sc.roofRailX, sc.roofRailY, 1.08f);
                appendBox(out.bodyOpaque, (cBot + cTop) * 0.5f, Vec3(1,0,0), (cTop - cBot).normalized(), Vec3(0,0,1),
                          Vec3(0.016f, (cTop - cBot).length() * 0.5f, 0.042f), carbonCol, MaterialId::CarMatteCarbon);
            }
        }
    }

    // ========================================================================
    // 3. Doors, Mirrors, Side Intakes & Archetype Body Features
    // ========================================================================
    {
        float zMirror = (archetype == CarArchetype::BlueMidEngine)   ? -0.78f :
                        (archetype == CarArchetype::GreenFastbackGT) ? -0.26f :
                        (archetype == CarArchetype::YellowHotHatch)  ? -0.64f : -0.52f;
        float zDoor0  = zMirror - 0.10f;
        float zDoor1  = zMirror + 0.96f;

        for (float side : {-1.0f, 1.0f}) {
            for (float zDoor : {zDoor0, zDoor1}) {
                BodyStation sd = evalBodyStation(archetype, zDoor, cfg);
                Vec3 pTop(side * (sd.shoulderX + 0.003f), sd.shoulderY - 0.02f, zDoor);
                Vec3 pMid(side * (sd.midBodyX  + 0.003f), sd.midBodyY,          zDoor + 0.03f);
                Vec3 pBot(side * (sd.sillOutX  + 0.003f), sd.sillY + 0.04f,     zDoor);
                appendCylinder(out.bodyOpaque, pTop, pMid, 0.0042f, 0.0042f, 4, carbonCol, MaterialId::CarMatteCarbon, false);
                appendCylinder(out.bodyOpaque, pMid, pBot, 0.0042f, 0.0042f, 4, carbonCol, MaterialId::CarMatteCarbon, false);
            }

            // Door handle
            BodyStation sh = evalBodyStation(archetype, zDoor1 - 0.20f, cfg);
            appendBox(out.bodyOpaque, Vec3(side * (sh.shoulderX + 0.010f), sh.shoulderY - 0.055f, zDoor1 - 0.20f),
                      Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                      Vec3(0.012f, 0.017f, 0.090f), alloyCol, MaterialId::CarBrushedAlloy);

            // Side rear-view mirror on sculpted stalk
            BodyStation sm = evalBodyStation(archetype, zMirror, cfg);
            Vec3 stalkBase(side * (sm.shoulderX - 0.03f), sm.shoulderY + 0.025f, zMirror);
            Vec3 mirrorCtr(side * (sm.shoulderX + 0.135f), sm.shoulderY + 0.105f, zMirror + 0.03f);
            appendCylinder(out.bodyOpaque, stalkBase, mirrorCtr - Vec3(side * 0.03f, 0.01f, 0.0f),
                           0.020f, 0.015f, 6, carbonCol, MaterialId::CarMatteCarbon, false);
            appendBox(out.bodyOpaque, mirrorCtr, Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                      Vec3(0.082f, 0.046f, 0.052f), paintColor, MaterialId::CarPaintClearcoat);
            appendBox(out.bodyOpaque, mirrorCtr + Vec3(0.0f, 0.0f, 0.051f), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                      Vec3(0.070f, 0.036f, 0.005f), alloyCol, MaterialId::CarBrushedAlloy);

            // Side rocker skirt blade
            appendBox(out.bodyOpaque, Vec3(side * (cfg.bodyWidthM * 0.465f), -0.335f, 0.0f),
                      Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                      Vec3(0.042f, 0.013f, cfg.wheelbaseM * 0.30f), carbonCol, MaterialId::CarMatteCarbon);

            if (archetype == CarArchetype::BlueMidEngine) {
                // Large mid-engine triangular side air intakes & vertical carbon aero splitter blades!
                BodyStation si = evalBodyStation(archetype, 0.46f, cfg);
                appendBox(out.bodyOpaque, Vec3(side * (si.midBodyX - 0.01f), si.midBodyY + 0.05f, 0.46f),
                          Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                          Vec3(0.055f, 0.145f, 0.24f), carbonCol, MaterialId::CarMatteCarbon);
                appendBox(out.bodyOpaque, Vec3(side * (si.midBodyX + 0.032f), si.midBodyY + 0.06f, 0.42f),
                          Vec3(1,0,0), Vec3(0, 0.97f, 0.24f * side).normalized(), Vec3(0, -0.24f * side, 0.97f).normalized(),
                          Vec3(0.012f, 0.165f, 0.22f), carbonCol, MaterialId::CarMatteCarbon);
                // Flying buttress C-pillar strakes over rear engine deck
                Vec3 fb0(side * 0.51f, 0.61f, 0.10f);
                Vec3 fb1(side * 0.72f, 0.36f, 1.32f);
                appendCylinder(out.bodyOpaque, fb0, fb1, 0.032f, 0.024f, 6, paintColor, MaterialId::CarPaintClearcoat, false);
            } else if (archetype == CarArchetype::GreenFastbackGT) {
                // Front-fender GT extractor gills behind front wheels
                BodyStation sg = evalBodyStation(archetype, -0.82f, cfg);
                for (int g = 0; g < 2; ++g) {
                    appendBox(out.bodyOpaque, Vec3(side * (sg.midBodyX - 0.005f), sg.midBodyY + 0.08f, -0.84f + g * 0.08f),
                              Vec3(1,0,0), Vec3(0, 0.95f, 0.30f).normalized(), Vec3(0, -0.30f, 0.95f).normalized(),
                              Vec3(0.018f, 0.085f, 0.018f), carbonCol, MaterialId::CarMatteCarbon);
                }
            } else if (archetype == CarArchetype::PlayerRedCoupe) {
                BodyStation si = evalBodyStation(archetype, 0.72f, cfg);
                appendBox(out.bodyOpaque, Vec3(side * (si.midBodyX - 0.015f), si.midBodyY + 0.05f, 0.72f),
                          Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                          Vec3(0.028f, 0.095f, 0.13f), carbonCol, MaterialId::CarMatteCarbon);
            }
        }

        // Mid-engine transverse engine-deck louvers on Blue Tempesta MR-X
        if (archetype == CarArchetype::BlueMidEngine) {
            for (int lv = 0; lv < 5; ++lv) {
                float lz = 0.34f + static_cast<float>(lv) * 0.16f;
                BodyStation sl = evalBodyStation(archetype, lz, cfg);
                appendBox(out.bodyOpaque, Vec3(0.0f, sl.centerTopY + 0.006f, lz),
                          Vec3(1,0,0), Vec3(0, 0.96f, -0.28f).normalized(), Vec3(0, 0.28f, 0.96f).normalized(),
                          Vec3(0.32f, 0.008f, 0.042f), carbonCol, MaterialId::CarMatteCarbon);
            }
        } else if (archetype == CarArchetype::GreenFastbackGT) {
            // Twin long-hood extractor vents on Green Maranello GT4
            BodyStation sv = evalBodyStation(archetype, -1.36f, cfg);
            for (float side : {-1.0f, 1.0f}) {
                appendBox(out.bodyOpaque, Vec3(side * 0.28f, sv.centerTopY - 0.018f, -1.36f),
                          Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                          Vec3(0.11f, 0.012f, 0.20f), carbonCol, MaterialId::CarMatteCarbon);
            }
        }
    }

    // ========================================================================
    // 4. Front Fascia: Bumper, Grille, Splitter, Flush Headlights & Plate
    //    (Headlights recessed cleanly BELOW hood skin — zero hood pokethrough!)
    // ========================================================================
    {
        const BodyStation& sf = stations.front();
        const float zBumper = zFront + 0.03f;
        appendBox(out.bodyOpaque, Vec3(0.0f, -0.19f, zBumper), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                  Vec3(sf.midBodyX * 0.92f, 0.105f, 0.038f), paintColor, MaterialId::CarPaintClearcoat);

        float grilleW = (archetype == CarArchetype::GreenFastbackGT) ? 0.52f :
                        (archetype == CarArchetype::YellowHotHatch)  ? 0.48f : 0.45f;
        appendBox(out.bodyOpaque, Vec3(0.0f, -0.215f, zFront - 0.004f), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                  Vec3(grilleW, 0.082f, 0.022f), carbonCol, MaterialId::CarMatteCarbon);

        if (archetype == CarArchetype::GreenFastbackGT) {
            // Classic alloy GT cross-bar + vertical egg-crate strakes
            appendBox(out.bodyOpaque, Vec3(0.0f, -0.215f, zFront - 0.020f), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                      Vec3(0.50f, 0.008f, 0.010f), alloyCol, MaterialId::CarBrushedAlloy);
            for (int vs = -3; vs <= 3; ++vs) {
                appendBox(out.bodyOpaque, Vec3(vs * 0.13f, -0.215f, zFront - 0.018f), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                          Vec3(0.006f, 0.072f, 0.009f), alloyCol, MaterialId::CarBrushedAlloy);
            }
        } else {
            for (int sl = -1; sl <= 1; ++sl) {
                appendBox(out.bodyOpaque, Vec3(0.0f, -0.215f + sl * 0.034f, zFront - 0.018f), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                          Vec3(grilleW - 0.02f, 0.006f, 0.010f), carbonCol, MaterialId::CarMatteCarbon);
            }
        }

        // Front aero splitter
        appendBox(out.bodyOpaque, Vec3(0.0f, sf.floorCenterY + 0.025f, zFront + 0.01f), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                  Vec3(sf.midBodyX * 0.96f, 0.013f, 0.105f), carbonCol, MaterialId::CarMatteCarbon);

        const float zHL = zFront + 0.12f;
        const BodyStation sHL = evalBodyStation(archetype, zHL, cfg);
        // Position headlight center strictly below shoulderY/centerTopY so top edge never pokes above hood in Hood View!
        const float hlY = std::min(sHL.shoulderY, sHL.centerTopY) - 0.056f;

        for (float side : {-1.0f, 1.0f}) {
            appendBox(out.bodyOpaque, Vec3(side * sf.midBodyX * 0.95f, sf.floorCenterY + 0.07f, zFront + 0.04f),
                      Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                      Vec3(0.012f, 0.050f, 0.085f), carbonCol, MaterialId::CarMatteCarbon);
            appendBox(out.bodyOpaque, Vec3(side * (sf.midBodyX * 0.72f), -0.215f, zFront + 0.02f),
                      Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                      Vec3(0.12f, 0.060f, 0.028f), carbonCol, MaterialId::CarMatteCarbon);

            Vec3 hlCtr(side * (sHL.shoulderX * 0.74f), hlY, zHL);
            Vec3 hlRight = Vec3(1.0f, 0.06f * side, 0.25f * side).normalized();
            Vec3 hlFwd   = Vec3(0.24f * side, -0.10f, -0.96f).normalized();
            Vec3 hlUp    = cross(hlRight, -hlFwd).normalized();

            appendBox(out.bodyOpaque, hlCtr, hlRight, hlUp, -hlFwd,
                      Vec3(0.155f, 0.036f, 0.058f), carbonCol, MaterialId::CarMatteCarbon);
            appendCylinder(out.bodyOpaque, hlCtr - hlRight * 0.04f, hlCtr - hlRight * 0.04f + hlFwd * 0.048f,
                           0.028f, 0.024f, 10, Vec4(1.0f, 0.96f, 0.88f, 1.0f), MaterialId::CarHeadlightEmis, true);
            appendCylinder(out.bodyOpaque, hlCtr + hlRight * 0.045f, hlCtr + hlRight * 0.045f + hlFwd * 0.048f,
                           0.024f, 0.020f, 10, Vec4(1.0f, 0.96f, 0.88f, 1.0f), MaterialId::CarHeadlightEmis, true);
            appendBox(out.bodyOpaque, hlCtr - hlUp * 0.026f + hlFwd * 0.045f, hlRight, hlUp, -hlFwd,
                      Vec3(0.145f, 0.008f, 0.012f), Vec4(1.0f, 0.97f, 0.92f, 1.0f), MaterialId::CarHeadlightEmis);
        }

        // Front license plate mapped to archetype's row in licensePlateAlbedo
        appendBox(out.bodyOpaque, Vec3(0.0f, -0.145f, zFront - 0.022f), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                  Vec3(0.220f, 0.052f, 0.008f), carbonCol, MaterialId::CarMatteCarbon);
        appendQuad(out.bodyOpaque,
                   Vec3( 0.215f, -0.193f, zFront - 0.031f), Vec3(-0.215f, -0.193f, zFront - 0.031f),
                   Vec3(-0.215f, -0.097f, zFront - 0.031f), Vec3( 0.215f, -0.097f, zFront - 0.031f),
                   {0.0f, plateV1}, {1.0f, plateV1}, {1.0f, plateV0}, {0.0f, plateV0},
                   Vec4(1.0f, 1.0f, 1.0f, 0.0f), MaterialId::CarLicensePlate);
    }

    // ========================================================================
    // 5. Distinct Archetype Rear Fascias, Lighting Signatures, Diffusers & Wings
    // ========================================================================
    if (archetype == CarArchetype::BlueMidEngine) {
        // Tempesta MR-X: Ultra-slim horizontal dual LED blades, tall 6-strake dark diffuser, high center exhausts
        appendBox(out.bodyOpaque, Vec3(0.0f, 0.17f, zRear - 0.035f), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                  Vec3(0.88f, 0.13f, 0.040f), paintColor, MaterialId::CarPaintClearcoat);
        appendBox(out.bodyOpaque, Vec3(0.0f, 0.21f, zRear - 0.004f), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                  Vec3(0.89f, 0.052f, 0.022f), carbonCol, MaterialId::CarMatteCarbon);

        for (float side : {-1.0f, 1.0f}) {
            // Ultra-slim horizontal twin laser tail-lamp blades
            appendBox(out.bodyOpaque, Vec3(side * 0.62f, 0.228f, zRear + 0.018f), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                      Vec3(0.24f, 0.007f, 0.012f), Vec4(0.98f, 0.05f, 0.04f, 1.0f), MaterialId::CarTaillightRunning);
            appendBox(out.bodyOpaque, Vec3(side * 0.64f, 0.198f, zRear + 0.018f), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                      Vec3(0.20f, 0.006f, 0.012f), Vec4(0.98f, 0.05f, 0.04f, 1.0f), MaterialId::CarTaillightRunning);
            // Dynamic Brake Light bar between the slim blades
            appendBox(out.bodyOpaque, Vec3(side * 0.62f, 0.213f, zRear + 0.020f), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                      Vec3(0.22f, 0.012f, 0.012f), Vec4(1.0f, 0.08f, 0.04f, 1.0f), MaterialId::CarBrakeLightEmis);
            // Slim white reverse strip
            appendBox(out.bodyOpaque, Vec3(side * 0.31f, 0.196f, zRear + 0.018f), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                      Vec3(0.06f, 0.009f, 0.010f), Vec4(0.96f, 0.98f, 1.0f, 1.0f), MaterialId::CarReverseLight);
        }

        // High center-mounted twin titanium exhaust cannons above diffuser
        for (float exX : {-0.13f, 0.13f}) {
            appendCylinder(out.bodyOpaque, Vec3(exX, 0.085f, zRear - 0.10f), Vec3(exX, 0.088f, zRear + 0.04f),
                           0.052f, 0.055f, 14, alloyCol, MaterialId::CarBrushedAlloy, false);
            appendCylinder(out.bodyOpaque, Vec3(exX, 0.085f, zRear - 0.08f), Vec3(exX, 0.088f, zRear + 0.036f),
                           0.043f, 0.045f, 12, carbonCol, MaterialId::CarMatteCarbon, true);
        }

        // Massive dark ground-effect 6-strake rear diffuser
        appendBox(out.bodyOpaque, Vec3(0.0f, -0.09f, zRear - 0.03f), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                  Vec3(0.76f, 0.115f, 0.065f), carbonCol, MaterialId::CarMatteCarbon);
        for (float fx : {-0.64f, -0.40f, -0.16f, 0.16f, 0.40f, 0.64f}) {
            appendBox(out.bodyOpaque, Vec3(fx, -0.15f, zRear + 0.015f), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                      Vec3(0.012f, 0.105f, 0.095f), carbonCol, MaterialId::CarMatteCarbon);
        }

        // Rear plate tucked between center exhausts & diffuser
        appendBox(out.bodyOpaque, Vec3(0.0f, -0.025f, zRear + 0.032f), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                  Vec3(0.22f, 0.052f, 0.010f), carbonCol, MaterialId::CarMatteCarbon);
        appendQuad(out.bodyOpaque,
                   Vec3(-0.21f, -0.072f, zRear + 0.044f), Vec3( 0.21f, -0.072f, zRear + 0.044f),
                   Vec3( 0.21f,  0.022f, zRear + 0.044f), Vec3(-0.21f,  0.022f, zRear + 0.044f),
                   {0.0f, plateV1}, {1.0f, plateV1}, {1.0f, plateV0}, {0.0f, plateV0},
                   Vec4(1.0f, 1.0f, 1.0f, 0.0f), MaterialId::CarLicensePlate);

    } else if (archetype == CarArchetype::GreenFastbackGT) {
        // Maranello GT4: Sculpted Kamm tail with FOUR PAIRED ROUND TAIL LAMPS (2 per side), no wing
        appendBox(out.bodyOpaque, Vec3(0.0f, 0.20f, zRear - 0.04f), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                  Vec3(0.76f, 0.19f, 0.045f), paintColor, MaterialId::CarPaintClearcoat);
        appendBox(out.bodyOpaque, Vec3(0.0f, -0.04f, zRear - 0.05f), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                  Vec3(0.56f, 0.085f, 0.045f), paintColor, MaterialId::CarPaintClearcoat);

        for (float side : {-1.0f, 1.0f}) {
            // Paired round tail lamps (outer + inner round recessed nacelles!)
            for (int ri = 0; ri < 2; ++ri) {
                float lx = side * (0.61f - ri * 0.165f);
                float ly = 0.265f;
                appendCylinder(out.bodyOpaque, Vec3(lx, ly, zRear - 0.02f), Vec3(lx, ly, zRear + 0.015f),
                               0.064f, 0.060f, 16, carbonCol, MaterialId::CarMatteCarbon, true);
                // Outer glowing ruby running-light ring
                appendCylinder(out.bodyOpaque, Vec3(lx, ly, zRear + 0.008f), Vec3(lx, ly, zRear + 0.024f),
                               0.054f, 0.052f, 16, Vec4(0.95f, 0.05f, 0.04f, 1.0f), MaterialId::CarTaillightRunning, true);
                // Inner core: outer lamp = intense dynamic Brake core; inner lamp = Brake ring + white Reverse center
                appendCylinder(out.bodyOpaque, Vec3(lx, ly, zRear + 0.016f), Vec3(lx, ly, zRear + 0.030f),
                               0.036f, 0.034f, 14, Vec4(1.0f, 0.08f, 0.04f, 1.0f), MaterialId::CarBrakeLightEmis, true);
                if (ri == 1) {
                    appendCylinder(out.bodyOpaque, Vec3(lx, ly, zRear + 0.022f), Vec3(lx, ly, zRear + 0.034f),
                                   0.018f, 0.018f, 12, Vec4(0.96f, 0.98f, 1.0f, 1.0f), MaterialId::CarReverseLight, true);
                }
            }
            // Quad classic GT alloy exhaust pipes
            for (float pairOff : {-0.06f, 0.06f}) {
                Vec3 exBase(side * 0.54f + pairOff, -0.155f, zRear - 0.14f);
                Vec3 exTip (side * 0.54f + pairOff, -0.150f, zRear + 0.035f);
                appendCylinder(out.bodyOpaque, exBase, exTip, 0.045f, 0.048f, 14, alloyCol, MaterialId::CarBrushedAlloy, false);
                appendCylinder(out.bodyOpaque, exBase + Vec3(0,0,0.02f), exTip - Vec3(0,0,0.004f),
                               0.037f, 0.039f, 12, carbonCol, MaterialId::CarMatteCarbon, true);
            }
        }

        // CHMSL under Kamm lip + clean GT rear diffuser + license plate
        appendBox(out.bodyOpaque, Vec3(0.0f, 0.44f, zRear - 0.01f), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                  Vec3(0.18f, 0.009f, 0.015f), Vec4(1.0f, 0.08f, 0.04f, 1.0f), MaterialId::CarBrakeLightEmis);
        appendBox(out.bodyOpaque, Vec3(0.0f, -0.135f, zRear - 0.05f), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                  Vec3(0.52f, 0.075f, 0.055f), carbonCol, MaterialId::CarMatteCarbon);
        for (float fx : {-0.32f, -0.11f, 0.11f, 0.32f}) {
            appendBox(out.bodyOpaque, Vec3(fx, -0.175f, zRear - 0.01f), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                      Vec3(0.010f, 0.068f, 0.075f), carbonCol, MaterialId::CarMatteCarbon);
        }
        appendBox(out.bodyOpaque, Vec3(0.0f, 0.12f, zRear + 0.004f), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                  Vec3(0.24f, 0.062f, 0.012f), carbonCol, MaterialId::CarMatteCarbon);
        appendQuad(out.bodyOpaque,
                   Vec3(-0.215f, 0.072f, zRear + 0.018f), Vec3( 0.215f, 0.072f, zRear + 0.018f),
                   Vec3( 0.215f, 0.168f, zRear + 0.018f), Vec3(-0.215f, 0.168f, zRear + 0.018f),
                   {0.0f, plateV1}, {1.0f, plateV1}, {1.0f, plateV0}, {0.0f, plateV0},
                   Vec4(1.0f, 1.0f, 1.0f, 0.0f), MaterialId::CarLicensePlate);

    } else if (archetype == CarArchetype::YellowHotHatch) {
        // Fulmine RS3: Upright hatchback tailgate, HIGH ROOF SPOILER, VERTICAL C-PILLAR LAMPS
        appendBox(out.bodyOpaque, Vec3(0.0f, 0.16f, zRear - 0.035f), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                  Vec3(0.78f, 0.23f, 0.045f), paintColor, MaterialId::CarPaintClearcoat);
        appendBox(out.bodyOpaque, Vec3(0.0f, -0.13f, zRear - 0.025f), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                  Vec3(0.76f, 0.105f, 0.048f), carbonCol, MaterialId::CarMatteCarbon);

        for (float side : {-1.0f, 1.0f}) {
            // Signature Vertical C-Pillar Tail Lamps flanking the steep rear hatchback glass!
            Vec3 vUp  = Vec3(-0.08f * side, 0.90f, -0.43f).normalized();
            Vec3 vFwd = Vec3( 0.04f * side, 0.43f,  0.90f).normalized();
            Vec3 vRgt = cross(vUp, vFwd).normalized();
            Vec3 lampCtr(side * 0.655f, 0.58f, zRear - 0.20f);

            appendBox(out.bodyOpaque, lampCtr, vRgt, vUp, vFwd,
                      Vec3(0.052f, 0.235f, 0.024f), carbonCol, MaterialId::CarMatteCarbon);
            appendBox(out.bodyOpaque, lampCtr + vFwd * 0.016f, vRgt, vUp, vFwd,
                      Vec3(0.022f, 0.215f, 0.012f), Vec4(0.95f, 0.06f, 0.04f, 1.0f), MaterialId::CarTaillightRunning);
            appendBox(out.bodyOpaque, lampCtr - vRgt * (side * 0.016f) + vFwd * 0.018f, vRgt, vUp, vFwd,
                      Vec3(0.024f, 0.175f, 0.013f), Vec4(1.0f, 0.08f, 0.04f, 1.0f), MaterialId::CarBrakeLightEmis);
            appendBox(out.bodyOpaque, lampCtr - vUp * 0.16f + vFwd * 0.019f, vRgt, vUp, vFwd,
                      Vec3(0.032f, 0.032f, 0.012f), Vec4(0.96f, 0.98f, 1.0f, 1.0f), MaterialId::CarReverseLight);

            // Wide rally oval exhaust cannons
            Vec3 exBase(side * 0.50f, -0.175f, zRear - 0.12f);
            Vec3 exTip (side * 0.50f, -0.170f, zRear + 0.035f);
            appendCylinder(out.bodyOpaque, exBase, exTip, 0.052f, 0.055f, 14, alloyCol, MaterialId::CarBrushedAlloy, false);
            appendCylinder(out.bodyOpaque, exBase + Vec3(0,0,0.02f), exTip - Vec3(0,0,0.004f),
                           0.042f, 0.044f, 12, carbonCol, MaterialId::CarMatteCarbon, true);
        }

        // High Rally Twin-Element Roof Spoiler above rear hatchback glass!
        Vec3 rwUp(0.0f, 0.96f, -0.28f);
        Vec3 rwBk(0.0f, 0.28f,  0.96f);
        appendBox(out.bodyOpaque, Vec3(0.0f, 0.965f, 1.62f), Vec3(1,0,0), rwUp, rwBk,
                  Vec3(0.66f, 0.016f, 0.135f), paintColor, MaterialId::CarPaintClearcoat);
        appendBox(out.bodyOpaque, Vec3(0.0f, 1.025f, 1.68f), Vec3(1,0,0), rwUp, rwBk,
                  Vec3(0.65f, 0.014f, 0.095f), carbonCol, MaterialId::CarMatteCarbon);
        for (float side : {-1.0f, 1.0f}) {
            appendBox(out.bodyOpaque, Vec3(side * 0.655f, 0.985f, 1.65f), Vec3(1,0,0), rwUp, rwBk,
                      Vec3(0.014f, 0.068f, 0.155f), paintColor, MaterialId::CarPaintClearcoat);
        }
        // Roof-spoiler CHMSL
        appendBox(out.bodyOpaque, Vec3(0.0f, 0.945f, 1.72f), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                  Vec3(0.20f, 0.009f, 0.014f), Vec4(1.0f, 0.08f, 0.04f, 1.0f), MaterialId::CarBrakeLightEmis);

        // Tailgate license plate
        appendBox(out.bodyOpaque, Vec3(0.0f, 0.17f, zRear + 0.008f), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                  Vec3(0.24f, 0.062f, 0.012f), carbonCol, MaterialId::CarMatteCarbon);
        appendQuad(out.bodyOpaque,
                   Vec3(-0.215f, 0.122f, zRear + 0.022f), Vec3( 0.215f, 0.122f, zRear + 0.022f),
                   Vec3( 0.215f, 0.218f, zRear + 0.022f), Vec3(-0.215f, 0.218f, zRear + 0.022f),
                   {0.0f, plateV1}, {1.0f, plateV1}, {1.0f, plateV0}, {0.0f, plateV0},
                   Vec4(1.0f, 1.0f, 1.0f, 0.0f), MaterialId::CarLicensePlate);

    } else {
        // Player Aurelia V6RS: Full-width horizon LED bar + outer C-blades + quad exhausts + pedestal GT wing
        appendBox(out.bodyOpaque, Vec3(0.0f, 0.19f, 2.22f), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                  Vec3(0.83f, 0.17f, 0.045f), paintColor, MaterialId::CarPaintClearcoat);
        appendBox(out.bodyOpaque, Vec3(0.0f, -0.03f, 2.21f), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                  Vec3(0.58f, 0.08f, 0.045f), paintColor, MaterialId::CarPaintClearcoat);
        appendBox(out.bodyOpaque, Vec3(0.0f, 0.26f, 2.252f), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                  Vec3(0.83f, 0.068f, 0.025f), carbonCol, MaterialId::CarMatteCarbon);
        appendBox(out.bodyOpaque, Vec3(0.0f, 0.278f, 2.275f), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                  Vec3(0.80f, 0.011f, 0.012f), Vec4(0.95f, 0.06f, 0.04f, 1.0f), MaterialId::CarTaillightRunning);

        for (float side : {-1.0f, 1.0f}) {
            appendBox(out.bodyOpaque, Vec3(side * 0.63f, 0.242f, 2.276f), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                      Vec3(0.17f, 0.013f, 0.014f), Vec4(0.95f, 0.06f, 0.04f, 1.0f), MaterialId::CarTaillightRunning);
            appendBox(out.bodyOpaque, Vec3(side * 0.61f, 0.262f, 2.280f), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                      Vec3(0.19f, 0.026f, 0.014f), Vec4(1.0f, 0.08f, 0.04f, 1.0f), MaterialId::CarBrakeLightEmis);
            appendBox(out.bodyOpaque, Vec3(side * 0.36f, 0.232f, 2.278f), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                      Vec3(0.075f, 0.014f, 0.012f), Vec4(0.96f, 0.98f, 1.0f, 1.0f), MaterialId::CarReverseLight);
        }

        appendBox(out.bodyOpaque, Vec3(0.0f, 0.755f, 0.52f), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                  Vec3(0.24f, 0.010f, 0.018f), Vec4(1.0f, 0.08f, 0.04f, 1.0f), MaterialId::CarBrakeLightEmis);

        appendBox(out.bodyOpaque, Vec3(0.0f, 0.085f, 2.262f), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                  Vec3(0.25f, 0.066f, 0.014f), carbonCol, MaterialId::CarMatteCarbon);
        appendQuad(out.bodyOpaque,
                   Vec3(-0.22f, 0.033f, 2.279f), Vec3( 0.22f, 0.033f, 2.279f),
                   Vec3( 0.22f, 0.137f, 2.279f), Vec3(-0.22f, 0.137f, 2.279f),
                   {0.0f, plateV1}, {1.0f, plateV1}, {1.0f, plateV0}, {0.0f, plateV0},
                   Vec4(1.0f, 1.0f, 1.0f, 0.0f), MaterialId::CarLicensePlate);

        appendBox(out.bodyOpaque, Vec3(0.0f, -0.13f, 2.20f), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                  Vec3(0.56f, 0.085f, 0.065f), carbonCol, MaterialId::CarMatteCarbon);
        for (float fx : {-0.38f, -0.14f, 0.14f, 0.38f}) {
            appendBox(out.bodyOpaque, Vec3(fx, -0.18f, 2.24f), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                      Vec3(0.011f, 0.075f, 0.085f), carbonCol, MaterialId::CarMatteCarbon);
        }
        for (float side : {-1.0f, 1.0f}) {
            for (float pairOff : {-0.065f, 0.065f}) {
                Vec3 exBase(side * 0.56f + pairOff, -0.165f, 2.12f);
                Vec3 exTip (side * 0.56f + pairOff, -0.160f, 2.295f);
                appendCylinder(out.bodyOpaque, exBase, exTip, 0.048f, 0.050f, 14, alloyCol, MaterialId::CarBrushedAlloy, false);
                appendCylinder(out.bodyOpaque, exBase + Vec3(0,0,0.02f), exTip - Vec3(0,0,0.005f),
                               0.039f, 0.041f, 12, Vec4(0.05f, 0.05f, 0.055f, 0.0f), MaterialId::CarMatteCarbon, true);
            }
            appendBox(out.bodyOpaque, Vec3(side * 0.44f, 0.445f, 2.06f),
                      Vec3(1,0,0), Vec3(0, 0.96f, -0.28f).normalized(), Vec3(0, 0.28f, 0.96f).normalized(),
                      Vec3(0.016f, 0.065f, 0.075f), carbonCol, MaterialId::CarMatteCarbon);
        }
        Vec3 wingUp(0.0f, 0.985f, -0.17f);
        Vec3 wingBack(0.0f, 0.17f, 0.985f);
        appendBox(out.bodyOpaque, Vec3(0.0f, 0.512f, 2.10f), Vec3(1,0,0), wingUp, wingBack,
                  Vec3(0.76f, 0.016f, 0.115f), paintColor, MaterialId::CarPaintClearcoat);
        for (float side : {-1.0f, 1.0f}) {
            appendBox(out.bodyOpaque, Vec3(side * 0.765f, 0.508f, 2.10f), Vec3(1,0,0), wingUp, wingBack,
                      Vec3(0.010f, 0.038f, 0.13f), carbonCol, MaterialId::CarMatteCarbon);
        }
    }

    // ========================================================================
    // 6. Detailed Interior Cabin (Readable through tinted windows!)
    // ========================================================================
    {
        float cabShiftZ = (archetype == CarArchetype::BlueMidEngine)   ? -0.26f :
                          (archetype == CarArchetype::GreenFastbackGT) ?  0.22f : 0.0f;
        float cabScaleY = (archetype == CarArchetype::BlueMidEngine)   ?  0.84f : 1.0f;
        out.steeringWheelPivot.z += cabShiftZ;
        out.steeringWheelPivot.y *= cabScaleY;

        appendBox(out.bodyOpaque, Vec3(0.0f, -0.24f, 0.05f + cabShiftZ), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                  Vec3(0.68f, 0.03f, 0.85f), cabinCol, MaterialId::CarInteriorTrim);
        appendBox(out.bodyOpaque, Vec3(0.0f, -0.09f, 0.02f + cabShiftZ), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                  Vec3(0.11f, 0.12f, 0.72f), cabinCol, MaterialId::CarInteriorTrim);
        for (float side : {-1.0f, 1.0f}) {
            appendBox(out.bodyOpaque, Vec3(side * 0.66f, 0.01f, 0.02f + cabShiftZ), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                      Vec3(0.04f, 0.22f, 0.70f), cabinCol, MaterialId::CarInteriorTrim);
        }

        appendBox(out.bodyOpaque, Vec3(0.0f, 0.16f * cabScaleY, -0.56f + cabShiftZ), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                  Vec3(0.64f, 0.12f * cabScaleY, 0.18f), cabinCol, MaterialId::CarInteriorTrim);
        appendBox(out.bodyOpaque, Vec3(-0.36f, 0.26f * cabScaleY, -0.50f + cabShiftZ), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                  Vec3(0.17f, 0.055f * cabScaleY, 0.10f), cabinCol, MaterialId::CarInteriorTrim);
        appendBox(out.bodyOpaque, Vec3(-0.36f, 0.24f * cabScaleY, -0.40f + cabShiftZ), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                  Vec3(0.12f, 0.038f * cabScaleY, 0.008f), Vec4(0.25f, 0.72f, 0.95f, 0.6f), MaterialId::EmissiveWarmLamp);

        Vec3 backUp  = Vec3(0.0f, 0.94f, 0.34f).normalized();
        Vec3 backFwd = Vec3(0.0f, -0.34f, 0.94f).normalized();
        for (float sx : {-0.35f, 0.35f}) {
            appendBox(out.bodyOpaque, Vec3(sx, -0.15f, 0.12f + cabShiftZ), Vec3(1,0,0), Vec3(0,1,0), Vec3(0,0,1),
                      Vec3(0.20f, 0.05f, 0.23f), seatCol, MaterialId::CarInteriorTrim);
            appendBox(out.bodyOpaque, Vec3(sx, 0.15f * cabScaleY, 0.36f + cabShiftZ), Vec3(1,0,0), backUp, backFwd,
                      Vec3(0.19f, 0.25f * cabScaleY, 0.052f), seatCol, MaterialId::CarInteriorTrim);
            appendBox(out.bodyOpaque, Vec3(sx, 0.45f * cabScaleY, 0.47f + cabShiftZ), Vec3(1,0,0), backUp, backFwd,
                      Vec3(0.105f, 0.085f * cabScaleY, 0.045f), seatCol, MaterialId::CarInteriorTrim);
        }

        appendCylinder(out.bodyOpaque, Vec3(-0.36f, 0.18f * cabScaleY, -0.50f + cabShiftZ), out.steeringWheelPivot,
                       0.036f, 0.030f, 8, cabinCol, MaterialId::CarInteriorTrim, true);
    }

    // Sport 3-Spoke Steering Wheel
    {
        Vec3 colAxis = out.steeringWheelAxis.normalized();
        Vec3 rAxis(1.0f, 0.0f, 0.0f);
        Vec3 uAxis = cross(colAxis, rAxis).normalized();
        const int ringSegs = 20;
        const float rimR = 0.162f;
        for (int i = 0; i < ringSegs; ++i) {
            float a0 = (static_cast<float>(i) / ringSegs) * kTwoPi;
            float a1 = (static_cast<float>(i + 1) / ringSegs) * kTwoPi;
            Vec3 p0 = rAxis * (std::cos(a0) * rimR) + uAxis * (std::sin(a0) * rimR);
            Vec3 p1 = rAxis * (std::cos(a1) * rimR) + uAxis * (std::sin(a1) * rimR);
            appendCylinder(out.steeringWheel, p0, p1, 0.016f, 0.016f, 6, cabinCol, MaterialId::CarInteriorTrim, false);
        }
        appendCylinder(out.steeringWheel, -colAxis * 0.02f, colAxis * 0.025f, 0.046f, 0.043f, 10, cabinCol, MaterialId::CarInteriorTrim, true);
        appendBox(out.steeringWheel, -rAxis * 0.088f, rAxis, uAxis, colAxis, Vec3(0.064f, 0.014f, 0.010f), alloyCol, MaterialId::CarBrushedAlloy);
        appendBox(out.steeringWheel,  rAxis * 0.088f, rAxis, uAxis, colAxis, Vec3(0.064f, 0.014f, 0.010f), alloyCol, MaterialId::CarBrushedAlloy);
        appendBox(out.steeringWheel, -uAxis * 0.088f, rAxis, uAxis, colAxis, Vec3(0.014f, 0.064f, 0.010f), alloyCol, MaterialId::CarBrushedAlloy);
        out.steeringWheel.computeTangents();
    }

    out.bodyOpaque.computeTangents();
    out.bodyOpaque.recomputeBounds();
    out.bodyGlass.computeTangents();
    out.bodyGlass.recomputeBounds();

    // ========================================================================
    // 7. Rotating Wheel Assembly (+X = outward face) with 4 Distinct Rim Designs!
    // ========================================================================
    {
        MeshData& wm = out.wheelRotating;
        const float R     = cfg.wheelRadiusM;
        const float halfW = cfg.wheelWidthM * 0.5f;
        const float rimR  = (archetype == CarArchetype::BlueMidEngine)  ? 0.244f :
                            (archetype == CarArchetype::YellowHotHatch) ? 0.226f : 0.238f;
        const int slices  = 32;

        struct TireRing { float x; float r; float grooveShade; };
        const TireRing rings[] = {
            {-halfW * 0.88f, rimR - 0.004f,          0.85f},
            {-halfW * 0.98f, lerpf(rimR, R, 0.42f),  0.95f},
            {-halfW * 0.96f, R - 0.016f,             1.00f},
            {-halfW * 0.78f, R,                      1.00f},
            {-halfW * 0.36f, R + 0.002f,             1.00f},
            {-halfW * 0.30f, R - 0.007f,             0.55f},
            {-halfW * 0.24f, R + 0.002f,             1.00f},
            {-halfW * 0.05f, R + 0.003f,             1.00f},
            { 0.00f,         R - 0.007f,             0.55f},
            { halfW * 0.05f, R + 0.003f,             1.00f},
            { halfW * 0.24f, R + 0.002f,             1.00f},
            { halfW * 0.30f, R - 0.007f,             0.55f},
            { halfW * 0.36f, R + 0.002f,             1.00f},
            { halfW * 0.78f, R,                      1.00f},
            { halfW * 0.96f, R - 0.016f,             1.00f},
            { halfW * 1.00f, lerpf(rimR, R, 0.55f),  1.04f},
            { halfW * 0.97f, lerpf(rimR, R, 0.30f),  0.95f},
            { halfW * 0.88f, rimR - 0.004f,          0.85f}
        };
        const int numRings = static_cast<int>(sizeof(rings) / sizeof(rings[0]));
        uint32_t tireBase = static_cast<uint32_t>(wm.vertices.size());

        for (int ir = 0; ir < numRings; ++ir) {
            for (int is = 0; is <= slices; ++is) {
                float ang = (static_cast<float>(is) / slices) * kTwoPi;
                float cy = std::cos(ang);
                float sz = std::sin(ang);
                Vec3 pos(rings[ir].x, cy * rings[ir].r, sz * rings[ir].r);

                int irPrev = std::max(0, ir - 1);
                int irNext = std::min(numRings - 1, ir + 1);
                Vec2 n2 = Vec2(-(rings[irNext].r - rings[irPrev].r), rings[irNext].x - rings[irPrev].x).normalized();
                if (ir == 0) n2 = Vec2(-1.0f, 0.0f);
                if (ir == numRings - 1) n2 = Vec2(1.0f, 0.0f);
                Vec3 nrm(n2.x, cy * n2.y, sz * n2.y);

                float sh = rings[ir].grooveShade;
                wm.vertices.push_back({
                    pos, nrm.normalized(), Vec4(0.0f, -sz, cy, 1.0f),
                    Vec2(static_cast<float>(is) / slices * 6.0f, static_cast<float>(ir) / (numRings - 1)),
                    Vec4(0.14f * sh, 0.14f * sh, 0.15f * sh, 0.0f),
                    static_cast<uint32_t>(MaterialId::CarTireRubber)
                });
                wm.bounds.expand(pos);
            }
        }
        const int stride = slices + 1;
        for (int ir = 0; ir < numRings - 1; ++ir) {
            for (int is = 0; is < slices; ++is) {
                uint32_t a0 = tireBase + static_cast<uint32_t>(ir * stride + is);
                uint32_t a1 = a0 + 1;
                uint32_t b0 = a0 + static_cast<uint32_t>(stride);
                uint32_t b1 = b0 + 1;
                wm.indices.push_back(a0); wm.indices.push_back(a1); wm.indices.push_back(b1);
                wm.indices.push_back(a0); wm.indices.push_back(b1); wm.indices.push_back(b0);
            }
        }

        const Vec4 spokeCol = (archetype == CarArchetype::BlueMidEngine)   ? Vec4(0.42f, 0.45f, 0.50f, 0.0f) :
                              (archetype == CarArchetype::GreenFastbackGT) ? Vec4(0.91f, 0.93f, 0.95f, 0.0f) :
                              (archetype == CarArchetype::YellowHotHatch)  ? darkRimCol : alloyCol;

        appendCylinder(wm, Vec3(-halfW * 0.82f, 0, 0), Vec3(halfW * 0.88f, 0, 0),
                       rimR - 0.012f, rimR - 0.008f, 24, Vec4(0.28f, 0.30f, 0.33f, 0.0f), MaterialId::CarBrushedAlloy, false);
        appendCylinder(wm, Vec3(halfW * 0.78f, 0, 0), Vec3(halfW * 0.91f, 0, 0),
                       rimR, rimR - 0.018f, 28, alloyCol, MaterialId::CarBrushedAlloy, false);
        appendCylinder(wm, Vec3(halfW * 0.32f, 0, 0), Vec3(halfW * 0.74f, 0, 0),
                       0.068f, 0.062f, 16, spokeCol, MaterialId::CarBrushedAlloy, true);
        appendCylinder(wm, Vec3(halfW * 0.74f, 0, 0), Vec3(halfW * 0.77f, 0, 0),
                       0.028f, 0.026f, 12, paintColor, MaterialId::CarPaintClearcoat, true);

        for (int b = 0; b < 5; ++b) {
            float bAng = (static_cast<float>(b) / 5.0f) * kTwoPi;
            appendCylinder(wm, Vec3(halfW * 0.70f, std::cos(bAng) * 0.044f, std::sin(bAng) * 0.044f),
                               Vec3(halfW * 0.78f, std::cos(bAng) * 0.044f, std::sin(bAng) * 0.044f),
                           0.0085f, 0.0085f, 6, alloyCol, MaterialId::CarBrushedAlloy, true);
        }

        if (archetype == CarArchetype::BlueMidEngine) {
            // 5 Forged Y-Spokes (stem from hub splits mid-radius into wide Y fork!)
            for (int y = 0; y < 5; ++y) {
                float a0 = (static_cast<float>(y) / 5.0f) * kTwoPi;
                Vec3 pHub(halfW * 0.66f, std::cos(a0) * 0.056f, std::sin(a0) * 0.056f);
                Vec3 pMid(halfW * 0.77f, std::cos(a0) * 0.128f, std::sin(a0) * 0.128f);
                Vec3 d0 = (pMid - pHub).normalized();
                Vec3 t0 = cross(Vec3(1,0,0), d0).normalized();
                appendBox(wm, (pHub + pMid) * 0.5f, cross(d0, t0).normalized(), d0, t0,
                          Vec3(0.012f, (pMid - pHub).length() * 0.54f, 0.016f), spokeCol, MaterialId::CarBrushedAlloy);
                for (float fork : {-0.30f, 0.30f}) {
                    float aRim = a0 + fork;
                    Vec3 pRim(halfW * 0.86f, std::cos(aRim) * (rimR - 0.014f), std::sin(aRim) * (rimR - 0.014f));
                    Vec3 df = (pRim - pMid).normalized();
                    Vec3 tf = cross(Vec3(1,0,0), df).normalized();
                    appendBox(wm, (pMid + pRim) * 0.5f, cross(df, tf).normalized(), df, tf,
                              Vec3(0.010f, (pRim - pMid).length() * 0.54f, 0.011f), spokeCol, MaterialId::CarBrushedAlloy);
                }
            }
        } else if (archetype == CarArchetype::GreenFastbackGT) {
            // 14 Classic Silver Multi-Spoke GT Turbine Rims!
            for (int sp = 0; sp < 14; ++sp) {
                float aHub = (static_cast<float>(sp) / 14.0f) * kTwoPi;
                float aRim = aHub + 0.08f; // Subtle directional turbine sweep
                Vec3 pHub(halfW * 0.69f, std::cos(aHub) * 0.058f, std::sin(aHub) * 0.058f);
                Vec3 pRim(halfW * 0.86f, std::cos(aRim) * (rimR - 0.014f), std::sin(aRim) * (rimR - 0.014f));
                Vec3 sd = (pRim - pHub).normalized();
                Vec3 st = cross(Vec3(1,0,0), sd).normalized();
                appendBox(wm, (pHub + pRim) * 0.5f, cross(sd, st).normalized(), sd, st,
                          Vec3(0.010f, (pRim - pHub).length() * 0.52f, 0.0095f), spokeCol, MaterialId::CarBrushedAlloy);
            }
        } else if (archetype == CarArchetype::YellowHotHatch) {
            // 6 Wide Motorsport Rally Tarmac Flat Spokes!
            for (int sp = 0; sp < 6; ++sp) {
                float a0 = (static_cast<float>(sp) / 6.0f) * kTwoPi;
                Vec3 pHub(halfW * 0.70f, std::cos(a0) * 0.058f, std::sin(a0) * 0.058f);
                Vec3 pRim(halfW * 0.86f, std::cos(a0) * (rimR - 0.014f), std::sin(a0) * (rimR - 0.014f));
                Vec3 sd = (pRim - pHub).normalized();
                Vec3 st = cross(Vec3(1,0,0), sd).normalized();
                appendBox(wm, (pHub + pRim) * 0.5f, cross(sd, st).normalized(), sd, st,
                          Vec3(0.012f, (pRim - pHub).length() * 0.52f, 0.024f), spokeCol, MaterialId::CarBrushedAlloy);
            }
        } else {
            // Player: 10 Split-5 Twin Spokes
            for (int pair = 0; pair < 5; ++pair) {
                float baseAng = (static_cast<float>(pair) / 5.0f) * kTwoPi;
                for (float split : {-0.13f, 0.13f}) {
                    float aHub = baseAng + split * 0.55f;
                    float aRim = baseAng + split * 1.15f;
                    Vec3 pHub(halfW * 0.68f, std::cos(aHub) * 0.056f, std::sin(aHub) * 0.056f);
                    Vec3 pRim(halfW * 0.85f, std::cos(aRim) * (rimR - 0.015f), std::sin(aRim) * (rimR - 0.015f));
                    Vec3 spkDir = (pRim - pHub).normalized();
                    Vec3 spkTan = cross(Vec3(1, 0, 0), spkDir).normalized();
                    Vec3 spkOut = cross(spkDir, spkTan).normalized();
                    appendBox(wm, (pHub + pRim) * 0.5f, spkOut, spkDir, spkTan,
                              Vec3(0.011f, (pRim - pHub).length() * 0.52f, 0.013f),
                              spokeCol, MaterialId::CarBrushedAlloy);
                }
            }
        }

        const float rotorR = 0.182f;
        appendCylinder(wm, Vec3(halfW * 0.18f, 0, 0), Vec3(halfW * 0.30f, 0, 0),
                       rotorR, rotorR, 24, Vec4(0.68f, 0.70f, 0.73f, 0.0f), MaterialId::CarBrakeRotor, true);
        appendCylinder(wm, Vec3(halfW * 0.15f, 0, 0), Vec3(halfW * 0.34f, 0, 0),
                       0.088f, 0.085f, 16, carbonCol, MaterialId::CarMatteCarbon, true);

        wm.computeTangents();
        wm.recomputeBounds();
    }

    // ========================================================================
    // 8. Non-Rotating Brake Caliper & Upright Assembly
    // ========================================================================
    {
        MeshData& cm = out.brakeCaliper;
        const float halfW = cfg.wheelWidthM * 0.5f;
        const Vec4 caliperCol = (archetype == CarArchetype::BlueMidEngine)   ? Vec4(0.10f, 0.58f, 0.92f, 0.0f) :
                                (archetype == CarArchetype::GreenFastbackGT) ? Vec4(0.76f, 0.68f, 0.48f, 0.0f) :
                                (archetype == CarArchetype::YellowHotHatch)  ? Vec4(0.86f, 0.12f, 0.10f, 0.0f) :
                                                                               Vec4(0.88f, 0.62f, 0.10f, 0.0f);

        for (int seg = -1; seg <= 1; ++seg) {
            float ang = (0.35f + seg * 0.24f);
            float cy = std::sin(ang) * 0.158f;
            float cz = std::cos(ang) * 0.158f;
            Vec3 rad(0.0f, std::sin(ang), std::cos(ang));
            Vec3 tan(0.0f, std::cos(ang), -std::sin(ang));
            appendBox(cm, Vec3(halfW * 0.25f, cy, cz), Vec3(1, 0, 0), rad, tan,
                      Vec3(0.044f, 0.036f, 0.040f), caliperCol, MaterialId::CarBrakeCaliper);
        }
        appendCylinder(cm, Vec3(-halfW * 0.35f, 0.0f, 0.0f), Vec3(halfW * 0.16f, 0.0f, 0.0f),
                       0.065f, 0.072f, 10, carbonCol, MaterialId::CarMatteCarbon, true);

        cm.computeTangents();
        cm.recomputeBounds();
    }

    return out;
}

} // namespace cv
