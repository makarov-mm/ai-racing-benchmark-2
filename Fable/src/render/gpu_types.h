// CPU-side mirrors of GPU data layouts (uniform blocks, dynamic vertex formats).
#pragma once
#include <cstdint>

#include "../core/math.h"

namespace hr {

struct LightGpu {
    Vec4 posRadius, color, dirCone;
};

struct FrameUbo {   // must match FrameUBO in shaders/common.glsl (std140, vec4 / mat4 only)
    Mat4 shadowVP[4];
    Vec4 cascadeFar, cascadeTexel, shadowInfo;
    Vec4 sunDir, sunColor, ambSky, ambGround, fogColor, fogParams, timeInfo;
    Vec4 carPos[4], carFwd[4], carUp[4], carRight[4], carLights[4], carPaint[4];
    Vec4 wetPlane, wetCenter, screenInfo, lightCount;
    LightGpu lights[8];
    Vec4 misc, terrainInfo, sunScreen, waterInfo, rtInfo;
    Mat4 mainViewProj;
};
struct RtEntryGpu {         // must match RtEntry in shaders/rt.glsl
    uint32_t indexBase[4];
    uint32_t vertexBase, kind, car, pad;
};

struct ViewUbo {    // must match ViewUBO
    Mat4 viewProj;
    Vec4 camPos, clipPlane, rayX, rayY, rayZ, viewInfo;
};

struct ScenePush {  // push constants of the scene pipelines
    Mat4 model;
    Vec4 params;
};

struct PostPush {
    Vec4 p0, p1, p2, p3, p4;
};

struct SkidVertex {             // 36 bytes
    float x, y, z, alpha;
    float u, v, seq, pad;
    int8_t nx, ny, nz, nw;
};
static_assert(sizeof(SkidVertex) == 36, "SkidVertex layout");

struct ParticleInstance {       // 40 bytes
    float x, y, z, size;
    float ax, ay, az, rot;
    uint8_t r, g, b, a;
    uint8_t kind, soft, hdr, pad;
};
static_assert(sizeof(ParticleInstance) == 40, "ParticleInstance layout");

struct HudVertex {              // 24 bytes
    float x, y, u, v;
    uint8_t r, g, b, a;
    uint8_t mode, weight, outline, pad;
};
static_assert(sizeof(HudVertex) == 24, "HudVertex layout");

}  // namespace hr
