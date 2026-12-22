// Shared scene resources: the layout matches the structures in src/gfx/shader_types.hpp.
#ifndef SCENE_GLSL
#define SCENE_GLSL

#extension GL_EXT_control_flow_attributes : enable

const float PI = 3.14159265358979;
const int CASCADES = 4;
const int MAX_LIGHTS = 40;
const int MAX_CARS = 4;
const int MAX_WATER_ZONES = 12;

struct Light {
    vec4 position;
    vec4 color;
    vec4 direction;
};
struct CarBlock {
    mat4 worldToCar;
    vec4 center;             // xyz, w is the sky visibility at the car
    vec4 footprint;          // half-width, nose, tail, height of the floor in car axes
    vec4 lamps;              // brightness of the brake, reverse and head lamps
    vec4 wheelContacts[4];   // w is the pressure
    vec4 probePositions[6];
};
struct Material {
    vec4 tint;
    vec4 surface;
    vec4 emissive;
};

layout(set = 0, binding = 0, std140) uniform ViewBlock {
    mat4 viewProj;
    mat4 inverseViewProj;
    vec4 cameraPosition;
    vec4 cameraForward;
    vec4 cameraRight;
    vec4 cameraUp;
    vec4 viewport;
    vec4 clipPlane;
} view;

layout(set = 0, binding = 1, std140) uniform FrameBlock {
    vec4 sunDirection;
    vec4 sunColor;
    vec4 fogColor;
    mat4 cascades[CASCADES];
    vec4 cascadeInfo[CASCADES];
    CarBlock cars[MAX_CARS];
    vec4 mirrorPlane;
    vec4 mirrorInfo;
    mat4 mirrorViewProj;
    vec4 roadInfo;                       // lap length, half-width of the road map, number of cars, number of lights
    vec4 waterInfo;                      // zone length and width, number of zones, 1 when reflections are ray traced
    vec4 waterZones[MAX_WATER_ZONES];    // x is the start of the zone
    vec4 effects;
    Light lights[MAX_LIGHTS];
} frame;

layout(set = 0, binding = 2, std430) readonly buffer MaterialBlock { Material materials[]; };
layout(set = 0, binding = 3, std430) readonly buffer SkyBlock {
    vec4 skyHarmonics[9];
    vec4 exposure;  // x is the current exposure, y the sun visibility for flares
};
layout(set = 0, binding = 4) uniform sampler2DArray albedoMaps;   // rgb is the colour, a the roughness
layout(set = 0, binding = 5) uniform sampler2DArray normalMaps;   // xy is the normal, z the height, w the occlusion
layout(set = 0, binding = 6) uniform sampler2DArrayShadow shadowMaps;
layout(set = 0, binding = 7) uniform samplerCube skyMap;          // a is the cloud transmittance in level zero
layout(set = 0, binding = 8) uniform samplerCube probeMaps[MAX_CARS];  // one per car, a is the distance from the capture centre
layout(set = 0, binding = 9) uniform sampler2D ambientMap;
layout(set = 0, binding = 10) uniform sampler2D trackMap;         // marks in screen space: rubber, wet tyre prints, churned water
layout(set = 0, binding = 11) uniform sampler2D mirrorMap;
layout(set = 0, binding = 12) uniform sampler2D roadMap;          // dampness, rubber, dust, paint wear
layout(set = 0, binding = 13) uniform sampler2D signMap;
layout(set = 0, binding = 14) uniform sampler2D noiseMap;
layout(set = 0, binding = 15) uniform sampler2D brdfMap;
layout(set = 0, binding = 16) uniform sampler2DArray foliageMaps;
layout(set = 0, binding = 17) uniform sampler2DArray foliageNormals;
layout(set = 0, binding = 18) uniform sampler2D depthMap;
layout(set = 0, binding = 19) uniform sampler2DArray impostorMaps;
layout(set = 0, binding = 20) uniform sampler2DArray impostorNormals;
layout(set = 0, binding = 21) uniform sampler2D profileMap;       // three rows: road, left and right verge
layout(set = 0, binding = 22) uniform sampler2D heightMap;        // terrain height around the track, 4096 m
layout(set = 0, binding = 23) uniform sampler2DArray waterMap;    // depth in m and dampness, one layer per wet zone
layout(set = 0, binding = 24) uniform sampler2D rippleMap;        // slope of the disturbed water in screen space
layout(set = 0, binding = 25) uniform sampler2D tracedMap;        // ray-traced radiance, a is the distance to the hit
layout(set = 0, binding = 26) uniform sampler2D tracedGuide;      // normal, view depth and object of every traced point

bool rayTraced() { return frame.waterInfo.w > 0.5; }

// Layers of the material array.
const float LAYER_ASPHALT = 0.0, LAYER_CONCRETE = 1.0, LAYER_ROCK = 2.0, LAYER_GRAVEL = 3.0, LAYER_GRASS = 4.0, LAYER_SOIL = 5.0, LAYER_METAL = 6.0,
            LAYER_PLASTER = 7.0, LAYER_BARK = 8.0, LAYER_ROOF = 9.0, LAYER_MASONRY = 10.0, LAYER_SAND = 11.0, LAYER_WATER = 12.0, LAYER_CRACKS = 13.0;

layout(push_constant) uniform PushBlock {
    mat4 model;
    vec4 params;
    vec4 params2;
} push;

// Screen derivatives choose the mip level in raster passes. Behind a reflected ray there are none: the level follows from the width of the ray.
// tile is the size of one texture repeat in metres.
#ifdef TRACED
float rayWidth = 0.0;  // m at the shaded point
#define PICK(map, uv, tile) textureLod(map, uv, log2(max(rayWidth * float(textureSize(map, 0).x) / (tile), 1.0)))
#else
#define PICK(map, uv, tile) texture(map, uv)
#endif

float saturate(float v) { return clamp(v, 0.0, 1.0); }
vec3 saturate(vec3 v) { return clamp(v, 0.0, 1.0); }
float sq(float v) { return v * v; }

float hash12(vec2 p) {
    vec3 q = fract(vec3(p.xyx) * 0.1031);
    q += dot(q, q.yzx + 33.33);
    return fract((q.x + q.y) * q.z);
}
vec2 hash22(vec2 p) {
    vec3 q = fract(vec3(p.xyx) * vec3(0.1031, 0.1030, 0.0973));
    q += dot(q, q.yzx + 33.33);
    return fract((q.xx + q.yz) * q.zy);
}

#endif
