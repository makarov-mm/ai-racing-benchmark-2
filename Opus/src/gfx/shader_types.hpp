// Structures shared by C++ and GLSL (shaders/scene.glsl). Only vec4 and mat4, so the std140 layout matches without surprises.
#pragma once

#include "core/math.hpp"

namespace kromka::gfx {

struct ViewData {
    Mat4 viewProj;
    Mat4 inverseViewProj;
    Vec4 cameraPosition;  // w is the near plane
    Vec4 cameraForward;   // w is the tangent of half the vertical angle
    Vec4 cameraRight;     // w is the aspect ratio
    Vec4 cameraUp;        // w is 1 in reflection passes
    Vec4 viewport;        // width, height and their inverses
    Vec4 clipPlane;       // clipping behind the mirror plane, w is the offset
};

inline constexpr std::size_t kCascadeCount = 4;
inline constexpr std::size_t kMaxLights = 40;
inline constexpr std::size_t kMaxCars = 4;
inline constexpr std::size_t kMaxWaterZones = 12;

struct LightData {
    Vec4 position;   // w is the radius of influence
    Vec4 color;      // rgb is the luminous intensity, w the inner cone cosine
    Vec4 direction;  // w is the outer cosine, -2 for an omnidirectional light
};

// Everything about one car that shaders of other objects need.
struct CarData {
    Mat4 worldToCar;
    Vec4 center;                         // body centre (xyz), w is the sky visibility at the car
    Vec4 footprint;                      // contact shadow: half-width, nose, tail, height of the floor in car axes
    Vec4 lamps;                          // brightness of the brake, reverse and head lamps
    std::array<Vec4, 4> wheelContacts;   // contact point of every wheel, w is the pressure 0..1
    std::array<Vec4, 6> probePositions;  // where each face of the car's cube map was captured
};

struct FrameData {
    Vec4 sunDirection;  // towards the sun, w is the angular radius
    Vec4 sunColor;      // w is time, s
    Vec4 fogColor;      // w is the density
    std::array<Mat4, kCascadeCount> cascades;
    std::array<Vec4, kCascadeCount> cascadeInfo;  // far bound, texel size, normal offset, depth range
    std::array<CarData, kMaxCars> cars;
    Vec4 mirrorPlane;   // plane of the nearest pools, w is the offset
    Vec4 mirrorInfo;    // their centre (xyz), w is the reflection weight
    Mat4 mirrorViewProj;
    Vec4 roadInfo;      // lap length, half-width of the road map, number of cars, number of lights
    Vec4 waterInfo;     // length and width of a wet zone, number of zones, 1 when reflections are ray traced
    std::array<Vec4, kMaxWaterZones> waterZones;  // x is the distance of the zone from the start line
    Vec4 effects;       // occlusion, marks, flares, step of the start lights, negative after GO
    std::array<LightData, kMaxLights> lights;
};
static_assert(sizeof(FrameData) <= 16384);  // guaranteed size of a uniform block

// Shared push constants of the scene.
struct ObjectPush {
    Mat4 model;
    Vec4 params;   // the meaning depends on the pipeline
    Vec4 params2;
};

// Particle for the shader: position and radius, colour, velocity and kind, rotation with a seed.
struct ParticleInstance {
    Vec4 position, color, motion, shape;
};

// Interface element; the shape kinds are listed in shaders/hud.frag.
struct HudItem {
    Vec4 rect, params, color, extra;
};

}  // namespace kromka::gfx
