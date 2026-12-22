// Standing water on the road. The depth comes from the field that also drives tyre grip, computer drivers and spray.
#ifndef WATER_GLSL
#define WATER_GLSL

#include "scene.glsl"

struct Water {
    float depth;  // m
    float damp;   // 0 is dry asphalt, 1 is saturated
};

// meters holds the lateral offset and the distance from the start line; dx and dy are its screen derivatives.
Water waterAt(vec2 meters, vec2 dx, vec2 dy) {
    int count = int(frame.waterInfo.z);
    vec2 scale = 1.0 / frame.waterInfo.xy;
    for (int i = 0; i < count; ++i) {
        float along = meters.y - frame.waterZones[i].x;
        if (along <= 0.0 || along >= frame.waterInfo.x) continue;
        vec2 w = textureGrad(waterMap, vec3(along * scale.x, meters.x * scale.y + 0.5, float(i)), dx.yx * scale, dy.yx * scale).rg;
        return Water(w.x, w.y);
    }
    return Water(0.0, 0.0);
}

// Share of the asphalt relief that lies under water: the pits fill first, then the grains disappear one by one.
// relief is the height of the material, 0 at the bottom of the pits and 1 on top of the largest grains.
float waterCover(Water water, float relief) {
    float level = water.depth * 1000.0 + 0.35 * smoothstep(0.75, 1.0, water.damp);  // mm
    return smoothstep(0.0, 0.8, level - relief * 1.7 + 0.25) * smoothstep(0.55, 0.9, water.damp);
}

// Surface of the water: a plane with faint wind ripples and the waves left by tyres; in thin places the relief shows through.
vec3 waterNormal(vec3 plane, vec3 relief, vec2 position, Water water, vec2 wake, float distanceToEye) {
    float calm = smoothstep(0.0004, 0.0040, water.depth);
    float time = frame.sunColor.w, detail = smoothstep(45.0, 12.0, distanceToEye);
    vec2 a = texture(normalMaps, vec3(position / 0.83 + time * vec2(0.031, 0.022), LAYER_WATER)).xy * 2.0 - 1.0;
    vec2 b = texture(normalMaps, vec3(position.yx / 1.37 - time * vec2(0.024, 0.035), LAYER_WATER)).xy * 2.0 - 1.0;
    vec2 slope = (a + b) * 0.0065 * detail * smoothstep(0.001, 0.006, water.depth) + wake * smoothstep(0.0002, 0.0015, water.depth);
    return normalize(mix(relief, plane, 0.90 + 0.10 * calm) + vec3(slope.x, 0.0, slope.y));
}

#endif
