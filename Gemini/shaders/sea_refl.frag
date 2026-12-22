#version 460
#extension GL_GOOGLE_include_directive : require
#include "common.glsl"

layout(location = 0) in vec3  vWorldPos;
layout(location = 1) in float vWaterDepth;
layout(location = 0) out vec4 outHdrColor;

void main() {
    vec3 V = normalize(uCameraPosTime.xyz - vWorldPos);
    vec3 shallowCol = vec3(0.04, 0.30, 0.34);
    vec3 deepCol    = vec3(0.012, 0.055, 0.14);
    vec3 waterBody  = mix(shallowCol, deepCol, smoothstep(0.05, 0.65, vWaterDepth));
    float fresnel   = 0.02 + 0.98 * pow(1.0 - max(V.y, 0.001), 5.0);
    vec3 skyRefl    = evaluateProceduralSkyNoClouds(normalize(vec3(-V.x, abs(V.y) + 0.02, -V.z)));
    vec3 color      = mix(waterBody * (uSkyAmbient.rgb + uSunColor.rgb * 0.35), skyRefl, fresnel);
    outHdrColor     = vec4(applyAtmosphericPerspective(color, vWorldPos), 1.0);
}
