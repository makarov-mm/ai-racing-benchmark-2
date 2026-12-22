#version 450
#extension GL_GOOGLE_include_directive : require
#define HR_FRAGMENT
#include "common.glsl"
// Procedural sky dome: gradient, haze, sun disc with glow, two cloud layers (see skyWithClouds).
layout(location = 0) in vec2 vNdc;
layout(location = 0) out vec4 outColor;

void main() {
    vec3 d = normalize(V.rayZ.xyz + vNdc.x * V.rayX.xyz + vNdc.y * V.rayY.xyz);
    // the reflection probes get only the soft glow: the car materials add their own analytic sun highlight
    float disc = (V.camPos.w < 0.5 || V.camPos.w > 1.5) ? 1.0 : 0.0;
    outColor = vec4(skyWithClouds(d, disc), 1.0);
}
