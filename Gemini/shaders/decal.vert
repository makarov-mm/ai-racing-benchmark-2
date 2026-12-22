#version 460
#extension GL_GOOGLE_include_directive : require
#include "common.glsl"

layout(location = 0) in vec3  inPos;
layout(location = 1) in vec3  inNormal;
layout(location = 2) in vec2  inUV;
layout(location = 3) in float inAlpha;
layout(location = 4) in float inShade;

layout(location = 0) out vec3  vWorldPos;
layout(location = 1) out vec3  vNormal;
layout(location = 2) out vec2  vUV;
layout(location = 3) out float vAlpha;
layout(location = 4) out float vShade;
layout(location = 5) out float vViewDepth;

void main() {
    vWorldPos  = inPos;
    vNormal    = normalize(inNormal);
    vUV        = inUV;
    vAlpha     = inAlpha;
    vShade     = inShade;
    vec4 vPos  = uView * vec4(inPos, 1.0);
    vViewDepth = -vPos.z;
    gl_Position = uViewProj * vec4(inPos, 1.0);
}
