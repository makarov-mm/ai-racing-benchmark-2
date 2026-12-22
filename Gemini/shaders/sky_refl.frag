#version 460
#extension GL_GOOGLE_include_directive : require
#include "common.glsl"

layout(location = 0) in vec3 vRayDir;
layout(location = 0) out vec4 outHdrColor;

void main() {
    outHdrColor = vec4(evaluateFullProceduralSky(normalize(vRayDir)), 1.0);
}
