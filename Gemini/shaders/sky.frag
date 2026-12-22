#version 460
#extension GL_GOOGLE_include_directive : require
#include "common.glsl"

layout(location = 0) in vec3 vRayDir;
layout(location = 0) out vec4 outHdrColor;
layout(location = 1) out vec4 outReflGuide;

void main() {
    vec3 sky = evaluateFullProceduralSky(normalize(vRayDir));
    outHdrColor  = vec4(sky, 1.0);
    outReflGuide = vec4(0.0);
}
