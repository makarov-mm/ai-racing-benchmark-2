#version 460
// Sky for reflections.
#extension GL_GOOGLE_include_directive : require
#include "lighting.glsl"

layout(location = 0) in vec3 inRay;
layout(location = 0) out vec4 outColor;

void main() {
    outColor = vec4(skyWithoutSun(normalize(inRay), 0.0), 4000.0);
}
