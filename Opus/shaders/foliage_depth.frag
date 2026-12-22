#version 460
// Foliage depth: alpha becomes coverage, antialiasing works at any distance.
#extension GL_GOOGLE_include_directive : require
#include "scene.glsl"

layout(location = 2) in vec3 inUv;
layout(location = 0) out vec4 outColor;

void main() {
    float a = texture(foliageMaps, inUv, -0.5).a;
    a = saturate((a - 0.45) / max(fwidth(a), 1e-4) + 0.5);
    if (a < 0.02) discard;
    outColor = vec4(0.0, 0.0, 0.0, a);
}
