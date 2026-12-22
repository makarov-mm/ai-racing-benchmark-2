#version 460
// Depth of cut-out meshes and signs: alpha becomes coverage, the edge is one pixel wide.
#extension GL_GOOGLE_include_directive : require
#include "scene.glsl"

layout(location = 2) in vec2 inUv;
layout(location = 0) out vec4 outColor;

void main() {
    float a = texture(signMap, inUv).a;
    a = saturate((a - 0.5) / max(fwidth(a), 1e-4) + 0.5);
    if (a < 0.02) discard;
    outColor = vec4(0.0, 0.0, 0.0, a);
}
