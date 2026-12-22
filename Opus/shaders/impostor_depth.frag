#version 460
// Depth of distant trees.
#extension GL_GOOGLE_include_directive : require
#include "scene.glsl"

layout(location = 2) in vec3 inUv;
layout(location = 0) out vec4 outColor;

void main() {
    float a = texture(impostorMaps, inUv).a;
    a = saturate((a - 0.4) / max(fwidth(a), 1e-4) + 0.5);
    if (a < 0.02) discard;
    outColor = vec4(0.0, 0.0, 0.0, a);
}
