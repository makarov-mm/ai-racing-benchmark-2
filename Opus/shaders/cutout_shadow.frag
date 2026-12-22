#version 460
// Shadow of cut-out meshes and signs.
#extension GL_GOOGLE_include_directive : require
#include "scene.glsl"

layout(location = 2) in vec2 inUv;

void main() {
    if (texture(signMap, inUv).a < 0.5) discard;
}
