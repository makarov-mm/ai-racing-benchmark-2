#version 460
// Shadow of distant trees.
#extension GL_GOOGLE_include_directive : require
#include "scene.glsl"

layout(location = 2) in vec3 inUv;

void main() {
    if (texture(impostorMaps, inUv).a < 0.4) discard;
}
