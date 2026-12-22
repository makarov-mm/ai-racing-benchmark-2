#version 460
// Foliage shadow: alpha discard.
#extension GL_GOOGLE_include_directive : require
#include "scene.glsl"

layout(location = 2) in vec3 inUv;

void main() {
    if (texture(foliageMaps, inUv).a < 0.45) discard;
}
