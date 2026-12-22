#version 460
// Rays from the outer side of the windows.
#extension GL_GOOGLE_include_directive : require
#include "trace.glsl"

layout(location = 0) in vec3 inWorld;
layout(location = 1) in vec4 inNormal;

void main() {
    vec3 v = normalize(view.cameraPosition.xyz - inWorld), n = normalize(inNormal.xyz);
    Mirror m = mirrorAt(inWorld, v, n);
    if (hiddenBehindScene(m.depth, m.slope)) discard;
    store(traceMirror(m), n, m.depth, 0.0);
}
