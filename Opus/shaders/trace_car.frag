#version 460
// Rays from lacquer, chrome and lamp covers of the visible cars.
#extension GL_GOOGLE_include_directive : require
#include "trace.glsl"

layout(location = 0) in vec3 inWorld;
layout(location = 1) in vec4 inNormal;
layout(location = 3) in vec4 inColor;

void main() {
    vec3 v = normalize(view.cameraPosition.xyz - inWorld), n = normalize(gl_FrontFacing ? inNormal.xyz : -inNormal.xyz);
    Mirror m = mirrorAt(inWorld, v, n);
    Look look = describe(int(inColor.a * 255.0 + 0.5), vec3(1.0), vec3(0.0));
    // Rubber, plastic and cloth have no sharp reflection: they cost no ray.
    if ((look.coat <= 0.0 && look.roughness >= 0.25) || hiddenBehindScene(m.depth, m.slope)) discard;
    store(traceMirror(m), n, m.depth, 1.0);
}
