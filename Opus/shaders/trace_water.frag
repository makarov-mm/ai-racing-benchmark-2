#version 460
// Rays from standing water. Depth, ripples and the wakes of tyres shape the surface exactly as in the main pass.
#extension GL_GOOGLE_include_directive : require
#include "trace.glsl"

layout(location = 0) in vec3 inWorld;
layout(location = 1) in vec4 inNormal;
layout(location = 2) in vec2 inUv;
layout(location = 3) in vec4 inColor;

void main() {
    vec2 meters = inUv, along = dFdx(meters), across = dFdy(meters);
    vec3 v = normalize(view.cameraPosition.xyz - inWorld), plane = normalize(inNormal.xyz);
    mat3 axes = tangentFrame(plane, inWorld, meters);
    Water water = waterAt(meters, along, across);
    rayWidth = min(length(along), length(across));

    Layer tar = asphalt(meters, PICK(noiseMap, rotation(0.7) * meters / 11.3, 11.3).r);
    float cover = waterCover(water, tar.height);
    vec2 bent = tar.slope * (1.0 - 0.45 * cover), wake = textureLod(rippleMap, gl_FragCoord.xy * view.viewport.zw, 0.0).rg;
    vec3 n = waterNormal(plane, normalize(axes * vec3(bent, sqrt(max(1.0 - dot(bent, bent), 0.1)))), inWorld.xz, water, wake, length(inWorld - view.cameraPosition.xyz));
    Mirror m = mirrorAt(inWorld, v, n);
    m.face = plane;
    float roadHalfWidth = textureLod(profileMap, vec2(meters.y / frame.roadInfo.x, 0.5 / 3.0), 0.0).x;
    if (inColor.a > 0.5 || cover < 0.01 || abs(meters.x) > roadHalfWidth + 0.1 || hiddenBehindScene(m.depth, m.slope)) discard;
    store(traceMirror(m), n, m.depth, 0.0);
}
