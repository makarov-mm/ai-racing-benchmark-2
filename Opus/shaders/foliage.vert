#version 460
// Vegetation: instances rotated around the vertical and moved by the wind.
#extension GL_GOOGLE_include_directive : require
#include "scene.glsl"

layout(location = 0) in vec3 inPosition;
layout(location = 1) in vec4 inNormal;
layout(location = 2) in vec2 inUv;
layout(location = 3) in vec4 inColor;  // crown shading, flexibility, leaf flutter, atlas layer
layout(location = 4) in vec4 inPlace;
layout(location = 5) in vec4 inTurn;

layout(location = 0) out vec3 outWorld;
layout(location = 1) out vec4 outNormal;
layout(location = 2) out vec3 outUv;
layout(location = 3) out vec4 outShade;  // shading, tint, sky, fade amount

out gl_PerVertex {
    invariant vec4 gl_Position;
    float gl_ClipDistance[1];
};

void main() {
    vec3 p = inPosition * inPlace.w;
    mat2 turn = mat2(inTurn.x, inTurn.y, -inTurn.y, inTurn.x);
    p.xz = turn * p.xz;
    vec3 n = inNormal.xyz;
    n.xz = turn * n.xz;
    vec3 world = inPlace.xyz + p;

    // Gusts run along the slope, branches sway with their own phase.
    float time = frame.sunColor.w;
    float gust = 0.55 + 0.45 * sin(dot(inPlace.xz, vec2(0.021, 0.034)) - time * 0.9);
    float phase = dot(inPlace.xz, vec2(1.7, 2.3));
    vec2 sway = vec2(sin(time * 1.3 + phase), cos(time * 1.1 + phase * 1.3)) * 0.5 + vec2(0.55, 0.25);
    world.xz += sway * gust * inColor.g * inColor.g * 0.42;
    world.y += sin(time * 5.3 + dot(world, vec3(3.1, 2.7, 3.7))) * inColor.b * 0.035 * gust;

    // Low grass sinks smoothly into the ground at the draw distance.
    float fade = 0.0;
    if (push.params.x > 0.0) {
        fade = smoothstep(push.params.x * 0.7, push.params.x, distance(inPlace.xyz, view.cameraPosition.xyz));
        world.y -= fade * p.y;
    }
    outWorld = world;
    outNormal = vec4(n, inNormal.w);
    outUv = vec3(inUv, inColor.a * 255.0);
    outShade = vec4(inColor.r, inTurn.z, inTurn.w, fade);
    gl_Position = view.viewProj * vec4(world, 1.0);
    gl_ClipDistance[0] = dot(view.clipPlane.xyz, world) + view.clipPlane.w;
}
