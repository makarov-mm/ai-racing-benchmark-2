#version 460
// Shared vertex shader of static meshes: road, terrain, buildings, cars.
#extension GL_GOOGLE_include_directive : require
#include "scene.glsl"

layout(location = 0) in vec3 inPosition;
layout(location = 1) in vec4 inNormal;
layout(location = 2) in vec2 inUv;
layout(location = 3) in vec4 inColor;

layout(location = 0) out vec3 outWorld;
layout(location = 1) out vec4 outNormal;  // w is the vertex shading
layout(location = 2) out vec2 outUv;
layout(location = 3) out vec4 outColor;
layout(location = 4) out vec3 outLocal;   // model coordinates: lacquer flakes, seams

out gl_PerVertex {
    invariant vec4 gl_Position;
    float gl_ClipDistance[1];
};

void main() {
    vec4 world = push.model * vec4(inPosition, 1.0);
    outWorld = world.xyz;
    outNormal = vec4(normalize(mat3(push.model) * inNormal.xyz), inNormal.w);
    outUv = inUv;
    outColor = inColor;
    outLocal = inPosition;
    gl_Position = view.viewProj * world;
    gl_ClipDistance[0] = dot(view.clipPlane.xyz, world.xyz) + view.clipPlane.w;
}
