#version 460
// Distant trees: a camera-facing plane with one of eight pre-rendered views.
#extension GL_GOOGLE_include_directive : require
#include "scene.glsl"

layout(location = 0) in vec3 inPosition;
layout(location = 2) in vec2 inUv;
layout(location = 3) in vec4 inColor;  // a is the tree species
layout(location = 4) in vec4 inPlace;
layout(location = 5) in vec4 inTurn;

layout(location = 0) out vec3 outWorld;
layout(location = 1) out vec4 outNormal;
layout(location = 2) out vec3 outUv;
layout(location = 3) out vec4 outShade;
layout(location = 4) out vec4 outFacing;

out gl_PerVertex {
    invariant vec4 gl_Position;
    float gl_ClipDistance[1];
};

void main() {
    vec3 toCamera = view.cameraPosition.xyz - inPlace.xyz;
    if (push.params.y > 0.5) toCamera = frame.sunDirection.xyz;  // in the shadow map the plane faces the sun
    vec2 dir = normalize(toCamera.xz);
    vec3 right = vec3(dir.y, 0.0, -dir.x);
    vec3 world = inPlace.xyz + (right * inPosition.x + vec3(0.0, inPosition.y, 0.0)) * inPlace.w;
    // The direction to the camera in tree axes selects the view.
    vec2 local = vec2(inTurn.x * dir.x + inTurn.y * dir.y, -inTurn.y * dir.x + inTurn.x * dir.y);
    float index = mod(floor(atan(local.x, local.y) / (2.0 * PI) * 8.0 + 8.5), 8.0);
    outWorld = world;
    outNormal = vec4(vec3(dir.x, 0.0, dir.y), 1.0);
    outUv = vec3(inUv, inColor.a * 255.0 * 8.0 + index);
    outShade = vec4(1.0, inTurn.z, inTurn.w, 0.0);
    outFacing = vec4(right, 0.0);
    gl_Position = view.viewProj * vec4(world, 1.0);
    gl_ClipDistance[0] = dot(view.clipPlane.xyz, world) + view.clipPlane.w;
}
