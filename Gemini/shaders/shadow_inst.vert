#version 460
#extension GL_GOOGLE_include_directive : require
#include "common.glsl"

layout(location = 0) in vec3 inPos;
layout(location = 6) in vec4 inInstCol0;
layout(location = 7) in vec4 inInstCol1;
layout(location = 8) in vec4 inInstCol2;
layout(location = 9) in vec4 inInstCol3;

layout(push_constant) uniform ScenePush {
    mat4 model;
    vec4 params; // y = shadowCascadeIdx
} pc;

void main() {
    mat4 worldMat = mat4(inInstCol0, inInstCol1, inInstCol2, inInstCol3);
    int cascadeIdx = clamp(int(pc.params.y + 0.5), 0, 2);
    vec4 worldPos = worldMat * vec4(inPos, 1.0);
    gl_Position = uShadowViewProj[cascadeIdx] * worldPos;
}
