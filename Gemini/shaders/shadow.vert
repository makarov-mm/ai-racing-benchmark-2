#version 460
#extension GL_GOOGLE_include_directive : require
#include "common.glsl"

layout(location = 0) in vec3 inPos;

layout(push_constant) uniform ScenePush {
    mat4 model;
    vec4 params; // y = shadowCascadeIdx
} pc;

void main() {
    int cascadeIdx = clamp(int(pc.params.y + 0.5), 0, 2);
    vec4 worldPos = pc.model * vec4(inPos, 1.0);
    gl_Position = uShadowViewProj[cascadeIdx] * worldPos;
}
