#version 450

layout(location = 0) in vec3 inPos;
layout(location = 1) in vec3 inNormal;
layout(location = 2) in vec4 inTangent;
layout(location = 3) in vec2 inUV;
layout(location = 4) in vec4 inColor;

layout(push_constant) uniform ShadowPC {
    mat4 lightVP;
    mat4 model;
} pc;

layout(location = 0) out vec2 outUV;

void main() {
    outUV = inUV;
    gl_Position = pc.lightVP * pc.model * vec4(inPos, 1.0);
}
