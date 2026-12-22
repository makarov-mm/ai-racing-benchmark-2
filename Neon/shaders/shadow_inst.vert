#version 450

layout(location = 0) in vec3 inPos;
layout(location = 1) in vec3 inNormal;
layout(location = 2) in vec4 inTangent;
layout(location = 3) in vec2 inUV;
layout(location = 4) in vec4 inColor;

// Instanced model matrix + tint (binding 1)
layout(location = 5) in vec4 instCol0;
layout(location = 6) in vec4 instCol1;
layout(location = 7) in vec4 instCol2;
layout(location = 8) in vec4 instCol3;
layout(location = 9) in vec4 instTint;

layout(push_constant) uniform ShadowPC {
    mat4 lightVP;
    mat4 model;
} pc;

layout(location = 0) out vec2 outUV;

void main() {
    mat4 instM = mat4(instCol0, instCol1, instCol2, instCol3);
    outUV = inUV;
    gl_Position = pc.lightVP * instM * vec4(inPos, 1.0);
}
