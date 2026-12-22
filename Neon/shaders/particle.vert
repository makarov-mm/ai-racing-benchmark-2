#version 450

layout(location = 0) in vec3 inPos;
layout(location = 1) in vec2 inUV;
layout(location = 2) in vec4 inColor;
layout(location = 3) in float inEmissive;

layout(set = 0, binding = 0) uniform SceneUBO {
    mat4 viewProj;
    mat4 invViewProj;
    mat4 view;
    mat4 lightSpace[3];
    mat4 planarViewProj;
    vec4 cascadeSplits;
    vec4 cameraPosTime;
    vec4 sunDirIntensity;
    vec4 sunColorFogDist;
    vec4 skyZenithColor;
    vec4 skyHorizonColor;
    vec4 headlightPos[2];
    vec4 headlightDir[2];
    vec4 carLightFlags;
    vec4 galleryLightsPos[16];
    vec4 galleryLightsCol[16];
    vec4 clipPlane;
    vec4 sunScreenUv;
} ubo;

layout(location = 0) out vec2 outUV;
layout(location = 1) out vec4 outColor;
layout(location = 2) out float outEmissive;
layout(location = 3) out float outViewDepth;

void main() {
    outUV = inUV;
    outColor = inColor;
    outEmissive = inEmissive;
    vec4 vp = ubo.view * vec4(inPos, 1.0);
    outViewDepth = -vp.z;
    gl_Position = ubo.viewProj * vec4(inPos, 1.0);
}
