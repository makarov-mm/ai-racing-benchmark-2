#version 450

layout(location = 0) in vec3 inPos;
layout(location = 1) in vec3 inNormal;
layout(location = 2) in vec2 inUV;
layout(location = 3) in float inIntensity;
layout(location = 4) in float inSurfaceKind;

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

layout(location = 0) out vec3 outWorldPos;
layout(location = 1) out vec3 outNormal;
layout(location = 2) out vec2 outUV;
layout(location = 3) out float outIntensity;
layout(location = 4) out float outSurfaceKind;
layout(location = 5) out float outViewDepth;

void main() {
    outWorldPos = inPos;
    outNormal = normalize(inNormal);
    outUV = inUV;
    outIntensity = inIntensity;
    outSurfaceKind = inSurfaceKind;

    vec4 viewP = ubo.view * vec4(inPos, 1.0);
    outViewDepth = -viewP.z;

    if (dot(ubo.clipPlane.xyz, ubo.clipPlane.xyz) > 0.001) {
        gl_ClipDistance[0] = dot(vec4(inPos, 1.0), ubo.clipPlane);
    } else {
        gl_ClipDistance[0] = 1.0;
    }

    gl_Position = ubo.viewProj * vec4(inPos, 1.0);
    // Tiny Reverse-Z depth nudge toward camera (+Z in Reverse-Z!) prevents any z-fighting on slopes!
    gl_Position.z += 0.00004 * gl_Position.w;
}
