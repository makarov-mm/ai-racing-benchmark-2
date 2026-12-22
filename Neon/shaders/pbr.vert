#version 450

layout(location = 0) in vec3 inPos;
layout(location = 1) in vec3 inNormal;
layout(location = 2) in vec4 inTangent;
layout(location = 3) in vec2 inUV;
layout(location = 4) in vec4 inColor;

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

layout(push_constant) uniform ObjectPC {
    mat4 model;
    vec4 baseColor;
    vec4 matParams;
    vec4 emissive;
} pc;

layout(location = 0) out vec3 outWorldPos;
layout(location = 1) out vec3 outNormal;
layout(location = 2) out vec4 outTangent;
layout(location = 3) out vec2 outUV;
layout(location = 4) out vec4 outColor;
layout(location = 5) out float outViewDepth;

void main() {
    vec4 wp = pc.model * vec4(inPos, 1.0);
    outWorldPos = wp.xyz;

    mat3 nMat = transpose(inverse(mat3(pc.model)));
    outNormal = normalize(nMat * inNormal);
    outTangent = vec4(normalize(nMat * inTangent.xyz), inTangent.w);
    outUV = inUV;
    outColor = inColor;

    vec4 viewP = ubo.view * wp;
    outViewDepth = -viewP.z;

    // Clip plane support for wet asphalt planar reflection pass
    if (dot(ubo.clipPlane.xyz, ubo.clipPlane.xyz) > 0.001) {
        gl_ClipDistance[0] = dot(wp, ubo.clipPlane);
    } else {
        gl_ClipDistance[0] = 1.0;
    }

    gl_Position = ubo.viewProj * wp;
}
