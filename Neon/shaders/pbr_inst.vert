#version 450

layout(location = 0) in vec3 inPos;
layout(location = 1) in vec3 inNormal;
layout(location = 2) in vec4 inTangent;
layout(location = 3) in vec2 inUV;
layout(location = 4) in vec4 inColor;

// Per-instance transform & tint (binding 1)
layout(location = 5) in vec4 instCol0;
layout(location = 6) in vec4 instCol1;
layout(location = 7) in vec4 instCol2;
layout(location = 8) in vec4 instCol3;
layout(location = 9) in vec4 instTint;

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
    mat4 instM = mat4(instCol0, instCol1, instCol2, instCol3);
    vec4 wp = instM * vec4(inPos, 1.0);

    // Subtle Mediterranean coastal breeze sway on foliage tops!
    if (pc.matParams.x > 6.5 && pc.matParams.x < 7.5) {
        float t = ubo.cameraPosTime.w;
        float sway = sin(t * 1.65 + wp.x * 0.25 + wp.z * 0.18) * 0.08 * clamp(inPos.y * 0.14, 0.0, 1.0);
        wp.x += sway;
        wp.z += sway * 0.6;
    }

    outWorldPos = wp.xyz;
    mat3 nMat = transpose(inverse(mat3(instM)));
    outNormal = normalize(nMat * inNormal);
    outTangent = vec4(normalize(nMat * inTangent.xyz), inTangent.w);
    outUV = inUV;
    outColor = inColor * instTint;

    vec4 viewP = ubo.view * wp;
    outViewDepth = -viewP.z;

    if (dot(ubo.clipPlane.xyz, ubo.clipPlane.xyz) > 0.001) {
        gl_ClipDistance[0] = dot(wp, ubo.clipPlane);
    } else {
        gl_ClipDistance[0] = 1.0;
    }

    gl_Position = ubo.viewProj * wp;
}
