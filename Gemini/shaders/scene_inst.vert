#version 460
#extension GL_GOOGLE_include_directive : require
#include "common.glsl"

layout(location = 0) in vec3 inPos;
layout(location = 1) in vec3 inNormal;
layout(location = 2) in vec4 inTangent;
layout(location = 3) in vec2 inUV;
layout(location = 4) in vec4 inColor;
layout(location = 5) in uint inMaterialId;

layout(location = 6)  in vec4 inInstCol0;
layout(location = 7)  in vec4 inInstCol1;
layout(location = 8)  in vec4 inInstCol2;
layout(location = 9)  in vec4 inInstCol3;
layout(location = 10) in vec4 inInstTint;

layout(location = 0) out vec3 vWorldPos;
layout(location = 1) out vec3 vWorldNormal;
layout(location = 2) out vec4 vWorldTangent;
layout(location = 3) out vec2 vUV;
layout(location = 4) out vec4 vColor;
layout(location = 5) flat out uint vMaterialId;
layout(location = 6) out float vViewDepth;

out gl_PerVertex {
    vec4  gl_Position;
    float gl_ClipDistance[1];
};

void main() {
    mat4 worldMat = mat4(inInstCol0, inInstCol1, inInstCol2, inInstCol3);
    vec4 worldPos = worldMat * vec4(inPos, 1.0);
    mat3 normalMat = transpose(inverse(mat3(worldMat)));

    vWorldPos     = worldPos.xyz;
    vWorldNormal  = normalize(normalMat * inNormal);
    vWorldTangent = vec4(normalize(normalMat * inTangent.xyz), inTangent.w);
    vUV           = inUV;
    vColor        = vec4(inColor.rgb * inInstTint.rgb, inColor.a);
    vMaterialId   = inMaterialId;

    vec4 viewPos  = uView * worldPos;
    vViewDepth    = -viewPos.z;

    if (dot(uClipPlane.xyz, uClipPlane.xyz) > 0.25) {
        gl_ClipDistance[0] = dot(worldPos.xyz, uClipPlane.xyz) + uClipPlane.w;
    } else {
        gl_ClipDistance[0] = 1.0;
    }

    gl_Position = uViewProj * worldPos;
}
