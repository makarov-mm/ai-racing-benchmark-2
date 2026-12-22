#version 460
#extension GL_GOOGLE_include_directive : require
#include "common.glsl"

layout(location = 0) in vec3 inPos;
layout(location = 4) in vec4 inColor;

layout(location = 0) out vec3 vWorldPos;
layout(location = 1) out float vWaterDepth;

out gl_PerVertex {
    vec4  gl_Position;
    float gl_ClipDistance[1];
};

void main() {
    float t = uCameraPosTime.w;
    vec3 wp = inPos;
    float depthFactor = inColor.r;

    float swell = sin(wp.x * 0.045 + t * 1.35) * cos(wp.z * 0.052 + t * 1.05) * 0.32 * depthFactor;
    wp.y += swell;

    vWorldPos   = wp;
    vWaterDepth = depthFactor;

    if (dot(uClipPlane.xyz, uClipPlane.xyz) > 0.25) {
        gl_ClipDistance[0] = dot(wp, uClipPlane.xyz) + uClipPlane.w;
    } else {
        gl_ClipDistance[0] = 1.0;
    }
    gl_Position = uViewProj * vec4(wp, 1.0);
}
