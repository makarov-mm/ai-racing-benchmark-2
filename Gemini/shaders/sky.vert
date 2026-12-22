#version 460
#extension GL_GOOGLE_include_directive : require
#include "common.glsl"

layout(location = 0) out vec3 vRayDir;

void main() {
    // Fullscreen triangle positioned at far plane z = 1.0 (depth test LESS_OR_EQUAL draws sky only on background pixels!)
    vec2 ndc = vec2((gl_VertexIndex << 1) & 2, gl_VertexIndex & 2) * 2.0 - 1.0;
    gl_Position = vec4(ndc, 1.0, 1.0);

    vec4 worldFar = uInvViewProj * vec4(ndc, 1.0, 1.0);
    vec4 worldNear = uInvViewProj * vec4(ndc, 0.0, 1.0);
    vRayDir = (worldFar.xyz / worldFar.w) - (worldNear.xyz / worldNear.w);
}
