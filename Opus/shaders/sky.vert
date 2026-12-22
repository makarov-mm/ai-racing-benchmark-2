#version 460
// Full-screen triangle at infinite depth.
#extension GL_GOOGLE_include_directive : require
#include "scene.glsl"

layout(location = 0) out vec3 outRay;

void main() {
    vec2 uv = vec2((gl_VertexIndex << 1) & 2, gl_VertexIndex & 2);
    vec2 ndc = uv * 2.0 - 1.0;
    // The ray is built from the camera axes: in mirrored passes the matrix already contains the reflection.
    vec4 p = view.inverseViewProj * vec4(ndc, 1.0, 1.0);
    outRay = p.xyz / p.w - view.cameraPosition.xyz;
    gl_Position = vec4(ndc, 0.0, 1.0);
}
