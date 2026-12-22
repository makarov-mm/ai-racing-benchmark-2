#version 450
#extension GL_GOOGLE_include_directive : require
#include "common.glsl"
// Shared vertex shader for the static world, the road, the terrain and every car part.
layout(location = 0) in vec3 inPos;
layout(location = 1) in vec4 inNormal;
layout(location = 2) in vec2 inUV;
layout(location = 3) in vec4 inColor;
layout(location = 4) in uvec4 inMat;

layout(push_constant) uniform PC {
    mat4 model;
    vec4 params;
} pc;

layout(location = 0) out vec3 vWorld;
layout(location = 1) out vec3 vNormal;
layout(location = 2) out vec2 vUV;
layout(location = 3) out vec4 vColor;
layout(location = 4) flat out uvec4 vMat;
layout(location = 5) out vec3 vLocal;

out gl_PerVertex {
    vec4 gl_Position;
    float gl_ClipDistance[1];
};

void main() {
    vec4 w = pc.model * vec4(inPos, 1.0);
    vWorld = w.xyz;
    vNormal = mat3(pc.model) * inNormal.xyz;
    vUV = inUV;
    vColor = inColor;
    vMat = inMat;
    vLocal = inPos;
    gl_Position = V.viewProj * w;
    // wire fences cast no solid shadow: collapse their triangles in the shadow pass
    if (pc.params.x > 0.5 && inMat.x == 4u) gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
    gl_ClipDistance[0] = dot(w, V.clipPlane);
}
