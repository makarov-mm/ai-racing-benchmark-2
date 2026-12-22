#version 450
#extension GL_GOOGLE_include_directive : require
#include "common.glsl"
// Instanced vegetation: per-instance position, scale, yaw, lean and hue.
layout(location = 0) in vec3 inPos;
layout(location = 1) in vec4 inNormal;
layout(location = 2) in vec2 inUV;
layout(location = 3) in vec4 inColor;
layout(location = 4) in uvec4 inMat;
layout(location = 5) in vec4 iPosScale;
layout(location = 6) in vec4 iParams;   // yaw, tiltX, tiltZ, hue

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
    float c = cos(iParams.x), s = sin(iParams.x);
    vec3 p = inPos * iPosScale.w;
    vec3 n = inNormal.xyz;
    p = vec3(c * p.x + s * p.z, p.y, -s * p.x + c * p.z);
    n = vec3(c * n.x + s * n.z, n.y, -s * n.x + c * n.z);
    // lean (shear) and a gentle wind sway that grows with height
    float sway = sin(F.timeInfo.x * 1.1 + iPosScale.x * 0.05 + iPosScale.z * 0.07) * 0.0035 * p.y;
    p.x += (iParams.y + sway) * p.y;
    p.z += (iParams.z + sway * 0.6) * p.y;
    vec4 w = vec4(p + iPosScale.xyz, 1.0);
    vWorld = w.xyz;
    vNormal = n;
    vUV = inUV;
    float hue = iParams.w;
    vColor = vec4(inColor.rgb * mix(vec3(0.80, 0.88, 0.78), vec3(1.16, 1.08, 0.86), hue), inColor.a);
    vMat = inMat;
    vLocal = inPos;
    gl_Position = V.viewProj * w;
    gl_ClipDistance[0] = dot(w, V.clipPlane);
}
