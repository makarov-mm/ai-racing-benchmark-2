#version 450
#extension GL_GOOGLE_include_directive : require
#include "common.glsl"
// Tyre-mark strips: quads laid on the road surface, stored in a ring buffer. Two kinds share it:
// rubber (stays until the ring wraps) and the damp tracks of wet tyres (fade within seconds).
layout(location = 0) in vec4 inPosAlpha;   // xyz, w = intensity
layout(location = 1) in vec4 inUvSeq;      // u across, v along (m), z = sequence number, w = 0 for rubber, otherwise 1 + time the damp track was laid
layout(location = 2) in vec4 inNormal;

layout(push_constant) uniform PC {
    mat4 model;
    vec4 params;   // x = newest sequence number, y = ring capacity
} pc;

layout(location = 0) out vec3 vWorld;
layout(location = 1) out vec3 vNormal;
layout(location = 2) out vec3 vUvA;
layout(location = 3) flat out float vWet;

out gl_PerVertex {
    vec4 gl_Position;
    float gl_ClipDistance[1];
};

void main() {
    vWorld = inPosAlpha.xyz;
    vNormal = inNormal.xyz;
    float age = (pc.params.x - inUvSeq.z) / pc.params.y;        // 0 = new, 1 = about to be overwritten
    float fade = 1.0 - smoothstep(0.82, 0.98, age);
    vWet = inUvSeq.w > 0.5 ? 1.0 : 0.0;
    if (vWet > 0.5) {
        float seconds = F.timeInfo.x - (inUvSeq.w - 1.0);              // water left on dry asphalt evaporates
        fade *= 1.0 - smoothstep(2.5, 9.0, seconds);
    }
    vUvA = vec3(inUvSeq.xy, inPosAlpha.w * fade);
    gl_Position = V.viewProj * vec4(inPosAlpha.xyz, 1.0);
    gl_ClipDistance[0] = dot(vec4(inPosAlpha.xyz, 1.0), V.clipPlane);
}
