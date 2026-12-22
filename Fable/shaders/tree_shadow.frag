#version 450
#extension GL_GOOGLE_include_directive : require
#define HR_FRAGMENT
#include "common.glsl"
// Shadow pass of the vegetation. A crown is not a solid body: gaps between the clumps of leaves
// let sun flecks through. The gaps are columns along the light direction (the same pattern on the
// near and the far side of the crown), so the light really gets through; trunks stay solid.
layout(location = 0) in vec3 vWorld;
layout(location = 4) flat in uvec4 vMat;

void main() {
    if (vMat.x == 7u) return;                       // bark
    vec3 L = F.sunDir.xyz;
    vec3 ax = normalize(cross(L, vec3(0.0, 1.0, 0.0)));
    vec3 ay = cross(L, ax);
    vec2 uv = vec2(dot(vWorld, ax), dot(vWorld, ay));
    // large gaps between branches and small ones between leaves; the mip chain removes the fine
    // ones automatically in the coarse far cascades
    float gaps = texture(uNoise, uv / 7.0).r * 0.62 + texture(uNoise, uv / 1.9 + 0.37).g * 0.38;
    if (gaps < 0.455) discard;
}
