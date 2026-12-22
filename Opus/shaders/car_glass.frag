#version 460
// Tinted glass: cabin transmission, Fresnel reflection of the surroundings, narrow sun highlight.
#extension GL_GOOGLE_include_directive : require
#include "reflection.glsl"

layout(location = 0) in vec3 inWorld;
layout(location = 1) centroid in vec4 inNormal;
layout(location = 2) in vec2 inUv;
layout(location = 3) centroid in vec4 inColor;
layout(location = 4) in vec3 inLocal;
layout(location = 0) out vec4 outColor;

void main() {
    vec3 v = normalize(view.cameraPosition.xyz - inWorld);
    vec3 n = normalize(gl_FrontFacing ? inNormal.xyz : -inNormal.xyz);
    float nv = clamp(dot(n, v), 0.02, 1.0);
    float f = 0.045 + 0.955 * pow(1.0 - nv, 5.0);
    vec3 r = reflect(-v, n), h = normalize(frame.sunDirection.xyz + v);
    float nl = saturate(dot(n, frame.sunDirection.xyz));
    float glint = min(distributionGGX(saturate(dot(n, h)), 0.0025) * visibilitySmith(max(nl, 1e-3), nv, 0.0025), 900.0) * fresnelSchlick(0.045, dot(v, h));
    vec3 mirror;
    if (rayTraced()) {
        // Only the outer face is in the traced buffer; the inner one shows the sky.
        vec4 traced = tracedReflection(inWorld, n, 1.5);
        mirror = mix(skySpecular(r, 0.0) * frame.cars[carIndex()].center.w, traced.rgb, traced.a);
    } else {
        mirror = probeReflection(inWorld, r, 0.0);
    }
    vec3 color = mirror * f + frame.sunColor.rgb * sunShadow(inWorld, n) * nl * glint;
    // The longer the path through the glass, the denser the tint.
    float opacity = 1.0 - (1.0 - inColor.a) * pow(1.0 - inColor.r, 1.0 / nv - 1.0) * (1.0 - f);
    outColor = vec4(applyFog(color, inWorld), opacity);
}
