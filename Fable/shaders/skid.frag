#version 450
#extension GL_GOOGLE_include_directive : require
#define HR_FRAGMENT
#include "common.glsl"
// Rubber laid on the asphalt: darkens the road material, then receives the road's light and shadow.
layout(location = 0) in vec3 vWorld;
layout(location = 1) in vec3 vNormal;
layout(location = 2) in vec3 vUvA;
layout(location = 3) flat in float vWet;
layout(location = 0) out vec4 outColor;

void main() {
    float u = vUvA.x, v = vUvA.y;
    float edge = smoothstep(0.0, 0.16, u) * smoothstep(1.0, 0.84, u);          // soft sides
    float grooves = 0.72 + 0.28 * smoothstep(0.25, 0.45, abs(fract(u * 4.0) - 0.5) * 2.0);   // tread channels
    float grain = texture(uNoise, vec2(u * 0.35, v * 0.11)).r * 0.6 + texture(uNoise, vWorld.xz * 0.9).a * 0.4;
    float alpha = vUvA.z * edge * grooves * (0.55 + 0.75 * grain);
    alpha = clamp(alpha, 0.0, 0.92);
    if (vWet > 0.5) alpha = clamp(vUvA.z * edge * (0.45 + 0.4 * grain) * 0.62, 0.0, 0.6);   // damp track: darker asphalt, no rubber
    if (alpha < 0.004) discard;
    vec3 N = normalize(vNormal);
    vec3 Vv = normalize(V.camPos.xyz - vWorld);
    vec3 albedo = vWet > 0.5 ? vec3(0.022, 0.023, 0.025) : vec3(0.012, 0.012, 0.013);
    float shadow = sunShadow(vWorld, N);
    vec3 color = brdf(N, Vv, F.sunDir.xyz, albedo, 0.58, 0.0, F.sunColor.rgb * shadow);
    color += albedo * ambientLight(N, 1.0) * carContact(vWorld);
    color += localLights(vWorld, N, Vv, albedo, 0.58, 0.0);
    outColor = vec4(applyFog(color, vWorld), alpha);
}
