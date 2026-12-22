#version 450
#extension GL_GOOGLE_include_directive : require
#define HR_FRAGMENT
#include "common.glsl"
// Foliage and bark of the instanced vegetation.
layout(location = 0) in vec3 vWorld;
layout(location = 1) in vec3 vNormal;
layout(location = 2) in vec2 vUV;
layout(location = 3) in vec4 vColor;
layout(location = 4) flat in uvec4 vMat;
layout(location = 5) in vec3 vLocal;
layout(location = 0) out vec4 outColor;

void main() {
    vec3 N = normalize(vNormal);
    if (!gl_FrontFacing) N = -N;
    vec3 Vv = normalize(V.camPos.xyz - vWorld);
    vec3 L = F.sunDir.xyz;
    vec3 albedo = toLinear(vColor.rgb);
    float ao = vColor.a;
    bool bark = vMat.x == 7u;
    vec3 color;
    float shadow = sunShadow(vWorld, N);
    if (bark) {
        float n = texture(uNoise, vec2(vLocal.x + vLocal.z, vLocal.y) * 0.9).r;
        albedo *= 0.65 + 0.7 * n;
        color = brdf(N, Vv, L, albedo, 0.9, 0.0, F.sunColor.rgb * shadow);
        color += albedo * ambientLight(N, 1.0) * ao;
    } else {
        // break the smooth blob normals up into clumps of needles / leaves
        vec3 nz = texture(uNoise, vLocal.xz * 0.9 + vLocal.y * 0.37).rgb - 0.5;
        vec3 nz2 = texture(uNoise, vLocal.zy * 2.7 + vLocal.x * 1.3).gbr - 0.5;
        N = normalize(N + nz * 1.1 + nz2 * 0.5);
        albedo *= 0.75 + 0.5 * (nz.x + 0.5) * (nz2.y + 0.5) * 2.0;
        float wrap = saturate((dot(N, L) + 0.4) / 1.4);
        float back = pow(saturate(dot(-Vv, L)), 3.0) * 0.35;   // light shining through the crown
        vec3 sun = F.sunColor.rgb * shadow / PI;
        color = albedo * sun * (wrap + back * vec3(1.1, 1.25, 0.6));
        color += albedo * ambientLight(N, 1.0) * (0.35 + 0.65 * ao);
        vec3 H = normalize(Vv + L);
        color += sun * 0.035 * pow(saturate(dot(N, H)), 18.0) * wrap;
    }
    color += localLights(vWorld, N, Vv, albedo, 0.9, 0.0);
    outColor = vec4(applyFog(color, vWorld), 1.0);
}
