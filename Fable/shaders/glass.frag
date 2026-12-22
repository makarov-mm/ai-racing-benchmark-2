#version 460
#extension GL_GOOGLE_include_directive : require
#define HR_FRAGMENT
#include "common.glsl"
// Tinted glazing and clear lamp lenses (pre-multiplied alpha: reflection adds, tint attenuates).
// The RT variant (-DRT) traces the mirror reflection of the outer faces into the real scene.
#ifdef RT
#include "rt.glsl"
#endif
layout(location = 0) in vec3 vWorld;
layout(location = 1) in vec3 vNormal;
layout(location = 2) in vec2 vUV;
layout(location = 3) in vec4 vColor;
layout(location = 4) flat in uvec4 vMat;
layout(location = 5) in vec3 vLocal;
layout(location = 0) out vec4 outColor;

layout(push_constant) uniform PC {
    mat4 model;
    vec4 params;   // y = car index
} pc;

void main() {
    int ci = int(pc.params.y + 0.5);
    vec3 N = normalize(vNormal);
    if (!gl_FrontFacing) N = -N;
    vec3 Vv = normalize(V.camPos.xyz - vWorld);
    vec3 L = F.sunDir.xyz;
    bool lens = vMat.x == 12u;
    float NoV = max(dot(N, Vv), 1e-3);
    float fres = 0.045 + 0.955 * pow(1.0 - NoV, 5.0);
    vec3 R = reflect(-Vv, N);
    vec3 mirror = envLod(ci, R, 0.0);
#ifdef RT
    if (F.rtInfo.x > 0.5 && V.camPos.w < 0.5 && gl_FrontFacing && length(V.camPos.xyz - vWorld) < F.rtInfo.z) {
        float t;
        mirror = rtReflection(vWorld, N, R, 0.05, F.rtInfo.y, RT_MASK_ALL, t);
    }
#endif
    vec3 refl = mirror * fres;
    float shadow = sunShadow(vWorld, N);
    vec3 H = normalize(Vv + L);
    float a = 0.03 * 0.03;
    float NoL = saturate(dot(N, L));
    refl += F.sunColor.rgb * shadow * NoL * fres * min(D_GGX(saturate(dot(N, H)), a) * V_SmithGGX(NoV, max(NoL, 1e-3), a), 400.0);
    vec3 tint = toLinear(vColor.rgb);
    float opacity = lens ? 0.10 : 0.60;
    opacity = mix(opacity, 1.0, fres);
    // the tint itself is lit by the surroundings a little, so dark glass is not a black hole
    vec3 body = tint * (envLod(ci, N, F.misc.x - 1.0) * 0.5) * (lens ? 0.2 : 1.0);
    vec3 color = refl + body * opacity;
    outColor = vec4(clamp(applyFog(color, vWorld), vec3(0.0), vec3(4000.0)), opacity);
}
