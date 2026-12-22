#version 450
#extension GL_GOOGLE_include_directive : require
#define HR_FRAGMENT
#include "common.glsl"
// Sea: animated wavelets, Fresnel sky reflection, moving sun glitter, shallow-water tint and surf.
layout(location = 0) in vec3 vWorld;
layout(location = 1) in vec3 vNormal;
layout(location = 2) in vec2 vUV;
layout(location = 3) in vec4 vColor;
layout(location = 4) flat in uvec4 vMat;
layout(location = 5) in vec3 vLocal;
layout(location = 0) out vec4 outColor;

float waveH(vec2 p, float t) {
    float h = texture(uNoise, p * 0.0041 + vec2(t * 0.0021, t * 0.0013)).r * 0.55;
    h += texture(uNoise, p * 0.017 + vec2(-t * 0.0052, t * 0.0037)).g * 0.30;
    h += texture(uNoise, p * 0.071 + vec2(t * 0.011, -t * 0.014)).b * 0.15;
    return h;
}

void main() {
    vec3 p = vWorld;
    float t = F.timeInfo.x;
    vec3 toCam = V.camPos.xyz - p;
    float dist = length(toCam);
    vec3 Vv = toCam / dist;
    float e = 0.6 + dist * 0.01;
    float h0 = waveH(p.xz, t);
    float hx = waveH(p.xz + vec2(e, 0.0), t), hz = waveH(p.xz + vec2(0.0, e), t);
    float amp = 3.2 / (1.0 + dist * 0.0022);
    vec3 N = normalize(vec3(-(hx - h0) / e * amp, 1.0, -(hz - h0) / e * amp));

    // depth below the surface from the terrain height map (deep water outside the map)
    vec2 huv = (p.xz - F.terrainInfo.xy) * F.terrainInfo.zw;
    float inside = step(0.0, huv.x) * step(huv.x, 1.0) * step(0.0, huv.y) * step(huv.y, 1.0);
    float ground = mix(-30.0, texture(uHeightMap, huv).r * 512.0 - 64.0, inside);   // 16-bit height: (h + 64) / 512
    float depth = max(-ground, 0.0);

    float NoV = max(dot(N, Vv), 0.02);
    float fres = 0.02 + 0.98 * pow(1.0 - NoV, 5.0);
    vec3 R = reflect(-Vv, N);
    R.y = abs(R.y);
    vec3 refl = skyRadiance(R);
    vec3 deep = vec3(0.006, 0.045, 0.085), shallow = vec3(0.035, 0.22, 0.23);
    vec3 body = mix(shallow, deep, 1.0 - exp(-depth * 0.22));
    float shadow = sunShadow(p, vec3(0.0, 1.0, 0.0));
    vec3 lit = body * (F.ambSky.rgb * 1.2 + F.sunColor.rgb * 0.10 * shadow);
    vec3 color = mix(lit, refl, fres);

    // sun glitter: a sharp lobe broken up by a fast sparkle pattern
    vec3 H = normalize(Vv + F.sunDir.xyz);
    float rough = 0.10 + 0.0005 * min(dist, 600.0);
    float a = rough * rough;
    float D = D_GGX(saturate(dot(N, H)), a);
    float sparkle = 0.55 + 1.6 * smoothstep(0.62, 0.95, texture(uNoise, p.xz * 0.37 + vec2(t * 0.09, -t * 0.07)).a * (0.6 + 0.8 * h0));
    color += F.sunColor.rgb * min(D * 0.02, 60.0) * fres * sparkle * shadow;

    // surf line where the water meets the rock
    float surf = (1.0 - smoothstep(0.05, 1.1, depth)) * inside;
    float foamN = texture(uNoise, p.xz * 0.11 + vec2(t * 0.02, 0.0)).b + 0.5 * sin(depth * 5.0 - t * 1.6);
    float foam = surf * smoothstep(0.35, 0.8, foamN);
    color = mix(color, (F.ambSky.rgb * 2.2 + F.sunColor.rgb * 0.22 * shadow), foam * 0.85);

    outColor = vec4(applyFog(color, p), 1.0);
}
