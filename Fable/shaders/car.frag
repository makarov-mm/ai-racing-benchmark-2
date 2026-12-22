#version 460
#extension GL_GOOGLE_include_directive : require
#define HR_FRAGMENT
#include "common.glsl"
// Car materials. vMat: x = material id, y = roughness, z = metallic, w = light channel.
// Image-based lighting comes from the car's own dynamic reflection probe (roughness mips). The
// RT variant of this shader (compiled with -DRT) replaces the mirror-like lobes (clear coat,
// chrome) with a ray-traced reflection of the real scene; the rough lobes keep the probe.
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
int gCar = 0;

const uint M_PAINT = 0u, M_RUBBER = 1u, M_PLASTIC = 2u, M_ALU = 3u, M_DISC = 4u, M_CHROME = 5u, M_LAMP = 6u, M_INTERIOR = 7u, M_FLAT = 8u,
           M_CALIPER = 9u, M_GRILLE = 10u, M_CARBON = 13u, M_MIRROR = 14u;

vec3 envSpecular(vec3 R, float rough) { return envLod(gCar, R, rough * F.misc.x * 0.72); }
vec3 envDiffuse(vec3 N) { return envLod(gCar, N, F.misc.x - 1.0); }
// Mirror-like reflection: a ray into the real scene where ray tracing is active, the probe otherwise.
vec3 envMirror(vec3 P, vec3 N, vec3 R, float rough) {
#ifdef RT
    if (F.rtInfo.x > 0.5 && V.camPos.w < 0.5 && length(V.camPos.xyz - P) < F.rtInfo.z) {
        float t;
        return rtReflection(P, N, R, 0.05, F.rtInfo.y, RT_MASK_ALL, t);
    }
#endif
    return envSpecular(R, rough);
}

void main() {
    gCar = int(pc.params.y + 0.5);
    uint id = vMat.x;
    vec3 N = normalize(vNormal);
    if (!gl_FrontFacing) N = -N;
    vec3 Vv = normalize(V.camPos.xyz - vWorld);
    vec3 L = F.sunDir.xyz;
    vec3 albedo = toLinear(vColor.rgb);
    float ao = vColor.a;
    float rough = float(vMat.y) / 255.0, metal = float(vMat.z) / 255.0;
    float NoV = max(dot(N, Vv), 1e-3);
    float shadow = sunShadow(vWorld, N);
    vec3 sunE = F.sunColor.rgb * shadow;
    vec3 color;

    if (id == M_PAINT) {
        // --- metallic base coat under a clear coat
        vec4 paint = F.carPaint[gCar];
        vec3 base = paint.rgb * albedo;
        // metal flakes: tiny randomly tilted mirrors; they only disturb the base-coat highlight
        vec3 cell = floor(vLocal * 900.0);
        vec3 rnd = hash33(cell) - 0.5;
        float flakeFade = 1.0 - smoothstep(0.0, 0.55, fwidth(vLocal.x * 900.0) + fwidth(vLocal.y * 900.0) + fwidth(vLocal.z * 900.0));
        vec3 Nf = normalize(N + rnd * 0.42 * paint.w * flakeFade);
        float coatRough = 0.045;
        float Fc = 0.04 + 0.96 * pow(1.0 - NoV, 5.0);             // clear coat Fresnel
        // base layer: diffuse-ish coloured metal
        vec3 baseLit = brdf(Nf, Vv, L, base, rough, metal, sunE);
        baseLit += brdf(N, Vv, L, base, 0.6, 0.0, sunE) * 0.55;   // pigment body colour
        vec3 Rb = reflect(-Vv, Nf);
        baseLit += envSpecular(Rb, rough) * envBRDF(mix(vec3(0.04), base, metal), rough, NoV) * ao;
        baseLit += base * envDiffuse(N) * ao * 0.55;
        // clear coat: narrow sun highlight + sharp reflection of the surroundings
        vec3 H = normalize(Vv + L);
        float NoL = saturate(dot(N, L)), NoH = saturate(dot(N, H)), VoH = saturate(dot(Vv, H));
        float a = coatRough * coatRough;
        float Fh = 0.04 + 0.96 * pow(1.0 - VoH, 5.0);
        // the mirror image of the sun in the clear coat, bounded: a glint, not a white blob that blooms over the bonnet
        vec3 coat = min(sunE * NoL * Fh * D_GGX(NoH, a) * V_SmithGGX(NoV, max(NoL, 1e-3), a), vec3(36.0));
        vec3 Rc = reflect(-Vv, N);
        coat += envMirror(vWorld, N, Rc, coatRough) * Fc * mix(0.6, 1.0, ao);
        color = baseLit * (1.0 - Fc) + coat;
        color += localLights(vWorld, N, Vv, base, 0.25, 0.3);
    } else if (id == M_LAMP) {
        uint ch = vMat.w;
        vec4 Lc = F.carLights[gCar];
        float k = ch == 1u ? Lc.x : (ch == 2u ? Lc.w + Lc.y * 2.6 : (ch == 3u ? Lc.y * 3.0 : Lc.z * 1.6));
        vec3 lens = albedo * 0.15;
        color = brdf(N, Vv, L, lens, 0.12, 0.0, sunE) + lens * envDiffuse(N) * ao;
        color += envSpecular(reflect(-Vv, N), 0.08) * envBRDF(vec3(0.05), 0.08, NoV);
        color += albedo * k * 7.0;
    } else {
        float specAO = ao;
        if (id == M_RUBBER) {
            // tread sipes and side-wall lettering band as subtle shading
            float sip = smoothstep(0.35, 0.5, abs(fract(vUV.x * 14.0) - 0.5));
            albedo *= 0.75 + 0.25 * sip;
            rough = 0.82;
        } else if (id == M_ALU) {
            rough = max(rough, 0.16);
        } else if (id == M_DISC) {
            // turned finish: concentric grooves
            float r = length(vLocal.xy);
            albedo *= 0.75 + 0.25 * sin(r * 900.0);
        } else if (id == M_GRILLE) {
            vec2 g = fract(vLocal.yz * 42.0) - 0.5;
            float hole = smoothstep(0.18, 0.30, length(g));
            albedo *= mix(0.15, 1.0, hole);
            specAO *= hole;
        } else if (id == M_CARBON) {
            vec2 w = floor(vLocal.xz * 260.0);
            float weave = mod(w.x + w.y, 2.0);
            albedo *= 0.7 + 0.6 * weave;
            rough = mix(0.22, 0.34, weave);
        } else if (id == M_INTERIOR) {
            specAO *= 0.5;
        }
        vec3 f0 = mix(vec3(0.04), albedo, metal);
        color = brdf(N, Vv, L, albedo, rough, metal, sunE);
        color += albedo * (1.0 - metal) * envDiffuse(N) * ao;
        vec3 Rm = reflect(-Vv, N);
        // chrome, mirror glass and polished metal are mirrors too; everything rougher uses the probe
        color += (rough < 0.14 && metal > 0.5 ? envMirror(vWorld, N, Rm, rough) : envSpecular(Rm, rough)) * envBRDF(f0, rough, NoV) * specAO;
        color += localLights(vWorld, N, Vv, albedo, rough, metal);
    }
    color = applyFog(color, vWorld);
    outColor = vec4(clamp(color, vec3(0.0), vec3(4000.0)), 1.0);   // also stops NaN / Inf from reaching the bloom chain
}
