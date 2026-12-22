#version 450
#extension GL_GOOGLE_include_directive : require
#define HR_FRAGMENT
#include "common.glsl"
// Generic static-world material: barriers, signs, buildings, gallery, lamps.
layout(location = 0) in vec3 vWorld;
layout(location = 1) in vec3 vNormal;
layout(location = 2) in vec2 vUV;
layout(location = 3) in vec4 vColor;
layout(location = 4) flat in uvec4 vMat;
layout(location = 5) in vec3 vLocal;
layout(location = 0) out vec4 outColor;

const float kTile[8] = float[8](4.0, 3.0, 6.0, 3.0, 2.0, 3.0, 3.0, 2.0);

void main() {
    uint mode = vMat.x;
    float layer = float(vMat.y);
    vec3 Ng = normalize(vNormal);
    vec3 N = Ng;
    vec3 Vv = normalize(V.camPos.xyz - vWorld);
    vec3 tint = toLinear(vColor.rgb);
    float vis = vColor.a;
    vec3 albedo = tint;
    float rough = float(vMat.z) / 255.0, metal = float(vMat.w) / 255.0, ao = 1.0;
    vec3 emissive = vec3(0.0);

    if (mode == 0u) {              // UV mapped texture layer
        vec4 a = texture(uAlbedo, vec3(vUV, layer));
        vec4 nm = texture(uNormalMap, vec3(vUV, layer));
        albedo = a.rgb * tint;
        rough = saturate(a.a * rough * 2.0);
        N = perturbNormal(N, vWorld, vUV, nm.xy * 2.0 - 1.0, 1.0);
        ao = nm.a;
    } else if (mode == 1u) {       // world-space triplanar projection
        float sc = 1.0 / kTile[vMat.y];
        vec3 bw = pow(abs(Ng), vec3(4.0));
        bw /= bw.x + bw.y + bw.z;
        vec4 a = texture(uAlbedo, vec3(vWorld.zy * sc, layer)) * bw.x + texture(uAlbedo, vec3(vWorld.xz * sc, layer)) * bw.y +
                 texture(uAlbedo, vec3(vWorld.xy * sc, layer)) * bw.z;
        vec2 nx = texture(uNormalMap, vec3(vWorld.zy * sc, layer)).xy * 2.0 - 1.0;
        vec2 ny = texture(uNormalMap, vec3(vWorld.xz * sc, layer)).xy * 2.0 - 1.0;
        vec2 nz = texture(uNormalMap, vec3(vWorld.xy * sc, layer)).xy * 2.0 - 1.0;
        N = normalize(Ng + vec3(0.0, nx.y, nx.x) * bw.x + vec3(ny.x, 0.0, ny.y) * bw.y + vec3(nz.x, nz.y, 0.0) * bw.z);
        albedo = a.rgb * tint;
        rough = saturate(a.a * rough * 2.0);
    } else if (mode == 3u) {       // light source
        emissive = tint * (rough * 16.0);
        // the five start lights come on one by one during the countdown and go out at the start signal
        if (vMat.w > 0u) emissive *= mix(0.012, 1.0, step(float(vMat.w) - 0.5, F.misc.z));
        albedo = vec3(0.02);
        rough = 0.35;
        metal = 0.0;
    } else if (mode == 4u) {       // chain-link fence: alpha-tested wires, stochastic coverage far away
        vec2 g = vUV * 11.0;
        float w1 = abs(fract(g.x + g.y) - 0.5), w2 = abs(fract(g.x - g.y) - 0.5);
        float wire = min(w1, w2);
        float fw = fwidth(g.x + g.y);
        float frame = step(abs(fract(vUV.x * 0.25) - 0.5), 0.012 + fw * 0.02) + step(2.36, vUV.y) + step(vUV.y, 0.04);
        // near: real wires. Far (wires thinner than a pixel): an ordered screen-door pattern with the
        // same average coverage, which the anti-aliasing pass turns into an even veil.
        float nearCover = step(wire, 0.085 + fw * 0.35);
        ivec2 pxi = ivec2(gl_FragCoord.xy) & 3;
        const float bayer[16] = float[16](0.0, 8.0, 2.0, 10.0, 12.0, 4.0, 14.0, 6.0, 3.0, 11.0, 1.0, 9.0, 15.0, 7.0, 13.0, 5.0);
        float farCover = step((bayer[pxi.y * 4 + pxi.x] + 0.5) / 16.0, 0.26);
        float cover = fw < 0.30 ? nearCover : farCover;
        if (cover + frame < 0.5) discard;
        rough = 0.45;
        metal = 0.8;
    } else if (mode == 5u) {       // retro-reflector: answers the headlights
        float d = length(V.camPos.xyz - vWorld);
        emissive = tint * 10.0 * pow(saturate(dot(N, Vv)), 6.0) * F.carLights[0].x * (1.0 - smoothstep(20.0, 110.0, d));
        rough = 0.25;
    } else if (mode == 7u || mode == 6u) {   // timber
        float n = texture(uNoise, vWorld.xz * 1.3 + vWorld.y * 0.9).r;
        albedo = tint * (0.7 + 0.6 * n);
        rough = 0.9;
        metal = 0.0;
    }

    float shadow = sunShadow(vWorld, Ng) * smoothstep(0.25, 0.6, vis);
    float contact = carContact(vWorld);
    vec3 color = brdf(N, Vv, F.sunDir.xyz, albedo, rough, metal, F.sunColor.rgb * shadow * contact);
    color += albedo * (1.0 - metal) * ambientLight(N, vis) * ao * contact;
    vec3 f0 = mix(vec3(0.04), albedo, metal);
    float NoV = max(dot(N, Vv), 0.0);
    vec3 R = reflect(-Vv, N);
    color += skyRadiance(normalize(mix(R, N, rough * rough))) * envBRDF(f0, rough, NoV) * vis * ao * contact * (1.0 - 0.5 * rough);
    color += localLights(vWorld, N, Vv, albedo, rough, metal);
    color += emissive;
    outColor = vec4(applyFog(color, vWorld), 1.0);
}
