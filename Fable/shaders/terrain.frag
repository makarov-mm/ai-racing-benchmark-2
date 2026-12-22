#version 450
#extension GL_GOOGLE_include_directive : require
#define HR_FRAGMENT
#include "common.glsl"
// Terrain: grass / dry earth on the flats, layered rock on the cuts and cliffs, sand at the shore.
layout(location = 0) in vec3 vWorld;
layout(location = 1) in vec3 vNormal;
layout(location = 2) in vec2 vUV;
layout(location = 3) in vec4 vColor;
layout(location = 4) flat in uvec4 vMat;
layout(location = 5) in vec3 vLocal;
layout(location = 0) out vec4 outColor;

vec4 triA(float layer, vec3 p, vec3 bw, float sc) {
    return texture(uAlbedo, vec3(p.zy * sc, layer)) * bw.x + texture(uAlbedo, vec3(p.xz * sc, layer)) * bw.y + texture(uAlbedo, vec3(p.xy * sc, layer)) * bw.z;
}

void main() {
    vec3 Ng = normalize(vNormal);
    vec3 p = vWorld;
    vec3 Vv = normalize(V.camPos.xyz - p);
    float dist = length(V.camPos.xyz - p);
    float n1 = texture(uNoise, p.xz * 0.0037).r;
    float n2 = texture(uNoise, p.xz * 0.019 + 0.4).g;
    float n3 = texture(uNoise, p.xz * 0.11).b;
    float slope = 1.0 - Ng.y;
    float rockW = smoothstep(0.26, 0.46, slope + (n2 - 0.5) * 0.22);
    float sandW = (1.0 - smoothstep(0.7, 4.0, p.y + (n2 - 0.5) * 2.5)) * (1.0 - rockW * 0.6);
    float dirtW = saturate(vColor.r * 1.3 - 0.1 + (n3 - 0.5) * 0.5) * (1.0 - rockW);
    dirtW = max(dirtW, smoothstep(0.62, 0.8, n2) * 0.6 * (1.0 - rockW) * (1.0 - smoothstep(110.0, 380.0, dist)));   // bare patches only near by: far away their tiling would show

    // grass: two scales to break the repetition
    vec4 g1 = texture(uAlbedo, vec3(p.xz / 3.0, 3.0));
    vec4 g2 = texture(uAlbedo, vec3(p.xz / 13.7 + 0.5, 3.0));
    vec3 grass = mix(g1.rgb, g2.rgb, 0.45) * mix(vec3(0.82, 1.0, 0.72), vec3(1.30, 1.12, 0.78), n1);
    vec2 gn = texture(uNormalMap, vec3(p.xz / 3.0, 3.0)).xy * 2.0 - 1.0;
    // far away the hills read as woodland
    float woods = smoothstep(0.38, 0.62, texture(uNoise, p.xz * 0.0031 + 0.21).g) * smoothstep(350.0, 900.0, dist);
    grass = mix(grass, vec3(0.030, 0.062, 0.028), woods * 0.75);

    vec3 bw = pow(abs(Ng), vec3(5.0));
    bw /= bw.x + bw.y + bw.z;
    vec4 r1 = triA(2.0, p, bw, 1.0 / 6.0);
    vec4 r2 = triA(2.0, p, bw, 1.0 / 23.0);
    vec3 rock = mix(r1.rgb, r2.rgb, 0.5) * (0.85 + 0.4 * n1);
    vec2 rnx = texture(uNormalMap, vec3(p.zy / 6.0, 2.0)).xy * 2.0 - 1.0;
    vec2 rny = texture(uNormalMap, vec3(p.xz / 6.0, 2.0)).xy * 2.0 - 1.0;
    vec2 rnz = texture(uNormalMap, vec3(p.xy / 6.0, 2.0)).xy * 2.0 - 1.0;
    vec3 rockN = vec3(0.0, rnx.y, rnx.x) * bw.x + vec3(rny.x, 0.0, rny.y) * bw.y + vec3(rnz.x, rnz.y, 0.0) * bw.z;

    vec3 dirt = texture(uAlbedo, vec3(p.xz / 2.0, 4.0)).rgb * 0.5 + texture(uAlbedo, vec3(p.xz / 3.0, 5.0)).rgb * 0.5;
    vec3 sand = texture(uAlbedo, vec3(p.xz / 3.0, 5.0)).rgb * vec3(1.15, 1.08, 0.95);

    vec3 albedo = grass;
    albedo = mix(albedo, dirt, dirtW);
    albedo = mix(albedo, sand, sandW);
    albedo = mix(albedo, rock, rockW);
    // wet darkening right at the water line
    albedo *= mix(0.55, 1.0, smoothstep(0.0, 0.9, p.y));

    float detail = 1.0 - smoothstep(120.0, 400.0, dist);
    vec3 N = normalize(Ng + (vec3(gn.x, 0.0, gn.y) * (1.0 - rockW) * 0.6 + rockN * rockW * 1.1) * detail);
    float rough = mix(0.92, 0.85, rockW);

    float vis = vColor.a;
    float shadow = sunShadow(p, Ng) * smoothstep(0.25, 0.6, vis);
    float contact = carContact(p);
    vec3 color = brdf(N, Vv, F.sunDir.xyz, albedo, rough, 0.0, F.sunColor.rgb * shadow);
    color += albedo * ambientLight(N, vis) * contact;
    color += localLights(p, N, Vv, albedo, rough, 0.0);
    outColor = vec4(applyFog(color, p), 1.0);
}
