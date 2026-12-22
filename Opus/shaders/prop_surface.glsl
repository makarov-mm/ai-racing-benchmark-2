// Material of buildings, barriers, signs and trunks: a table indexed by the vertex colour alpha.
#ifndef PROP_SURFACE_GLSL
#define PROP_SURFACE_GLSL

#include "lighting.glsl"

const uint PROP_TRIPLANAR = 1u, PROP_ATLAS = 2u, PROP_CUTOUT = 4u, PROP_BLINK = 8u, PROP_START = 16u;  // MaterialFlags in src/world/materials.hpp

// n already faces the viewer; ao is the vertex occlusion, negative inside the gallery; atlasTile is the size of the sign atlas in metres.
Surface propSurface(vec4 color, vec3 world, vec3 n, vec2 meshUv, float vertexAo, float atlasTile) {
    Material m = materials[int(color.a * 255.0 + 0.5)];
    uint flags = uint(m.emissive.w + 0.5);
    vec3 tint = color.rgb * color.rgb;  // the vertex colour is stored with a gamma of about 2
    float startStep = tint.r * 4.0;
    if ((flags & PROP_START) != 0u) tint = vec3(1.0);
    vec3 albedo;
    float roughness, ao = 1.0;
    vec3 normal = n;

    if ((flags & PROP_ATLAS) != 0u) {
        vec4 sheet = PICK(signMap, meshUv, atlasTile);
#if defined(LITE) && !defined(TRACED)
        if ((flags & PROP_CUTOUT) != 0u && sheet.a < 0.5) discard;  // the main pass already has the cut-out in its depth
#endif
        albedo = sheet.rgb * m.tint.rgb * tint;
        roughness = m.tint.w;
    } else if ((flags & PROP_TRIPLANAR) != 0u) {
        vec3 w = pow(abs(n), vec3(6.0));
        w /= w.x + w.y + w.z;
        vec3 p = world * m.surface.y;
        float tile = 1.0 / m.surface.y;
        vec4 a = PICK(albedoMaps, vec3(p.zy, m.surface.x), tile) * w.x + PICK(albedoMaps, vec3(p.xz, m.surface.x), tile) * w.y + PICK(albedoMaps, vec3(p.xy, m.surface.x), tile) * w.z;
        albedo = a.rgb * m.tint.rgb * tint;
        roughness = a.a * m.tint.w;
#ifndef LITE
        vec4 mx = texture(normalMaps, vec3(p.zy, m.surface.x)), my = texture(normalMaps, vec3(p.xz, m.surface.x)), mz = texture(normalMaps, vec3(p.xy, m.surface.x));
        vec2 sx = (mx.xy * 2.0 - 1.0) * m.surface.w, sy = (my.xy * 2.0 - 1.0) * m.surface.w, sz = (mz.xy * 2.0 - 1.0) * m.surface.w;
        normal = normalize(n + w.x * vec3(0.0, sx.y, sx.x) + w.y * vec3(sy.x, 0.0, sy.y) + w.z * vec3(sz.x, sz.y, 0.0));
        ao = mx.w * w.x + my.w * w.y + mz.w * w.z;
#endif
    } else {
        vec2 uv = meshUv * m.surface.y;
        vec4 a = PICK(albedoMaps, vec3(uv, m.surface.x), 1.0 / m.surface.y);
        albedo = a.rgb * m.tint.rgb * tint;
        roughness = a.a * m.tint.w;
#ifndef LITE
        vec4 t = texture(normalMaps, vec3(uv, m.surface.x));
        normal = normalize(tangentFrame(n, world, uv) * decodeNormal(t, m.surface.w));
        ao = t.w;
#endif
    }
    // Years of rain and dust darken the bottom and the top edges.
    vec4 grime = PICK(noiseMap, vec2(world.x + world.z, world.y * 1.7) / 6.3, 6.3);
    albedo *= 0.80 + 0.36 * grime.r;

    Surface s = makeSurface(albedo, clamp(roughness, 0.04, 1.0), normal);
    s.metallic = m.surface.z;
    s.geometricNormal = n;
    s.ambient = ao * vertexAo;
    s.sky = vertexAo < 0.0 ? 0.0 : 1.0;
    s.ambient = abs(s.ambient);
#ifndef LITE
    s.roughness = antialiasRoughness(s.roughness, normal);
#endif
    float blink = (flags & PROP_BLINK) != 0u ? smoothstep(0.35, 0.5, abs(fract(frame.sunColor.w * 0.8 + world.x * 0.013) - 0.5) * 2.0) : 1.0;
    s.emissive = m.emissive.rgb * tint * blink;
    if ((flags & PROP_START) != 0u) s.emissive = frame.effects.w < 0.0 ? vec3(0.12, 4.6, 1.3) : startStep < frame.effects.w + 0.5 ? m.emissive.rgb : vec3(0.0);
    return s;
}

#endif
