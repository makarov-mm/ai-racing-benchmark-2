// Material of needles, leaves and grass: two-sided lighting, translucency against the sun.
#ifndef FOLIAGE_SURFACE_GLSL
#define FOLIAGE_SURFACE_GLSL

#include "lighting.glsl"

// leaf and detail come from the foliage atlas, shade holds the crown shading, the tint of the plant and the visible sky.
Surface foliageSurface(vec3 leaf, vec4 detail, vec3 n, vec3 v, vec3 shade, float layer) {
    vec3 facing = dot(n, v) < 0.0 ? normalize(n + v * (0.05 - dot(n, v)) * 0.6) : n;
    vec3 normal = normalize(facing + (detail.x * 2.0 - 1.0) * 0.45 * normalize(cross(vec3(0.0, 1.0, 0.0), facing) + 1e-4) + vec3(0.0, (detail.y * 2.0 - 1.0) * 0.35, 0.0));

    vec3 tint = mix(vec3(0.76, 0.86, 0.80), vec3(1.16, 1.00, 0.80), shade.y);
    vec3 albedo = leaf * tint;
    albedo = mix(vec3(dot(albedo, vec3(0.30, 0.59, 0.11))), albedo, 0.84);  // needles and maquis are bluish grey, not emerald
    Surface s = makeSurface(albedo, 0.62, normal);
    s.geometricNormal = facing;
    s.ambient = shade.x * detail.w;
    s.sky = shade.z;
    s.wrap = 0.35;
    s.gloss = layer > 4.5 ? 0.02 : 0.10;  // grass normals point up by convention: a specular highlight against the sun would be false
    s.transmission = albedo * vec3(0.95, 1.10, 0.45) * detail.z * shade.x;
    return s;
}

#endif
