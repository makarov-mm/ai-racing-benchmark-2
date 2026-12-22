// Material of the terrain and rock walls: grass, needle litter, limestone and beach by slope, height and noise.
#ifndef TERRAIN_SURFACE_GLSL
#define TERRAIN_SURFACE_GLSL

#include "lighting.glsl"

struct Sample {
    vec3 albedo;
    float roughness;
    vec3 normal;
    float height;
    float ao;
};

// tile is the size of the texture repeat in metres.
Sample planar(float layer, vec2 meters, float tile, vec3 n, float strength) {
    vec2 uv = meters / tile;
    vec4 a = PICK(albedoMaps, vec3(uv, layer), tile), m = PICK(normalMaps, vec3(uv, layer), tile);
    vec2 slope = (m.xy * 2.0 - 1.0) * strength;
    return Sample(a.rgb, a.a, normalize(n + vec3(slope.x, 0.0, slope.y)), m.z, m.w);
}
Sample triplanar(float layer, vec3 meters, float tile, vec3 n, float strength) {
    vec3 p = meters / tile;
    vec3 w = pow(abs(n), vec3(5.0));
    w /= w.x + w.y + w.z;
    vec4 ax = PICK(albedoMaps, vec3(p.zy, layer), tile), ay = PICK(albedoMaps, vec3(p.xz, layer), tile), az = PICK(albedoMaps, vec3(p.xy, layer), tile);
    vec4 a = ax * w.x + ay * w.y + az * w.z;
#ifdef LITE
    return Sample(a.rgb, a.a, n, 0.5, 1.0);
#else
    vec4 mx = texture(normalMaps, vec3(p.zy, layer)), my = texture(normalMaps, vec3(p.xz, layer)), mz = texture(normalMaps, vec3(p.xy, layer));
    vec2 sx = (mx.xy * 2.0 - 1.0) * strength, sy = (my.xy * 2.0 - 1.0) * strength, sz = (mz.xy * 2.0 - 1.0) * strength;
    vec3 bent = n + w.x * vec3(0.0, sx.y, sx.x) + w.y * vec3(sy.x, 0.0, sy.y) + w.z * vec3(sz.x, sz.y, 0.0);
    return Sample(a.rgb, a.a, normalize(bent), mx.z * w.x + my.z * w.y + mz.z * w.z, mx.w * w.x + my.w * w.y + mz.w * w.z);
#endif
}
Sample blend(Sample a, Sample b, float t) {
    return Sample(mix(a.albedo, b.albedo, t), mix(a.roughness, b.roughness, t), normalize(mix(a.normal, b.normal, t)), mix(a.height, b.height, t), mix(a.ao, b.ao, t));
}

// cover holds the forest density and the road proximity, color the vertex shading, the distant sun, the sky and the tendency to rock; far is the distance to the eye.
Surface terrainSurface(vec3 world, vec3 n, vec2 cover, vec4 color, float far) {
    vec2 p = world.xz;
    vec4 macro = PICK(noiseMap, p / 170.0, 170.0), middle = PICK(noiseMap, p / 37.0 + 0.31, 37.0), wide = PICK(noiseMap, p / 900.0 + 0.7, 900.0);

    Sample turf = planar(LAYER_GRASS, p, 2.1, n, 1.0);
    // The near tile fades with distance, the far one keeps the pattern of the slopes.
    vec4 broad = PICK(albedoMaps, vec3(p / 23.0, LAYER_GRASS), 23.0);
    turf.albedo = mix(turf.albedo, broad.rgb, 0.35 + 0.4 * smoothstep(30.0, 160.0, far));
    vec3 season = mix(vec3(1.30, 1.10, 0.80), vec3(0.62, 0.92, 0.55), smoothstep(0.35, 0.65, macro.r * 0.6 + wide.g * 0.4));
    turf.albedo *= season * (0.75 + 0.5 * middle.b);

    Sample litter = planar(LAYER_SOIL, p, 2.4, n, 1.0);
    litter.albedo *= 0.8 + 0.4 * middle.r;
    float forest = saturate(cover.x);
    Sample ground = blend(turf, litter, smoothstep(0.30, 0.62, forest * 0.75 + (middle.g - 0.5) * 0.7 + 0.12));
    // At a distance a dark forest tone replaces crowns that are no longer drawn.
    ground.albedo = mix(ground.albedo, vec3(0.030, 0.046, 0.021) * (0.7 + 0.7 * middle.a), 0.75 * forest * smoothstep(500.0, 1300.0, far));

    float slope = 1.0 - n.y;
    float rockiness = smoothstep(0.24, 0.40, slope + color.a + (middle.a - 0.5) * 0.22 + (macro.b - 0.5) * 0.12);
    if (rockiness > 0.0) {
        Sample cliff = triplanar(LAYER_ROCK, world, 4.6, n, 1.35);
        vec4 large = PICK(albedoMaps, vec3((abs(n.x) > abs(n.z) ? world.zy : world.xy) / 31.0, LAYER_ROCK), 31.0);
        cliff.albedo = mix(cliff.albedo, large.rgb, 0.45) * (0.75 + 0.5 * macro.a);
        // Streaks, lichen and grass on the ledges.
        cliff.albedo *= mix(vec3(1.0), vec3(0.80, 0.68, 0.52), smoothstep(0.55, 0.75, middle.r) * 0.55);
        cliff.albedo = mix(cliff.albedo, vec3(0.085, 0.105, 0.045), smoothstep(0.52, 0.80, n.y + (middle.g - 0.5) * 0.5) * 0.55);
        float t = smoothstep(0.35, 0.65, rockiness + (cliff.height - ground.height) * 0.35 * (1.0 - abs(rockiness * 2.0 - 1.0)));
        ground = blend(ground, cliff, t);
    }
    float shore = smoothstep(3.4, 1.4, world.y + (middle.b - 0.5) * 2.4) * smoothstep(0.42, 0.25, slope);
    if (shore > 0.0) {
        Sample beach = planar(LAYER_SAND, p, 2.6, n, 1.0);
        // The wet edge is darker and smoother.
        float wetLine = smoothstep(0.75, 0.10, world.y);
        beach.albedo *= mix(1.0, 0.45, wetLine);
        beach.roughness = mix(beach.roughness, 0.35, wetLine);
        ground = blend(ground, beach, shore);
    }
    ground.albedo = mix(ground.albedo, PICK(albedoMaps, vec3(p / 1.5, LAYER_GRAVEL), 1.5).rgb * 0.8, cover.y * 0.6);

    Surface s = makeSurface(ground.albedo, ground.roughness, ground.normal);
    s.geometricNormal = n;
    s.ambient = color.r * ground.ao;
    s.sky = color.b;
    s.wrap = 0.10 * (1.0 - rockiness);
    s.gloss = mix(0.22, 0.45, rockiness);
    return s;
}

#endif
