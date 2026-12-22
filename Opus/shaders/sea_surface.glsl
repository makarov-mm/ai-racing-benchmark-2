// Sea: Fresnel reflection of the sky, sun glitter, turquoise shallows and foam at the shore.
#ifndef SEA_SURFACE_GLSL
#define SEA_SURFACE_GLSL

#include "lighting.glsl"

vec2 slopeAt(vec2 p, float size, vec2 drift, float strength) {
    return (PICK(normalMaps, vec3(p / size + drift * frame.sunColor.w, LAYER_WATER), size).xy * 2.0 - 1.0) * strength;
}

// far is the length of the path to the eye.
vec3 seaRadiance(vec3 world, vec3 v, float far) {
    vec2 p = world.xz;

    vec2 slope = slopeAt(p, 61.0, vec2(0.012, 0.005), 0.50) + slopeAt(p.yx + 17.0, 23.0, vec2(-0.014, 0.022), 0.42);
#ifndef LITE
    slope += slopeAt(p + 5.0, 8.3, vec2(0.05, -0.034), 0.30) + slopeAt(p.yx, 3.1, vec2(-0.085, 0.06), 0.20);
#endif
    slope *= 0.42;
    vec3 n = normalize(vec3(-slope.x, 1.0, -slope.y));
    // Slopes lost in the mip levels turn into roughness: the glitter widens towards the horizon.
    float roughness = mix(0.10, 0.34, smoothstep(15.0, 900.0, far));

    vec2 uv = p / 4096.0 + 0.5;
    float depth = 40.0;
    if (all(greaterThan(uv, vec2(0.0))) && all(lessThan(uv, vec2(1.0)))) depth = max(-PICK(heightMap, uv, 4096.0).r, 0.0);

    float nv = clamp(dot(n, v), 0.02, 1.0);
    float f = 0.02 + 0.98 * pow(1.0 - nv, 5.0);
    f = mix(f, 0.02 + 0.55 * pow(1.0 - saturate(v.y), 5.0), smoothstep(200.0, 2500.0, far));  // the front slopes of waves are visible at the horizon
    vec3 r = reflect(-v, n);
    r.y = abs(r.y);
    vec3 reflected = skySpecular(normalize(r + vec3(0.0, 0.03, 0.0)), roughness * 0.6);

    float shadow = sunShadow(world, vec3(0.0, 1.0, 0.0));
    vec3 l = frame.sunDirection.xyz, h = normalize(l + v);
    float a = roughness * roughness;
    float nl = max(dot(n, l), 0.0);
    float glitter = distributionGGX(max(dot(n, h), 0.0), a) * visibilitySmith(max(nl, 0.05), nv, a) * nl * fresnelSchlick(0.02, dot(v, h));

    vec3 daylight = skyIrradiance(vec3(0.0, 1.0, 0.0)) + frame.sunColor.rgb * l.y * 0.30 * shadow;
    vec3 through = exp(-depth * vec3(0.42, 0.115, 0.095));
    vec3 bed = vec3(0.34, 0.31, 0.23);
    vec3 body = daylight * mix(vec3(0.006, 0.040, 0.058), bed * vec3(0.55, 0.95, 0.90), through);

    vec3 color = body * (1.0 - f) + reflected * f + frame.sunColor.rgb * shadow * min(glitter, 30.0);

    // Foam: bands of surf at the shore and rare whitecaps on open water.
    vec4 foamNoise = PICK(noiseMap, p / 9.0 + frame.sunColor.w * vec2(0.010, 0.006), 9.0), fine = PICK(noiseMap, p / 2.3 - frame.sunColor.w * 0.014, 2.3);
    float surge = sin(depth * 3.6 + frame.sunColor.w * 0.85 + foamNoise.g * 5.0) * 0.5 + 0.5;
    float foam = smoothstep(1.7, 0.0, depth) * smoothstep(0.42, 0.75, surge * 0.55 + foamNoise.r * 0.55 + smoothstep(0.35, 0.0, depth) * 0.5);
    foam = max(foam * smoothstep(0.30, 0.62, fine.b + 0.15), smoothstep(0.74, 0.86, foamNoise.a * 0.6 + fine.r * 0.5) * 0.35 * smoothstep(6.0, 14.0, depth));
    return mix(color, vec3(0.80, 0.82, 0.82) * daylight, saturate(foam));
}

#endif
