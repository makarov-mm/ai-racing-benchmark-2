// Reflections of the surroundings on cars and water. The ray-traced buffer replaces the cube maps and the mirrored view completely.
#ifndef REFLECTION_GLSL
#define REFLECTION_GLSL

#include "lighting.glsl"

int carIndex() { return int(push.params.w + 0.5); }

int majorFace(vec3 d) {
    vec3 a = abs(d);
    if (a.x >= a.y && a.x >= a.z) return d.x > 0.0 ? 0 : 1;
    if (a.y >= a.z) return d.y > 0.0 ? 2 : 3;
    return d.z > 0.0 ? 4 : 5;
}

// Parallax-corrected cube map: the faces were captured from different points, yet a nearby arch slides over the roof continuously.
vec3 probeReflection(vec3 p, vec3 r, float roughness) {
    int car = carIndex();
    float level = cubeLevel(roughness, float(textureQueryLevels(probeMaps[car])));
    vec3 d = r;
    float t = textureLod(probeMaps[car], d, level).a;
    for (int i = 0; i < 2; ++i) {
        vec3 origin = frame.cars[car].probePositions[majorFace(d)].xyz;
        d = normalize(p + r * t - origin);
        vec3 hit = origin + d * textureLod(probeMaps[car], d, level).a;
        t = clamp(dot(hit - p, r), 0.3, 4000.0);
    }
    d = normalize(p + r * t - frame.cars[car].probePositions[majorFace(d)].xyz);
    return textureLod(probeMaps[car], d, level).rgb;
}

// Lookup in the traced buffer, whose resolution may be lower than that of the picture. Neighbours count only when they lie on
// the same surface: their depth and normal must agree. radius in texels is 1.25 for water, which has to stay sharp, and 1.5 for lacquer.
// The result is w = 0 when no traced point belongs to this surface.
vec4 tracedReflection(vec3 position, vec3 normal, float radius) {
    ivec2 size = textureSize(tracedMap, 0);
    vec2 p = gl_FragCoord.xy * view.viewport.zw * vec2(size);
    float depth = dot(position - view.cameraPosition.xyz, view.cameraForward.xyz);
    ivec2 first = ivec2(floor(p - radius + 0.5));
    int n = int(2.0 * radius + 0.5);
    vec4 sum = vec4(0.0);
    for (int i = 0; i < n * n; ++i) {
        ivec2 texel = first + ivec2(i % n, i / n);
        vec2 g = max(1.0 - abs(vec2(texel) + 0.5 - p) / radius, 0.0);
        texel = clamp(texel, ivec2(0), size - 1);
        vec4 guide = texelFetch(tracedGuide, texel, 0);
        if (guide.w <= 0.0) continue;
        // On edges narrower than a pixel no normal matches: then the neighbours on the same depth decide.
        float same = pow(saturate(dot(guide.xyz, normal)), 48.0) + 0.004;
        sum += vec4(texelFetch(tracedMap, texel, 0).rgb, 1.0) * (g.x * g.y + 1e-3) * exp(-abs(guide.w - depth) / (0.012 * depth + 0.02)) * same;
    }
    return sum.w > 1e-6 ? vec4(sum.rgb / sum.w, 1.0) : vec4(0.0);
}

// One blurred level through a cubic B-spline, four lookups for sixteen texels. Bilinear magnification would draw every bright lamp as a square.
vec4 tracedLevel(int level) {
    vec2 size = vec2(textureSize(tracedMap, level)), p = gl_FragCoord.xy * view.viewport.zw * size - 0.5, f = fract(p), base = floor(p) + 0.5;
    vec2 w0 = (1.0 - f) * (1.0 - f) * (1.0 - f) / 6.0, w3 = f * f * f / 6.0, w1 = 2.0 / 3.0 + f * f * (0.5 * f - 1.0), near = w0 + w1, next = 1.0 - near;
    vec2 a = (base - 1.0 + w1 / near) / size, b = (base + 1.0 + w3 / next) / size;
    return near.y * (near.x * textureLod(tracedMap, a, level) + next.x * textureLod(tracedMap, vec2(b.x, a.y), level)) +
           next.y * (near.x * textureLod(tracedMap, vec2(a.x, b.y), level) + next.x * textureLod(tracedMap, b, level));
}

// Broad lobe of a rough base coat: blurred levels of the same buffer, which contain only the points of car bodies.
vec4 tracedBlur(float level) {
    int first = int(level);
    vec4 c = mix(tracedLevel(first), tracedLevel(min(first + 1, textureQueryLevels(tracedMap) - 1)), fract(level));
    return c.a > 0.02 ? vec4(c.rgb / c.a, saturate(c.a * 4.0)) : vec4(0.0);
}

#endif
