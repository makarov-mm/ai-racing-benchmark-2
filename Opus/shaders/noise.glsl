// Noise for material generation. All variants are seamless with an integer period and deterministic.
#ifndef NOISE_GLSL
#define NOISE_GLSL

uint hash(uint v) {
    v ^= v >> 16; v *= 0x7feb352dU;
    v ^= v >> 15; v *= 0x846ca68bU;
    v ^= v >> 16;
    return v;
}
uint hash(ivec2 p, uint seed) { return hash(uint(p.x) * 0x9e3779b1U ^ hash(uint(p.y) * 0x85ebca77U ^ seed)); }
float unit(uint h) { return float(h >> 8) * (1.0 / 16777216.0); }
vec2 unit2(uint h) { return vec2(unit(h), unit(hash(h + 0x6b43a9b5U))); }

ivec2 wrapCell(ivec2 c, int period) { return ((c % period) + period) % period; }

float gradientNoise(vec2 p, int period, uint seed) {
    ivec2 i = ivec2(floor(p));
    vec2 f = p - vec2(i);
    vec2 u = f * f * f * (f * (f * 6.0 - 15.0) + 10.0);
    float v[4];
    for (int k = 0; k < 4; ++k) {
        ivec2 o = ivec2(k & 1, k >> 1);
        float a = unit(hash(wrapCell(i + o, period), seed)) * 6.2831853;
        v[k] = dot(vec2(cos(a), sin(a)), f - vec2(o));
    }
    return mix(mix(v[0], v[1], u.x), mix(v[2], v[3], u.x), u.y) * 1.414;
}

float fbm(vec2 p, int period, int octaves, float gain, uint seed) {
    float sum = 0.0, amplitude = 0.5;
    for (int i = 0; i < octaves; ++i) {
        sum += amplitude * gradientNoise(p, period, seed + uint(i) * 7919U);
        p *= 2.0;
        period *= 2;
        amplitude *= gain;
    }
    return sum;
}

float ridged(vec2 p, int period, int octaves, uint seed) {
    float sum = 0.0, amplitude = 0.5, previous = 1.0;
    for (int i = 0; i < octaves; ++i) {
        float n = 1.0 - abs(gradientNoise(p, period, seed + uint(i) * 6151U));
        n *= n;
        sum += n * amplitude * previous;
        previous = n;
        p *= 2.0;
        period *= 2;
        amplitude *= 0.5;
    }
    return sum;
}

// x is the distance to the nearest point, y to the second one, z a random cell number, w the distance to the cell border.
vec4 voronoi(vec2 p, int period, float jitter, uint seed) {
    ivec2 i = ivec2(floor(p));
    vec2 f = p - vec2(i);
    float d1 = 8.0, d2 = 8.0, id = 0.0;
    vec2 nearest = vec2(0.0);
    for (int y = -1; y <= 1; ++y)
        for (int x = -1; x <= 1; ++x) {
            ivec2 o = ivec2(x, y);
            uint h = hash(wrapCell(i + o, period), seed);
            vec2 r = vec2(o) + 0.5 + (unit2(h) - 0.5) * jitter - f;
            float d = dot(r, r);
            if (d < d1) {
                d2 = d1;
                d1 = d;
                nearest = r;
                id = unit(hash(h ^ 0x51ed270bU));
            } else if (d < d2) d2 = d;
        }
    float edge = 8.0;
    for (int y = -2; y <= 2; ++y)
        for (int x = -2; x <= 2; ++x) {
            ivec2 o = ivec2(x, y);
            uint h = hash(wrapCell(i + o, period), seed);
            vec2 r = vec2(o) + 0.5 + (unit2(h) - 0.5) * jitter - f;
            vec2 between = r - nearest;
            if (dot(between, between) > 1e-5) edge = min(edge, dot(0.5 * (nearest + r), normalize(between)));
        }
    return vec4(sqrt(d1), sqrt(d2), id, edge);
}

#endif
