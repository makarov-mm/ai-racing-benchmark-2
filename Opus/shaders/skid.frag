#version 460
#extension GL_GOOGLE_include_directive : require
#include "scene.glsl"

layout(location = 0) in vec4 inData;
layout(location = 1) flat in int inKind;
layout(location = 2) in vec3 inWorld;
layout(location = 0) out vec4 outMarks;    // rubber, wet print, churned water
layout(location = 1) out vec2 outRipple;   // slope of the water surface along x and z

const float PRINT_LIFE = 16.0, WAKE_LIFE = 2.2;
const float WAKE_HALF_WIDTH = 0.70;  // m

void main() {
    float along = inData.x, across = inData.y, strength = inData.z, age = inData.w;
    float blur = max(fwidth(across), 0.02);
    float edge = 1.0 - smoothstep(0.80 - blur, 1.0, abs(across));
    outMarks = vec4(0.0);
    outRipple = vec2(0.0);

    if (inKind == 2) {
        // Two wave trains run away from the path of the tyre and die out; the water between them is churned for a moment.
        float x = abs(across) * WAKE_HALF_WIDTH, front = 0.13 + 0.25 * age;
        const float wave = 0.075;  // m
        float decay = exp(-1.9 * age) * smoothstep(WAKE_LIFE, WAKE_LIFE * 0.7, age);
        float crest = exp(-sq((x - front + 0.05) / 0.085)) * smoothstep(WAKE_HALF_WIDTH, WAKE_HALF_WIDTH * 0.85, x);
        float resolved = smoothstep(0.55, 0.20, blur * WAKE_HALF_WIDTH / wave);
        float slope = cos((x - front) * 2.0 * PI / wave) * crest * decay * strength * 0.16 * resolved;
        // World direction in which the strip coordinate grows.
        vec2 px = dFdx(inWorld.xz), py = dFdy(inWorld.xz);
        vec2 da = vec2(dFdx(across), dFdy(across));
        vec2 g = vec2(da.x * py.y - da.y * px.y, da.y * px.x - da.x * py.x) * sign(px.x * py.y - px.y * py.x);
        outRipple = normalize(g + vec2(1e-9, 0.0)) * sign(across) * slope;
        float bubbles = texture(noiseMap, vec2(along * 0.9, x * 1.7)).r;
        outMarks.b = strength * exp(-3.2 * age) * smoothstep(0.24, 0.10, x) * smoothstep(0.25, 0.7, bubbles + 0.25) + 0.35 * crest * decay * strength * (1.0 - resolved);
        return;
    }

    // Longitudinal tread grooves and patches of intermittent contact.
    float grooves = 0.80 + 0.20 * smoothstep(-0.2, 0.5, cos(across * 11.0)) * smoothstep(0.4, 0.1, blur) + 0.2 * smoothstep(0.1, 0.4, blur);
    vec4 n = texture(noiseMap, vec2(along * 0.31, across * 0.22 + 0.13)), broad = texture(noiseMap, vec2(along * 0.045, 0.37));
    if (inKind == 1) {
        // A wet print dries in patches: thin places first, the middle of the tread last.
        float left = 1.0 - age / PRINT_LIFE;
        float water = strength * grooves * mix(0.75, 1.10, n.r) * mix(0.85, 1.1, broad.g);
        outMarks.g = edge * smoothstep(0.0, 0.30, water - (1.0 - left) * (0.55 + 0.75 * n.g)) * smoothstep(0.0, 0.35, strength);
        return;
    }
    float grain = mix(0.55, 1.15, n.r) * mix(0.70, 1.15, broad.g);
    outMarks.r = saturate(strength * edge * grooves * grain * 1.35);
}
