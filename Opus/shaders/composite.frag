#version 460
// Exposure, bloom, lens flares, tone compression and conversion to sRGB.
#extension GL_GOOGLE_include_directive : require
#include "scene.glsl"

layout(set = 1, binding = 0) uniform sampler2D hdrMap;
layout(set = 1, binding = 1) uniform sampler2D bloomMap;
layout(set = 1, binding = 2) uniform sampler2D wideMap;  // the frame at 1/32 of its size: brightness of the surroundings
layout(location = 0) in vec2 uv;
layout(location = 0) out vec4 outColor;

vec3 filmic(vec3 x) {
    // Rational curve: a soft toe for the tyres, a long shoulder for the clouds; 0.18 stays in place.
    return clamp(x * (2.05 * x + 0.055) / (x * (1.98 * x + 0.66) + 0.125), 0.0, 1.0);
}

float ghost(vec2 p, vec2 center, float radius, float softness) { return smoothstep(radius, radius * softness, length(p - center)); }

vec3 lensFlare(float aspect) {
    float power = exposure.y * frame.effects.z;
    if (power < 0.002) return vec3(0.0);
    vec2 p = (uv - 0.5) * vec2(aspect, 1.0), sun = (exposure.zw - 0.5) * vec2(aspect, 1.0);
    vec2 d = p - sun;
    float r = length(d), angle = atan(d.y, d.x);
    vec3 warm = normalize(frame.sunColor.rgb + 0.3);
    vec3 sum = warm * (0.055 * exp(-r * 4.2) + 0.32 * exp(-r * 17.0));
    // Aperture rays of different length.
    float rays = pow(0.5 + 0.5 * cos(angle * 7.0 + 0.6), 26.0) + 0.6 * pow(0.5 + 0.5 * cos(angle * 7.0 + 2.9), 40.0);
    sum += warm * rays * exp(-r * 9.0) * 0.16;
    // Faint reflections between the lenses along the axis from the sun to the frame centre.
    const vec4 ghosts[6] = vec4[6](vec4(0.55, 0.030, 0.25, 0.60), vec4(0.92, 0.055, 0.70, 0.30), vec4(1.32, 0.022, 0.20, 0.75), vec4(1.55, 0.095, 0.82, 0.22),
                                   vec4(1.86, 0.045, 0.50, 0.40), vec4(2.25, 0.140, 0.88, 0.16));
    const vec3 tints[6] = vec3[6](vec3(1.0, 0.72, 0.42), vec3(0.42, 0.85, 0.75), vec3(1.0, 0.55, 0.40), vec3(0.45, 0.62, 1.0), vec3(0.75, 0.95, 0.50), vec3(0.65, 0.50, 1.0));
    for (int i = 0; i < 6; ++i) {
        vec2 center = sun * (1.0 - ghosts[i].x);
        sum += tints[i] * ghost(p, center, ghosts[i].y, ghosts[i].z) * ghosts[i].w * 0.045;
    }
    float halo = exp(-sq((length(p + sun * 0.25) - 0.42) * 22.0));
    sum += mix(vec3(1.0, 0.45, 0.25), vec3(0.35, 0.6, 1.0), smoothstep(0.38, 0.46, length(p + sun * 0.25))) * halo * 0.012;
    return sum * power;
}

vec3 encodeSrgb(vec3 c) { return mix(c * 12.92, 1.055 * pow(max(c, 0.0), vec3(1.0 / 2.4)) - 0.055, step(0.0031308, c)); }

// While the eye is adapted to the dark gallery, daylight beyond the portal is exposed shorter: the road out there keeps its paint and texture.
// Dark walls next to the opening are left alone, so no halo appears around it. In the open, where the exposure stays below 1, nothing changes.
float portalShade(vec3 color) {
    const vec3 weights = vec3(0.2126, 0.7152, 0.0722);
    float adapted = smoothstep(1.2, 2.0, exposure.x);
    float around = dot(textureLod(wideMap, uv, 0.0).rgb, weights) * exposure.x, own = dot(color, weights);
    float stops = max(log2(max(max(around, own * 0.5), 1e-3) / 0.36), 0.0);
    return exp2(-stops * adapted * smoothstep(0.25, 1.2, own));
}

void main() {
    float aspect = view.viewport.x * view.viewport.w;
    vec3 color = textureLod(hdrMap, uv, 0.0).rgb;
    vec3 glow = textureLod(bloomMap, uv, 0.0).rgb;
    color = mix(color, glow, 0.045) * exposure.x;
    color *= portalShade(color);
    color += lensFlare(aspect);
    vec2 q = uv - 0.5;
    color *= 1.0 - 0.28 * smoothstep(0.35, 1.05, dot(q, q) * 2.4);

    // Per-channel compression bleaches the lights, compression by luminance keeps the hue; use a mix.
    float luminance = dot(color, vec3(0.2126, 0.7152, 0.0722));
    vec3 perChannel = filmic(color);
    vec3 byLuminance = color * (filmic(vec3(luminance)).x / max(luminance, 1e-4));
    color = mix(perChannel, min(byLuminance, 1.0), 0.28);
    float grey = dot(color, vec3(0.2126, 0.7152, 0.0722));
    color = max(mix(vec3(grey), color, 1.09), 0.0);
    // Cool shadows and warm lights.
    color = mix(color * vec3(0.955, 0.995, 1.05), color * vec3(1.018, 1.0, 0.972), smoothstep(0.02, 0.55, grey));

    vec3 encoded = encodeSrgb(clamp(color, 0.0, 1.0));
    encoded += (hash12(gl_FragCoord.xy + fract(frame.sunColor.w) * 61.0) - 0.5) / 255.0;  // dithering against banding in the sky
    outColor = vec4(encoded, dot(encoded, vec3(0.299, 0.587, 0.114)));
}
