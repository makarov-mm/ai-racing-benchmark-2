#version 450
// Exposure, bloom mix, lens flare, filmic tone curve. Output: display-encoded colour, luma in alpha.
layout(set = 0, binding = 0) uniform sampler2D uScene;
layout(set = 0, binding = 1) uniform sampler2D uBloom;
layout(set = 0, binding = 2) uniform sampler2D uAdapt;
layout(push_constant) uniform PC { vec4 p0; vec4 p1; vec4 p2; vec4 p3; vec4 p4; } pc;
layout(location = 0) in vec2 vUV;
layout(location = 0) out vec4 outColor;

vec3 curve(vec3 x) {   // rational filmic curve: toe, long linear part, soft shoulder
    const float a = 2.30, b = 0.092, c = 2.12, d = 0.62, e = 0.18;   // b: a gentle toe, shaded asphalt keeps its detail
    return clamp((x * (a * x + b)) / (x * (c * x + d) + e), 0.0, 1.0);
}
vec3 encodeSRGB(vec3 c) { return mix(c * 12.92, 1.055 * pow(c, vec3(1.0 / 2.4)) - 0.055, step(0.0031308, c)); }

vec3 lensFlare(vec2 uv, float vis) {
    vec2 sun = pc.p1.xy;
    float aspect = pc.p1.w;
    vec2 e = abs(sun - 0.5) * 2.0;
    vis *= 1.0 - smoothstep(0.9, 1.3, max(e.x, e.y));      // fades as the sun leaves the frame
    if (vis < 0.002) return vec3(0.0);
    vec2 d = (uv - sun) * vec2(aspect, 1.0);
    float r = length(d);
    vec3 c = vec3(1.0, 0.86, 0.62) * (0.11 * exp(-r * 9.0) + 0.016 * exp(-r * 2.2));     // soft halo (no veil over the whole frame)
    c += vec3(0.75, 0.6, 1.0) * 0.022 * (1.0 - smoothstep(0.0, 0.022, abs(r - 0.36)));    // faint ring
    c += vec3(0.55, 0.72, 1.0) * 0.07 * exp(-abs(d.y) * 110.0) * exp(-abs(d.x) * 2.4);    // horizontal streak
    vec2 axis = vec2(0.5) - sun;
    const float tpos[6] = float[6](0.42, 0.7, 1.0, 1.32, 1.7, 2.15);
    const float size[6] = float[6](0.030, 0.055, 0.018, 0.085, 0.045, 0.12);
    const vec3 tint[6] = vec3[6](vec3(0.9, 0.6, 0.3), vec3(0.4, 0.8, 0.6), vec3(1.0, 0.9, 0.7), vec3(0.4, 0.5, 1.0), vec3(0.9, 0.5, 0.7), vec3(0.5, 0.9, 0.9));
    const float gain[6] = float[6](0.020, 0.012, 0.024, 0.009, 0.012, 0.006);     // faint ghosts: they must never sit on the car as a visible disc
    for (int i = 0; i < 6; ++i) {
        vec2 gp = sun + axis * tpos[i];
        float gr = length((uv - gp) * vec2(aspect, 1.0)) / size[i];
        float disc = (1.0 - smoothstep(0.82, 1.0, gr)) * (0.45 + 0.55 * smoothstep(0.2, 1.0, gr));
        c += tint[i] * disc * gain[i];
    }
    return c * vis * pc.p2.x;
}

void main() {
    vec3 scene = texture(uScene, vUV).rgb;
    vec3 bloom = texture(uBloom, vUV).rgb * pc.p3.x;   // sum of the pyramid levels -> average
    vec2 adapt = texelFetch(uAdapt, ivec2(0), 0).rg;
    float exposure = clamp(pc.p0.y / max(adapt.r, 1e-3), pc.p0.z, pc.p0.w);
    vec3 c = mix(scene, bloom, pc.p0.x) * exposure;
    c += lensFlare(vUV, adapt.g * pc.p1.z);
    // gentle vignette
    vec2 q = vUV - 0.5;
    c *= 1.0 - pc.p2.z * dot(q, q);
    vec3 m = curve(c);
    float l = dot(m, vec3(0.2126, 0.7152, 0.0722));
    m = mix(vec3(l), m, 1.06);                         // a touch of saturation back after the curve
    vec3 enc = encodeSRGB(clamp(m, 0.0, 1.0));
    outColor = vec4(enc, dot(enc, vec3(0.299, 0.587, 0.114)));
}
