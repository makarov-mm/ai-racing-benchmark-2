#version 450
// 1x1 target, ping-ponged every frame: R = eye-adapted scene luminance, G = smoothed visibility of the sun
// (for the lens flare). Everything stays on the GPU - no depth read-back on the CPU.
layout(set = 0, binding = 0) uniform sampler2D uSmall;    // smallest bloom level = blurred scene
layout(set = 0, binding = 1) uniform sampler2D uDepth;    // scene depth (reversed: 0 = sky)
layout(set = 0, binding = 2) uniform sampler2D uPrev;     // previous adaptation state
layout(push_constant) uniform PC { vec4 p0; vec4 p1; vec4 p2; vec4 p3; vec4 p4; } pc;
layout(location = 0) in vec2 vUV;
layout(location = 0) out vec4 outColor;

void main() {
    float dt = pc.p0.x;
    vec2 sun = pc.p0.yz;
    float inFront = pc.p0.w, aspect = pc.p1.x;
    // --- log-average luminance, centre weighted
    float sum = 0.0, wsum = 0.0;
    for (int y = 0; y < 5; ++y)
        for (int x = 0; x < 7; ++x) {
            vec2 uv = (vec2(x, y) + 0.5) / vec2(7.0, 5.0);
            float w = (1.0 - 0.6 * length((uv - vec2(0.5, 0.62)) * vec2(1.2, 1.5))) * mix(0.30, 1.0, smoothstep(0.15, 0.55, uv.y));
            vec3 c = textureLod(uSmall, uv, 0.0).rgb;
            sum += log(max(dot(c, vec3(0.2126, 0.7152, 0.0722)), 1e-4)) * w;
            wsum += w;
        }
    float lum = exp(sum / wsum);
    // --- sun visibility: depth samples on and around the sun disc
    float vis = 0.0;
    const int N = 16;
    for (int i = 0; i < N; ++i) {
        float a = 6.2831853 * (float(i) + 0.5) / float(N) * 2.618;
        float r = 0.011 * sqrt((float(i) + 0.5) / float(N));
        vec2 uv = sun + vec2(cos(a) / aspect, sin(a)) * r;
        float inside = step(0.0, uv.x) * step(uv.x, 1.0) * step(0.0, uv.y) * step(uv.y, 1.0);
        float sky = step(textureLod(uDepth, clamp(uv, 0.0, 1.0), 0.0).r, 1e-7);
        vis += mix(1.0, sky, inside);   // samples outside the frame do not occlude; the edge fade handles them
    }
    vis = vis / float(N) * inFront;
    vec2 prev = texelFetch(uPrev, ivec2(0), 0).rg;
    if (pc.p1.w > 0.5) prev = vec2(lum, vis);          // first frame / teleport: no history
    float rate = lum > prev.r ? pc.p1.y : pc.p1.z;     // adapting to bright is faster than to dark
    float outLum = prev.r + (lum - prev.r) * (1.0 - exp(-dt * rate));
    float outVis = prev.g + (vis - prev.g) * (1.0 - exp(-dt * 9.0));
    outColor = vec4(outLum, outVis, 0.0, 1.0);
}
