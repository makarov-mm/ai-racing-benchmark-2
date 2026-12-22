#version 450
// Builds the roughness mip chain of the reflection cube: each level blurs the previous one
// with a small cone of taps, so the blur radius doubles from level to level.
layout(set = 0, binding = 0) uniform samplerCube uSrc;
layout(push_constant) uniform PC { vec4 p0; vec4 p1; vec4 p2; vec4 p3; vec4 p4; } pc;
layout(location = 0) in vec2 vUV;
layout(location = 0) out vec4 outColor;
void main() {
    vec2 ndc = vUV * 2.0 - 1.0;
    vec3 n = normalize(pc.p2.xyz + ndc.x * pc.p0.xyz + ndc.y * pc.p1.xyz);
    vec3 t = normalize(cross(abs(n.y) < 0.9 ? vec3(0, 1, 0) : vec3(1, 0, 0), n));
    vec3 b = cross(n, t);
    float radius = pc.p3.x;
    vec3 sum = textureLod(uSrc, n, 0.0).rgb * 2.0;
    float wsum = 2.0;
    const int N = 14;
    for (int i = 0; i < N; ++i) {
        float a = 2.399963 * float(i);                       // golden angle spiral
        float r = radius * sqrt((float(i) + 0.5) / float(N));
        vec3 d = normalize(n + (t * cos(a) + b * sin(a)) * r);
        float w = 1.0 - 0.5 * (float(i) + 0.5) / float(N);
        sum += min(textureLod(uSrc, d, 0.0).rgb, vec3(60.0)) * w;
        wsum += w;
    }
    outColor = vec4(sum / wsum, 1.0);
}
