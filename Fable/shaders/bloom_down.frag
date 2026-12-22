#version 450
// 13-tap down-sampling filter. The first level weights the taps by 1/(1+luma) to tame fire-flies.
layout(set = 0, binding = 0) uniform sampler2D uSrc;
layout(push_constant) uniform PC { vec4 p0; vec4 p1; vec4 p2; vec4 p3; vec4 p4; } pc;
layout(location = 0) in vec2 vUV;
layout(location = 0) out vec4 outColor;

float luma(vec3 c) { return dot(c, vec3(0.2126, 0.7152, 0.0722)); }
vec3 box4(vec3 a, vec3 b, vec3 c, vec3 d, bool karis) {
    if (!karis) return (a + b + c + d) * 0.25;
    float wa = 1.0 / (1.0 + luma(a)), wb = 1.0 / (1.0 + luma(b)), wc = 1.0 / (1.0 + luma(c)), wd = 1.0 / (1.0 + luma(d));
    return (a * wa + b * wb + c * wc + d * wd) / (wa + wb + wc + wd);
}
void main() {
    vec2 t = pc.p0.xy;
    bool karis = pc.p0.z > 0.5;
    vec3 A = texture(uSrc, vUV + t * vec2(-2, -2)).rgb, B = texture(uSrc, vUV + t * vec2(0, -2)).rgb, C = texture(uSrc, vUV + t * vec2(2, -2)).rgb;
    vec3 D = texture(uSrc, vUV + t * vec2(-2, 0)).rgb, E = texture(uSrc, vUV).rgb, Fc = texture(uSrc, vUV + t * vec2(2, 0)).rgb;
    vec3 G = texture(uSrc, vUV + t * vec2(-2, 2)).rgb, H = texture(uSrc, vUV + t * vec2(0, 2)).rgb, I = texture(uSrc, vUV + t * vec2(2, 2)).rgb;
    vec3 J = texture(uSrc, vUV + t * vec2(-1, -1)).rgb, K = texture(uSrc, vUV + t * vec2(1, -1)).rgb;
    vec3 L = texture(uSrc, vUV + t * vec2(-1, 1)).rgb, M = texture(uSrc, vUV + t * vec2(1, 1)).rgb;
    vec3 c = box4(J, K, L, M, karis) * 0.5;
    c += box4(A, B, D, E, karis) * 0.125 + box4(B, C, E, Fc, karis) * 0.125 + box4(D, E, G, H, karis) * 0.125 + box4(E, Fc, H, I, karis) * 0.125;
    outColor = vec4(min(c, vec3(4000.0)), 1.0);
}
