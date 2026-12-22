#version 450
// 3x3 tent up-sampling; the result is added to the next larger level.
layout(set = 0, binding = 0) uniform sampler2D uSrc;
layout(push_constant) uniform PC { vec4 p0; vec4 p1; vec4 p2; vec4 p3; vec4 p4; } pc;
layout(location = 0) in vec2 vUV;
layout(location = 0) out vec4 outColor;
void main() {
    vec2 t = pc.p0.xy * pc.p0.z;
    vec3 c = texture(uSrc, vUV).rgb * 4.0;
    c += (texture(uSrc, vUV + vec2(t.x, 0)).rgb + texture(uSrc, vUV - vec2(t.x, 0)).rgb + texture(uSrc, vUV + vec2(0, t.y)).rgb + texture(uSrc, vUV - vec2(0, t.y)).rgb) * 2.0;
    c += texture(uSrc, vUV + t).rgb + texture(uSrc, vUV - t).rgb + texture(uSrc, vUV + vec2(t.x, -t.y)).rgb + texture(uSrc, vUV + vec2(-t.x, t.y)).rgb;
    outColor = vec4(c / 16.0 * pc.p0.w, 1.0);
}
