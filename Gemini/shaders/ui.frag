#version 460

layout(location = 0) in vec2 vUV;
layout(location = 1) in vec4 vColor;
layout(location = 2) flat in uint vMode;

layout(set = 0, binding = 0) uniform sampler2D uFontAtlas;

layout(push_constant) uniform UiPush {
    vec2 invScreenSize;
    vec2 srgbFlag; // x = 1 if swapchain is hardware _SRGB (convert UI sRGB colors to linear), 0 if UNORM
} pc;

layout(location = 0) out vec4 outColor;

vec3 srgbToLinear(vec3 s) {
    vec3 lo = s / 12.92;
    vec3 hi = pow((s + 0.055) / 1.055, vec3(2.4));
    return mix(lo, hi, greaterThan(s, vec3(0.04045)));
}

void main() {
    vec3 baseCol = (pc.srgbFlag.x > 0.5) ? srgbToLinear(vColor.rgb) : vColor.rgb;

    if (vMode == 1u) {
        // Dual-channel outlined custom vector font (R = glyph fill, G = dark outline halo)
        vec2 fg = texture(uFontAtlas, vUV).rg;
        float fill    = fg.r;
        float outline = max(fg.g, fill);
        if (outline < 0.015) discard;

        vec3 darkBorder = vec3(0.015, 0.018, 0.025);
        vec3 finalRgb = mix(darkBorder, baseCol, fill);
        float finalA  = clamp(outline * 0.92 + fill * 0.08, 0.0, 1.0) * vColor.a;
        outColor = vec4(finalRgb, finalA);
    } else {
        outColor = vec4(baseCol, vColor.a);
    }
}
