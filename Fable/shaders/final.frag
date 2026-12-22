#version 450
// Edge anti-aliasing on the display-encoded image (luma in alpha), dithering, output encoding.
layout(set = 0, binding = 0) uniform sampler2D uLdr;
layout(push_constant) uniform PC { vec4 p0; vec4 p1; vec4 p2; vec4 p3; vec4 p4; } pc;
layout(location = 0) in vec2 vUV;
layout(location = 0) out vec4 outColor;

vec3 decodeSRGB(vec3 c) { return mix(c / 12.92, pow((c + 0.055) / 1.055, vec3(2.4)), step(0.04045, c)); }

void main() {
    vec2 px = pc.p0.xy;
    vec4 cM = texture(uLdr, vUV);
    vec3 col = cM.rgb;
    if (pc.p0.w > 0.5) {
        float lM = cM.a;
        float lNW = texture(uLdr, vUV + px * vec2(-1, -1)).a, lNE = texture(uLdr, vUV + px * vec2(1, -1)).a;
        float lSW = texture(uLdr, vUV + px * vec2(-1, 1)).a, lSE = texture(uLdr, vUV + px * vec2(1, 1)).a;
        float lMin = min(lM, min(min(lNW, lNE), min(lSW, lSE))), lMax = max(lM, max(max(lNW, lNE), max(lSW, lSE)));
        if (lMax - lMin > max(0.035, lMax * 0.10)) {
            vec2 dir = vec2(-((lNW + lNE) - (lSW + lSE)), (lNW + lSW) - (lNE + lSE));
            float reduce = max((lNW + lNE + lSW + lSE) * 0.03125, 1.0 / 128.0);
            float rcp = 1.0 / (min(abs(dir.x), abs(dir.y)) + reduce);
            dir = clamp(dir * rcp, vec2(-8.0), vec2(8.0)) * px;
            vec4 a = 0.5 * (texture(uLdr, vUV + dir * (1.0 / 3.0 - 0.5)) + texture(uLdr, vUV + dir * (2.0 / 3.0 - 0.5)));
            vec4 b = a * 0.5 + 0.25 * (texture(uLdr, vUV + dir * -0.5) + texture(uLdr, vUV + dir * 0.5));
            col = (b.a < lMin || b.a > lMax) ? a.rgb : b.rgb;
        }
    }
    // ordered-ish dither against banding in the sky
    float n = fract(sin(dot(gl_FragCoord.xy, vec2(12.9898, 78.233))) * 43758.5453);
    col += (n - 0.5) / 255.0;
    if (pc.p0.z > 0.5) col = decodeSRGB(clamp(col, 0.0, 1.0));   // the target is an sRGB format and encodes again
    outColor = vec4(col, 1.0);
}
