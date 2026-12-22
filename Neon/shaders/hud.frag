#version 450

layout(location = 0) in vec2 inUV;
layout(location = 1) in vec4 inColor;
layout(location = 2) in float inMode;

layout(location = 0) out vec4 outColor;

layout(set = 0, binding = 0) uniform sampler2D fontAtlas;

void main() {
    if (inMode < 0.5) {
        // Solid / gradient UI panel, tachometer bar, minimap track, arrow
        outColor = inColor;
        return;
    }

    // Crisp anti-aliased SDF Text with subtle dark halo outline for high legibility on bright & dark skies!
    float dist = texture(fontAtlas, inUV).r;
    float w = max(fwidth(dist), 0.025);
    float glyphAlpha = smoothstep(0.50 - w, 0.50 + w, dist);
    float outlineAlpha = smoothstep(0.32 - w, 0.44 + w, dist);

    vec3 outlineCol = vec3(0.03, 0.04, 0.06);
    vec3 finalRgb = mix(outlineCol, inColor.rgb, glyphAlpha);
    float finalAlpha = max(glyphAlpha, outlineAlpha * 0.72) * inColor.a;

    if (finalAlpha < 0.01) discard;
    outColor = vec4(finalRgb, finalAlpha);
}
