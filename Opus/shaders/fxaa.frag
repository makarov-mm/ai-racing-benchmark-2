#version 460
// Edge clean-up after MSAA: smooths steps from highlights and cut-out foliage without touching flat areas.
layout(set = 1, binding = 0) uniform sampler2D source;
layout(location = 0) in vec2 uv;
layout(location = 0) out vec4 outColor;

void main() {
    vec2 t = 1.0 / vec2(textureSize(source, 0));
    vec4 center = textureLod(source, uv, 0.0);
    float n = textureLodOffset(source, uv, 0.0, ivec2(0, -1)).a, s = textureLodOffset(source, uv, 0.0, ivec2(0, 1)).a;
    float w = textureLodOffset(source, uv, 0.0, ivec2(-1, 0)).a, e = textureLodOffset(source, uv, 0.0, ivec2(1, 0)).a;
    float lo = min(center.a, min(min(n, s), min(w, e))), hi = max(center.a, max(max(n, s), max(w, e)));
    float contrast = hi - lo;
    if (contrast < max(0.045, hi * 0.135)) {
        outColor = vec4(center.rgb, 1.0);
        return;
    }
    float nw = textureLodOffset(source, uv, 0.0, ivec2(-1, -1)).a, ne = textureLodOffset(source, uv, 0.0, ivec2(1, -1)).a;
    float sw = textureLodOffset(source, uv, 0.0, ivec2(-1, 1)).a, se = textureLodOffset(source, uv, 0.0, ivec2(1, 1)).a;
    // The gradient gives the edge normal, sampling runs along the edge.
    vec2 gradient = vec2((ne + 2.0 * e + se) - (nw + 2.0 * w + sw), (sw + 2.0 * s + se) - (nw + 2.0 * n + ne));
    vec2 along = vec2(-gradient.y, gradient.x);
    along *= min(1.0 / max(min(abs(along.x), abs(along.y)), 0.06), 5.0);
    along = clamp(along, -5.0, 5.0) * t;
    vec3 near = 0.5 * (textureLod(source, uv - along * 0.166, 0.0).rgb + textureLod(source, uv + along * 0.166, 0.0).rgb);
    vec4 farA = textureLod(source, uv - along * 0.5, 0.0), farB = textureLod(source, uv + along * 0.5, 0.0);
    vec3 wide = near * 0.5 + 0.25 * (farA.rgb + farB.rgb);
    float luma = dot(wide, vec3(0.299, 0.587, 0.114));
    vec3 smoothed = luma < lo || luma > hi ? near : wide;
    outColor = vec4(mix(center.rgb, smoothed, 0.72), 1.0);
}
