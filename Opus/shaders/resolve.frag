#version 460
// MSAA resolve weighted by luminance: outlines against the sky stay smooth after tone compression.
layout(set = 1, binding = 0) uniform sampler2DMS source;
layout(constant_id = 0) const uint SAMPLES = 4;
layout(location = 0) in vec2 uv;
layout(location = 0) out vec4 outColor;

void main() {
    ivec2 p = ivec2(gl_FragCoord.xy);
    vec3 sum = vec3(0.0);
    float weight = 0.0;
    for (int i = 0; i < int(SAMPLES); ++i) {
        // One broken pixel must not spread over half of the screen through the bloom.
        vec3 c = texelFetch(source, p, i).rgb;
        c = mix(clamp(c, 0.0, 4000.0), vec3(0.0), isnan(c));
        float w = 1.0 / (1.0 + max(c.r, max(c.g, c.b)) * 0.25);
        sum += c * w;
        weight += w;
    }
    outColor = vec4(sum / weight, 1.0);
}
