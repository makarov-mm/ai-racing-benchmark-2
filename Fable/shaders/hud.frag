#version 450
// Text comes from the distance-field atlas of the built-in stroke font, with a dark outline so
// it stays readable on bright and dark backgrounds. Drawn after all post-processing.
layout(set = 0, binding = 0) uniform sampler2D uFont;
layout(push_constant) uniform PC { vec4 p0; vec4 p1; vec4 p2; vec4 p3; vec4 p4; } pc;
layout(location = 0) in vec2 vUV;
layout(location = 1) in vec4 vColor;
layout(location = 2) flat in vec4 vParams;
layout(location = 0) out vec4 outColor;
void main() {
    float mode = floor(vParams.x * 255.0 + 0.5);
    vec4 c = vColor;
    if (mode > 0.5 && mode < 1.5) {
        float d = (1.0 - texture(uFont, vUV).r) * 2.0;        // distance to the stroke centre line, design units
        float w = 0.35 + vParams.y * 1.3;                     // half stroke width
        float aa = max(fwidth(d) * 0.75, 0.02);
        float fill = 1.0 - smoothstep(w - aa, w + aa, d);
        float ow = min(vParams.z * 0.9, 1.82 - w);            // the distance field only reaches 2 units
        float outl = 1.0 - smoothstep(w + ow - aa, w + ow + aa, d);
        vec3 rgb = mix(vec3(0.02, 0.025, 0.03), c.rgb, fill);
        float a = max(fill, outl * 0.82 * step(0.001, ow)) * c.a;
        c = vec4(rgb, a);
    } else if (mode > 1.5) {
        float e = abs(vUV.y);
        float aa = max(fwidth(vUV.y), 0.001);
        c.a *= 1.0 - smoothstep(1.0 - aa * 1.5, 1.0, e);
    }
    if (pc.p0.z > 0.5) c.rgb = pow(c.rgb, vec3(2.2));
    outColor = c;
}
