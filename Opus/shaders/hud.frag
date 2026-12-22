#version 460
// Interface shapes through distance fields: an edge is always exactly one pixel.
struct Item {
    vec4 rect;
    vec4 params;
    vec4 color;
    vec4 extra;
};
layout(set = 1, binding = 8, std430) readonly buffer ItemBlock { Item items[]; };
layout(set = 1, binding = 0) uniform sampler2D fontMap;

layout(location = 0) in vec2 inPosition;
layout(location = 1) in vec2 inUv;
layout(location = 2) flat in uint inItem;
layout(location = 0) out vec4 outColor;

const float PI = 3.14159265;

void main() {
    Item item = items[inItem];
    int kind = int(item.extra.x);
    float cover = 0.0;
    vec4 color = item.color;
    if (kind == 0) {  // rounded rectangle, extra.z is the opacity slope
        vec2 center = (item.rect.xy + item.rect.zw) * 0.5, half2 = (item.rect.zw - item.rect.xy) * 0.5 - 1.0;
        float radius = min(item.params.x, min(half2.x, half2.y));
        vec2 q = abs(inPosition - center) - half2 + radius;
        float d = length(max(q, 0.0)) + min(max(q.x, q.y), 0.0) - radius;
        cover = clamp(0.5 - d, 0.0, 1.0);
        if (item.extra.y > 0.0) cover *= clamp(d + item.extra.y + 0.5, 0.0, 1.0);
        cover *= mix(1.0, (inPosition.x - item.rect.x) / max(item.rect.z - item.rect.x, 1.0), item.extra.z);
        cover *= mix(1.0, 1.0 - (inPosition.x - item.rect.x) / max(item.rect.z - item.rect.x, 1.0), item.extra.w);
    } else if (kind == 1) {  // glyph: distance field, extra.y is the weight offset, extra.z the outline width
        float distance1 = texture(fontMap, inUv).r - 0.5;
        float scale = max(length(vec2(dFdx(distance1), dFdy(distance1))), 1e-4);
        float inside = clamp((distance1 + item.extra.y) / scale + 0.5, 0.0, 1.0);
        float outline = clamp((distance1 + item.extra.y + item.extra.z) / scale + 0.5, 0.0, 1.0);
        cover = max(inside, outline * 0.72 * step(0.001, item.extra.z));
        color.rgb *= inside / max(cover, 1e-3);
    } else if (kind == 2) {  // segment with round caps
        vec2 a = item.params.xy, b = item.params.zw, ab = b - a;
        float t = clamp(dot(inPosition - a, ab) / max(dot(ab, ab), 1e-4), 0.0, 1.0);
        cover = clamp(item.extra.y * 0.5 + 0.5 - distance(inPosition, a + ab * t), 0.0, 1.0);
    } else if (kind == 3) {  // arc: centre, radius, thickness; angles from the top clockwise
        vec2 d = inPosition - item.params.xy;
        float r = length(d), angle = atan(d.x, -d.y);
        float middle = (item.extra.z + item.extra.w) * 0.5, spread = (item.extra.w - item.extra.z) * 0.5;
        float delta = abs(mod(angle - middle + PI, 2.0 * PI) - PI);
        cover = clamp(item.params.w * 0.5 + 0.5 - abs(r - item.params.z), 0.0, 1.0) * clamp((spread - delta) * r + 0.5, 0.0, 1.0);
    } else if (kind == 5) {  // diamond: centre, size
        vec2 d = abs(inPosition - item.params.xy);
        cover = clamp(0.5 - (d.x + d.y - item.params.z) * 0.7071, 0.0, 1.0);
    } else {  // pointer arrow: centre, size, angle
        vec2 d = inPosition - item.params.xy;
        float c = cos(item.params.w), s = sin(item.params.w);
        vec2 q = vec2(c * d.x + s * d.y, -s * d.x + c * d.y) / item.params.z;
        q.x = abs(q.x);
        float edge = max(dot(q - vec2(0.0, -1.0), normalize(vec2(2.0, -0.78))), dot(q - vec2(0.0, 0.45), normalize(vec2(-0.35, 1.0))));
        cover = clamp(0.5 - edge * item.params.z, 0.0, 1.0);
    }
    float alpha = color.a * cover;
    if (alpha < 0.002) discard;
    outColor = vec4(color.rgb * alpha, alpha);
}
