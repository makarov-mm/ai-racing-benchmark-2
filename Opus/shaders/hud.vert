#version 460
// Interface: every element is a rectangle with shape parameters.
struct Item {
    vec4 rect;    // upper left and lower right, pixels
    vec4 params;  // atlas coordinates or shape geometry
    vec4 color;
    vec4 extra;   // kind, thickness, start and end of the arc
};
layout(set = 1, binding = 8, std430) readonly buffer ItemBlock { Item items[]; };
layout(push_constant) uniform Push { vec4 screen; };  // width, height, first element

layout(location = 0) out vec2 outPosition;
layout(location = 1) out vec2 outUv;
layout(location = 2) flat out uint outItem;

void main() {
    uint index = uint(screen.z) + gl_InstanceIndex;
    const vec2 corners[6] = vec2[6](vec2(0, 0), vec2(1, 0), vec2(1, 1), vec2(0, 0), vec2(1, 1), vec2(0, 1));
    vec2 c = corners[gl_VertexIndex];
    vec4 rect = items[index].rect;
    vec2 p = mix(rect.xy, rect.zw, c);
    outPosition = p;
    outUv = mix(items[index].params.xy, items[index].params.zw, c);
    outItem = index;
    gl_Position = vec4(p / screen.xy * 2.0 - 1.0, 0.0, 1.0);
}
