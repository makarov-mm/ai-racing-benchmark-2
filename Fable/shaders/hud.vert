#version 450
// HUD: positions in pixels, colours in sRGB.
layout(location = 0) in vec2 inPos;
layout(location = 1) in vec2 inUV;
layout(location = 2) in vec4 inColor;
layout(location = 3) in vec4 inParams;   // x = mode (0 solid, 1 text, 2 soft-edged stroke), y = weight, z = outline, w = spare
layout(push_constant) uniform PC { vec4 p0; vec4 p1; vec4 p2; vec4 p3; vec4 p4; } pc;
layout(location = 0) out vec2 vUV;
layout(location = 1) out vec4 vColor;
layout(location = 2) flat out vec4 vParams;
void main() {
    vUV = inUV;
    vColor = inColor;
    vParams = inParams;
    gl_Position = vec4(inPos * pc.p0.xy - 1.0, 0.0, 1.0);
}
