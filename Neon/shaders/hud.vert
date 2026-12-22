#version 450

layout(location = 0) in vec2 inPos;    // Pixel coords (0..width, 0..height)
layout(location = 1) in vec2 inUV;
layout(location = 2) in vec4 inColor;
layout(location = 3) in float inMode;  // 0 = solid shape, 1 = SDF text

layout(push_constant) uniform HudPC {
    vec2 invScreenSize; // (1/width, 1/height)
} pc;

layout(location = 0) out vec2 outUV;
layout(location = 1) out vec4 outColor;
layout(location = 2) out float outMode;

void main() {
    vec2 ndc = inPos * pc.invScreenSize * 2.0 - 1.0;
    gl_Position = vec4(ndc, 0.0, 1.0);
    outUV = inUV;
    outColor = inColor;
    outMode = inMode;
}
