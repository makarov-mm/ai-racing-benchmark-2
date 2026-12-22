#version 460

layout(location = 0) in vec2  inPosPx;
layout(location = 1) in vec2  inUV;
layout(location = 2) in vec4  inColor;
layout(location = 3) in uint  inMode;

layout(push_constant) uniform UiPush {
    vec2 invScreenSize; // (2.0 / width, 2.0 / height)
    vec2 pad;
} pc;

layout(location = 0) out vec2 vUV;
layout(location = 1) out vec4 vColor;
layout(location = 2) flat out uint vMode;

void main() {
    // Pixel (0,0) = top-left -> Vulkan NDC (-1, -1); (W, H) -> (+1, +1)
    vec2 ndc = inPosPx * pc.invScreenSize - vec2(1.0, 1.0);
    gl_Position = vec4(ndc, 0.0, 1.0);
    vUV    = inUV;
    vColor = inColor;
    vMode  = inMode;
}
