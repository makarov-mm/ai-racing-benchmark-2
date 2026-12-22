#version 460
// Captures a tree from eight sides into the atlas: orthographic camera, colour and normal in the axes of the frame.
layout(location = 0) in vec3 inPosition;
layout(location = 1) in vec4 inNormal;
layout(location = 2) in vec2 inUv;
layout(location = 3) in vec4 inColor;
layout(push_constant) uniform Push {
    vec4 turn;   // cos, sin, half-width, height
    vec4 range;  // radius along the depth
};
layout(location = 0) out vec3 outNormal;
layout(location = 1) out vec3 outUv;
layout(location = 2) out float outShade;

void main() {
    // The frame z axis points to the camera, x to its right.
    vec3 p = vec3(turn.x * inPosition.x - turn.y * inPosition.z, inPosition.y, turn.y * inPosition.x + turn.x * inPosition.z);
    vec3 n = vec3(turn.x * inNormal.x - turn.y * inNormal.z, inNormal.y, turn.y * inNormal.x + turn.x * inNormal.z);
    outNormal = n;
    outUv = vec3(inUv, inColor.a * 255.0);
    outShade = inColor.r;
    gl_Position = vec4(p.x / turn.z, 1.0 - p.y / turn.w * 2.0, 0.5 + 0.5 * p.z / range.x, 1.0);
}
