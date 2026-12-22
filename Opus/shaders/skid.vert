#version 460
// Strips along the tyre paths, rendered into the track mask: rubber, prints of wet tyres and wakes in the water.
#extension GL_GOOGLE_include_directive : require
#include "scene.glsl"

layout(location = 0) in vec4 inPosition;  // w is the intensity
layout(location = 1) in vec4 inData;      // length along, across -1..1, segment number, kind and time of birth
layout(location = 0) out vec4 outData;    // along, across, intensity, age in seconds
layout(location = 1) flat out int outKind;
layout(location = 2) out vec3 outWorld;

const float PRINT_LIFE = 16.0, WAKE_LIFE = 2.2;  // s

void main() {
    int kind = int(inData.w / 8192.0);
    float age = kind == 0 ? 0.0 : mod(frame.sunColor.w - (inData.w - float(kind) * 8192.0) + 4096.0, 4096.0);
    // The oldest segments of the ring buffer fade before they are overwritten.
    float serial = push.params.x - inData.z;
    float fade = 1.0 - smoothstep(push.params.y * 0.90, push.params.y * 0.99, serial);
    outData = vec4(inData.xy, inPosition.w * fade, age);
    outKind = kind;
    outWorld = inPosition.xyz;
    gl_Position = view.viewProj * vec4(inPosition.xyz, 1.0);
    // A shift towards the camera in world centimetres: the strip does not flicker on mesh bends.
    gl_Position.z *= 1.0 + 0.030 / max(gl_Position.w, 0.5);
    // Dried prints and calmed wakes cost nothing.
    if (kind > 0 && age > (kind == 1 ? PRINT_LIFE : WAKE_LIFE)) gl_Position = vec4(0.0, 0.0, -1.0, 1.0);
}
