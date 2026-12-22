#version 460
#extension GL_GOOGLE_include_directive : require
#include "scene.glsl"

layout(location = 0) in vec3 inRay;
layout(location = 0) out vec4 outColor;

void main() {
    vec3 dir = normalize(inRay);
    vec4 sky = textureLod(skyMap, vec3(dir.x, max(dir.y, 0.0005), dir.z), 0.0);
    float cosine = dot(dir, frame.sunDirection.xyz);
    float angle = acos(clamp(cosine, -1.0, 1.0));
    float radius = frame.sunDirection.w;
    // Disc with limb darkening. A cloud takes light from the disc and scatters much of it into the glow around it.
    float disc = 1.0 - smoothstep(radius * 0.92, radius, angle);
    float limb = 0.55 + 0.45 * sqrt(max(1.0 - sq(min(angle / radius, 1.0)), 0.0));
    float glow = 0.35 * exp(-angle * 26.0) + 1.6 * exp(-angle * 90.0);
    vec3 color = sky.rgb + frame.sunColor.rgb * (disc * limb * 260.0 * sq(sky.a) + glow * sqrt(sky.a));
    outColor = vec4(min(color, vec3(3000.0)), 1.0);
}
