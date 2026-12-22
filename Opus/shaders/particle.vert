#version 460
// Particles: clouds face the camera, water sheets, drops, stones and sparks are stretched along their velocity.
// Sun and sky are evaluated once per particle: thousands of overlapping sprites share this work.
#extension GL_GOOGLE_include_directive : require
#define LITE
#define VERTEX_STAGE
#include "lighting.glsl"

struct Particle {
    vec4 position;  // w is the radius
    vec4 color;     // a is the opacity
    vec4 motion;    // velocity, w is the kind
    vec4 shape;     // rotation, seed, sky visibility, life fraction
};
layout(set = 1, binding = 8, std430) readonly buffer ParticleBlock { Particle particles[]; };

layout(location = 0) out vec3 outWorld;
layout(location = 1) out vec2 outUv;
layout(location = 2) out vec4 outColor;
layout(location = 3) flat out vec4 outShape;
layout(location = 4) flat out vec4 outLight;  // direct sunlight that reaches the particle, w is the kind
layout(location = 5) flat out float outSize;  // half-width in pixels

const float SHEET = 3.0, DROPLET = 4.0, STONE = 5.0, SPARK = 6.0;

void main() {
    Particle p = particles[uint(push.params.x) + gl_InstanceIndex];
    const vec2 corners[6] = vec2[6](vec2(-1, -1), vec2(1, -1), vec2(1, 1), vec2(-1, -1), vec2(1, 1), vec2(-1, 1));
    vec2 q = corners[gl_VertexIndex];
    float kind = p.motion.w;
    // Size of one pixel at this distance, m.
    float pixel = 2.0 * view.viewport.w * max(dot(p.position.xyz - view.cameraPosition.xyz, view.cameraForward.xyz), 0.1) * view.cameraForward.w;
    vec3 world;
    if (kind > 2.5) {
        vec3 toEye = normalize(view.cameraPosition.xyz - p.position.xyz);
        vec3 axis = p.motion.xyz;
        float speed = length(axis);
        axis = speed > 0.1 ? axis / speed : vec3(0.0, 1.0, 0.0);
        vec3 side = normalize(cross(axis, toEye) + 1e-5);
        float stretch = kind == SPARK ? 0.012 * speed : kind == STONE ? 0.0 : kind == SHEET ? 0.012 * speed + p.position.w * 0.8 : 0.0032 * speed;
        // A streak is never narrower than a pixel: extra width is paid with transparency, so small drops and sparks do not flicker.
        float width = max(p.position.w, 0.75 * pixel);
        p.color.a *= p.position.w / width;
        world = p.position.xyz + side * q.x * width + axis * q.y * (width + stretch);
    } else {
        float c = cos(p.shape.x), s = sin(p.shape.x);
        vec2 r = mat2(c, s, -s, c) * q;
        world = p.position.xyz + (view.cameraRight.xyz * r.x + view.cameraUp.xyz * r.y) * p.position.w;
    }
    outWorld = world;
    outUv = q;
    outColor = p.color;
    outShape = p.shape;
    outSize = p.position.w / pixel;
    float sun = kind == SPARK ? 0.0 : sunShadow(p.position.xyz + vec3(0.0, 0.12, 0.0), vec3(0.0, 1.0, 0.0));
    outLight = vec4(frame.sunColor.rgb * sun, kind);
    gl_Position = view.viewProj * vec4(world, 1.0);
}
