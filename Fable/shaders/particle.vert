#version 450
#extension GL_GOOGLE_include_directive : require
#include "common.glsl"
// Particles: camera-facing puffs (smoke, dust, mist), lamp glows, pebbles, streaks along the
// velocity (sparks, water droplets) and rings lying on the road (water disturbed by a tyre).
// Six vertices per instance.
layout(location = 0) in vec4 iPosSize;     // xyz, w = radius
layout(location = 1) in vec4 iAxisRot;     // xyz = stretch vector (sparks, droplets) or surface normal (rings), w = rotation
layout(location = 2) in vec4 iColor;       // rgb (linear, pre-lit), a = opacity
layout(location = 3) in vec4 iParams;      // x = kind (0 soft puff, 1 additive glow, 2 solid chip, 3 spark, 4 water droplet, 5 ring on the water, 6 mist), y = softness (m), z = HDR scale

layout(location = 0) out vec2 vUV;
layout(location = 1) out vec4 vColor;
layout(location = 2) flat out vec4 vParams;
layout(location = 3) out vec3 vWorld;

void main() {
    const vec2 corners[6] = vec2[6](vec2(-1, -1), vec2(1, -1), vec2(1, 1), vec2(-1, -1), vec2(1, 1), vec2(-1, 1));
    vec2 c = corners[gl_VertexIndex];
    vec3 right = normalize(V.rayX.xyz), up = normalize(cross(V.rayZ.xyz, V.rayX.xyz));
    if (dot(up, vec3(0, 1, 0)) < 0.0) up = -up;
    vec3 p = iPosSize.xyz;
    float kind = floor(iParams.x * 255.0 + 0.5);
    if (kind > 4.5 && kind < 5.5) {
        // ring: a quad lying in the surface whose normal is given
        vec3 n = normalize(iAxisRot.xyz);
        vec3 t = normalize(cross(n, abs(n.x) > 0.8 ? vec3(0, 0, 1) : vec3(1, 0, 0)));
        vec3 b = cross(n, t);
        p += (t * c.x + b * c.y) * iPosSize.w + n * 0.012;
    } else if (kind > 2.5 && kind < 4.5) {
        // spark / droplet: a streak along its velocity, thin across the view
        vec3 ax = iAxisRot.xyz;
        vec3 toCam = normalize(V.camPos.xyz - p);
        vec3 side = normalize(cross(ax, toCam)) * iPosSize.w;
        p += ax * (c.x * 0.5 + 0.5) + side * c.y;
    } else {
        float cs = cos(iAxisRot.w), sn = sin(iAxisRot.w);
        vec2 r = vec2(cs * c.x - sn * c.y, sn * c.x + cs * c.y);
        p += (right * r.x + up * r.y) * iPosSize.w;
    }
    vUV = c;
    vColor = iColor;
    vParams = vec4(kind, iParams.y * 4.0, iParams.z * 64.0, 0.0);
    vWorld = p;
    gl_Position = V.viewProj * vec4(p, 1.0);
}
