#version 460
// Sea: a ring mesh around the camera up to the horizon, the wave pattern lives in the normals.
#extension GL_GOOGLE_include_directive : require
#include "scene.glsl"

layout(location = 0) out vec3 outWorld;

out gl_PerVertex {
    invariant vec4 gl_Position;
    float gl_ClipDistance[1];
};

const int SECTORS = 96;  // times 48 rings, see Renderer::drawSea

void main() {
    int quad = gl_VertexIndex / 6, corner = gl_VertexIndex % 6;
    const ivec2 offsets[6] = ivec2[6](ivec2(0, 0), ivec2(1, 0), ivec2(1, 1), ivec2(0, 0), ivec2(1, 1), ivec2(0, 1));
    ivec2 cell = ivec2(quad % SECTORS, quad / SECTORS) + offsets[corner];
    float angle = float(cell.x) / float(SECTORS) * 2.0 * PI;
    float r = cell.y == 0 ? 0.0 : 4.0 * pow(1.215, float(cell.y));
    vec3 world = vec3(view.cameraPosition.x + cos(angle) * r, 0.0, view.cameraPosition.z - sin(angle) * r);
    outWorld = world;
    gl_Position = view.viewProj * vec4(world, 1.0);
    gl_ClipDistance[0] = dot(view.clipPlane.xyz, world) + view.clipPlane.w;
}
