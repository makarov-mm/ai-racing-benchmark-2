// Road, kerbs and verges. The LITE variant is used in the cube maps and the mirrored view.
#include "ground_surface.glsl"

layout(location = 0) in vec3 inWorld;
layout(location = 1) centroid in vec4 inNormal;
layout(location = 2) in vec2 inUv;              // across and along, m
layout(location = 3) centroid in vec4 inColor;
layout(location = 0) out vec4 outColor;

void main() {
    vec3 v = normalize(view.cameraPosition.xyz - inWorld), geometric = normalize(inNormal.xyz);
    float away = length(inWorld - view.cameraPosition.xyz);
    Ground g = groundSurface(inUv, inWorld, geometric, inColor);
    vec3 color = shadeSurface(g.surface, inWorld, v, mix(1.0, inColor.g, smoothstep(frame.cascadeInfo[3].x * 0.8, frame.cascadeInfo[3].x, away)));
    if (g.cover > 0.002)
        color = waterLayer(color, g.cover, inWorld, v, geometric, waterNormal(geometric, g.surface.normal, inWorld.xz, g.water, g.wake, away), g.surface.sky, g.churned);
    outColor = vec4(applyFog(color, inWorld), FRAGMENT_ALPHA);
}
