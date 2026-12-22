// Terrain and rock walls.
#include "terrain_surface.glsl"

layout(location = 0) in vec3 inWorld;
layout(location = 1) centroid in vec4 inNormal;
layout(location = 2) in vec2 inUv;
layout(location = 3) centroid in vec4 inColor;
layout(location = 0) out vec4 outColor;

void main() {
    float far = length(inWorld - view.cameraPosition.xyz);
    Surface s = terrainSurface(inWorld, normalize(inNormal.xyz), inUv, inColor, far);
    float baked = smoothstep(frame.cascadeInfo[3].x * 0.75, frame.cascadeInfo[3].x, far);
    vec3 color = shadeSurface(s, inWorld, normalize(view.cameraPosition.xyz - inWorld), mix(1.0, inColor.g, baked));
    outColor = vec4(applyFog(color, inWorld), FRAGMENT_ALPHA);
}
