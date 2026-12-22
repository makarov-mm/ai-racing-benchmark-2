// Needles, leaves and grass.
#include "foliage_surface.glsl"

layout(location = 0) in vec3 inWorld;
layout(location = 1) centroid in vec4 inNormal;
layout(location = 2) in vec3 inUv;
layout(location = 3) centroid in vec4 inShade;
layout(location = 0) out vec4 outColor;

void main() {
    vec4 leaf = texture(foliageMaps, inUv, -0.5);
#ifdef LITE
    if (leaf.a < 0.45) discard;
#endif
    vec3 v = normalize(view.cameraPosition.xyz - inWorld);
    Surface s = foliageSurface(leaf.rgb, texture(foliageNormals, inUv), normalize(inNormal.xyz), v, inShade.xyz, inUv.z);
    outColor = vec4(applyFog(shadeSurface(s, inWorld, v, 1.0), inWorld), FRAGMENT_ALPHA);
}
