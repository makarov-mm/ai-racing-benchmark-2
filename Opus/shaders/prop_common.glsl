// Buildings, barriers, signs, trunks.
#include "prop_surface.glsl"

layout(location = 0) in vec3 inWorld;
layout(location = 1) centroid in vec4 inNormal;
layout(location = 2) in vec2 inUv;
layout(location = 3) centroid in vec4 inColor;
layout(location = 0) out vec4 outColor;

void main() {
    vec3 n = normalize(gl_FrontFacing ? inNormal.xyz : -inNormal.xyz), v = normalize(view.cameraPosition.xyz - inWorld);
    Surface s = propSurface(inColor, inWorld, n, inUv, inNormal.w, 1.0);
    outColor = vec4(applyFog(shadeSurface(s, inWorld, v, 1.0), inWorld), FRAGMENT_ALPHA);
}
