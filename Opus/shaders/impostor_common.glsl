// Lighting of distant trees from the captured colour and normal.
#include "lighting.glsl"

layout(location = 0) in vec3 inWorld;
layout(location = 1) centroid in vec4 inNormal;
layout(location = 2) in vec3 inUv;
layout(location = 3) centroid in vec4 inShade;
layout(location = 4) in vec4 inFacing;
layout(location = 0) out vec4 outColor;

void main() {
    vec4 leaf = texture(impostorMaps, inUv);
#ifdef LITE
    if (leaf.a < 0.4) discard;
#endif
    vec4 t = texture(impostorNormals, inUv);
    vec3 packedNormal = t.xyz * 2.0 - 1.0;
    vec3 n = normalize(inFacing.xyz * packedNormal.x + vec3(0.0, packedNormal.y, 0.0) + inNormal.xyz * packedNormal.z);
    vec3 v = normalize(view.cameraPosition.xyz - inWorld);
    vec3 tint = mix(vec3(0.76, 0.86, 0.80), vec3(1.16, 1.00, 0.80), inShade.y);
    vec3 albedo = leaf.rgb / max(leaf.a, 0.3) * tint;
    albedo = mix(vec3(dot(albedo, vec3(0.30, 0.59, 0.11))), albedo, 0.84);
    Surface s = makeSurface(albedo, 0.8, n);
    s.geometricNormal = n;
    s.ambient = t.w;
    s.sky = inShade.z;
    s.wrap = 0.35;
    s.gloss = 0.08;
    s.transmission = albedo * vec3(1.1, 1.2, 0.5) * t.w * 0.7;
    vec3 color = shadeSurface(s, inWorld, v, 1.0);
    outColor = vec4(applyFog(color, inWorld), FRAGMENT_ALPHA);
}
