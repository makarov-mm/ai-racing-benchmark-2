#version 460
layout(set = 0, binding = 16) uniform sampler2DArray foliageMaps;
layout(set = 0, binding = 17) uniform sampler2DArray foliageNormals;
layout(location = 0) in vec3 inNormal;
layout(location = 1) in vec3 inUv;
layout(location = 2) in float inShade;
layout(location = 0) out vec4 outColor;
layout(location = 1) out vec4 outNormal;

void main() {
    vec4 leaf = textureLod(foliageMaps, inUv, 1.0);
    if (leaf.a < 0.4) discard;
    vec3 n = normalize(inNormal);
    n = normalize(n + vec3(0.0, 0.0, 0.25));
    outColor = vec4(leaf.rgb, 1.0);
    outNormal = vec4(n * 0.5 + 0.5, inShade * texture(foliageNormals, inUv).w);
}
