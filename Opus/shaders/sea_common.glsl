// Sea surface.
#include "sea_surface.glsl"

layout(location = 0) in vec3 inWorld;
layout(location = 0) out vec4 outColor;

void main() {
    vec3 toEye = view.cameraPosition.xyz - inWorld;
    float far = length(toEye);
    outColor = vec4(applyFog(seaRadiance(inWorld, toEye / far, far), inWorld), FRAGMENT_ALPHA);
}
