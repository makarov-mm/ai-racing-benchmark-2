#version 460
// Windows of a car in the cube maps and the mirrored view: opaque, otherwise the sky would shine through the empty body.
#extension GL_GOOGLE_include_directive : require
#define LITE
#include "car_surface.glsl"

layout(location = 0) in vec3 inWorld;
layout(location = 1) centroid in vec4 inNormal;
layout(location = 3) centroid in vec4 inColor;
layout(location = 0) out vec4 outColor;

void main() {
    if (inColor.a < WINDOW_OPACITY) discard;
    vec3 color = windowRadiance(normalize(inNormal.xyz), normalize(view.cameraPosition.xyz - inWorld), frame.cars[int(push.params.w + 0.5)].center.w);
    outColor = vec4(applyFog(color, inWorld), FRAGMENT_ALPHA);
}
