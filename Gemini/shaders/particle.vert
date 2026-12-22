#version 460
#extension GL_GOOGLE_include_directive : require
#include "common.glsl"

layout(location = 0) in vec3  inPartPos;
layout(location = 1) in float inPartSize;
layout(location = 2) in vec3  inPartVel;
layout(location = 3) in float inPartAlpha;
layout(location = 4) in vec4  inPartColor;
layout(location = 5) in uint  inPartKind;
layout(location = 6) in float inPartRotation;
layout(location = 7) in float inPartStretch;

layout(location = 0) out vec2  vLocalUV;
layout(location = 1) out vec4  vColor;
layout(location = 2) flat out uint vKind;
layout(location = 3) out vec3  vWorldPos;

void main() {
    const vec2 kQuadCorners[6] = vec2[](
        vec2(-1.0, -1.0), vec2( 1.0, -1.0), vec2( 1.0,  1.0),
        vec2(-1.0, -1.0), vec2( 1.0,  1.0), vec2(-1.0,  1.0)
    );
    vec2 corner = kQuadCorners[gl_VertexIndex % 6];
    vLocalUV = corner;

    vec3 camRight = vec3(uView[0][0], uView[1][0], uView[2][0]);
    vec3 camUp    = vec3(uView[0][1], uView[1][1], uView[2][1]);

    vec3 worldOffset;
    if (inPartKind == 5u) {
        // WaterWakeRing: orient flat on the standing-water surface plane (inPartVel carries road normal!)
        vec3 nrm = normalize((length(inPartVel) > 0.1) ? inPartVel : vec3(0.0, 1.0, 0.0));
        vec3 ref = (abs(nrm.y) < 0.98) ? vec3(0.0, 1.0, 0.0) : vec3(1.0, 0.0, 0.0);
        vec3 tA  = normalize(cross(ref, nrm));
        vec3 tB  = cross(nrm, tA);
        worldOffset = (tA * corner.x + tB * corner.y) * inPartSize;
    } else if (inPartKind == 4u && length(inPartVel) > 0.2) {
        // Metallic spark: velocity-aligned streak billboard
        vec3 toCam = normalize(uCameraPosTime.xyz - inPartPos);
        vec3 axisLong = normalize(inPartVel);
        vec3 axisSide = normalize(cross(toCam, axisLong));
        worldOffset = (axisLong * (corner.x * inPartStretch) + axisSide * corner.y) * inPartSize;
    } else if (inPartKind == 2u && inPartStretch > 1.05 && length(inPartVel) > 0.5) {
        // Fast water-spray droplet fan: subtle motion stretch along droplet trajectory
        vec3 toCam = normalize(uCameraPosTime.xyz - inPartPos);
        vec3 axisLong = normalize(inPartVel - toCam * dot(inPartVel, toCam) + vec3(1e-4, 0.0, 0.0));
        vec3 axisSide = normalize(cross(toCam, axisLong));
        worldOffset = (axisLong * (corner.x * inPartStretch) + axisSide * corner.y) * inPartSize;
    } else {
        float c = cos(inPartRotation);
        float s = sin(inPartRotation);
        vec2 rotC = vec2(corner.x * c - corner.y * s, corner.x * s + corner.y * c);
        worldOffset = (camRight * rotC.x + camUp * rotC.y) * inPartSize;
    }

    vec3 wp = inPartPos + worldOffset;
    vWorldPos = wp;
    vColor    = vec4(inPartColor.rgb, inPartAlpha);
    vKind     = inPartKind;
    gl_Position = uViewProj * vec4(wp, 1.0);
}
