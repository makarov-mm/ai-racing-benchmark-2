#version 460
#include "common.glsl"
layout(location=0) in vec3 p;
layout(location=3) in uint m;
layout(location=4) in vec2 st;
layout(location=0) flat out uint mat;
layout(location=1) out vec2 uv;
void main(){
    mat=m;uv=st;
    gl_Position=u.vp[pc.view]*u.obj[pc.object+gl_InstanceIndex]*vec4(p,1);
}
