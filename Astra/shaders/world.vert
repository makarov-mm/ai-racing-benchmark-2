#version 460
#include "common.glsl"
layout(location=0) in vec3 p;
layout(location=1) in vec3 n;
layout(location=2) in vec3 col;
layout(location=3) in uint m;
layout(location=4) in vec2 st;
layout(location=0) out vec3 pos;
layout(location=1) out vec3 normal;
layout(location=2) out vec3 color;
layout(location=3) flat out uint mat;
layout(location=4) out vec2 uv;
void main(){
    mat4 model=u.obj[pc.object+gl_InstanceIndex];
    pos=(model*vec4(p,1)).xyz;
    normal=mat3(model)*n;color=col;mat=m;uv=st;
    if(m==9u)uv.y=float(gl_InstanceIndex);
    gl_Position=u.vp[pc.view]*vec4(pos,1);
}
