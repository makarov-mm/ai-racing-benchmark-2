#version 460
#include "common.glsl"
layout(location=0) in vec2 uv;
layout(location=0) out vec4 result;
void main(){
    vec2 q=uv*2.-1.;
    int k=pc.view;
    vec3 d=normalize(u.front[k].xyz+q.x*u.right[k].xyz-q.y*u.up[k].xyz);
    result=vec4(skyColor(d),1.);
}
