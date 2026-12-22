#version 460
#include "common.glsl"
layout(location=0) in vec2 pos;
layout(location=1) in vec4 color;
layout(location=0) out vec4 tint;
void main(){
    gl_Position=vec4(pos,0,1);
    tint=u.screen.w>.5?vec4(pow(color.rgb,vec3(2.2)),color.a):color;
}
