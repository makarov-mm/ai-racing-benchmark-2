#version 460
#include "common.glsl"
layout(location=0) in vec2 uv;
layout(location=0) out vec4 result;
void main(){
    vec3 sum=vec3(0);
    for(int y=-2;y<=2;y++)for(int x=-2;x<=2;x++){
        vec3 c=texture(scene,uv+vec2(x,y)*u.screen.xy*1.83).rgb;
        sum+=clamp(c-1.08,0.,6.)*(3.-abs(x))*(3.-abs(y));
    }
    result=vec4(sum/81.,1.);
}
