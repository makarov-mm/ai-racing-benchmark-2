#version 460
layout(location=0) flat in uint mat;
layout(location=1) in vec2 uv;
void main(){
    if(mat==22){
        vec2 wire=abs(fract(vec2(uv.x+uv.y,uv.x-uv.y)*4.3)-.5);
        if(min(wire.x,wire.y)>.044)discard;
    }
}
