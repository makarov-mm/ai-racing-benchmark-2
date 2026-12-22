#version 450

layout(location = 0) in vec2 inUV;

layout(set = 0, binding = 0) uniform sampler2D texAlbedo;

void main() {
    float alpha = texture(texAlbedo, inUV).a;
    if (alpha < 0.38) discard;
}
