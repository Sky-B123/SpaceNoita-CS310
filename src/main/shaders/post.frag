#version 330 core
in vec2 vUV;
out vec4 FragColor;
uniform sampler2D uSceneTex;
uniform vec2 uFboSize;
void main() {
    vec2 texel = floor(vUV * uFboSize) + 0.5;
    FragColor = texture(uSceneTex, texel / uFboSize);
}

