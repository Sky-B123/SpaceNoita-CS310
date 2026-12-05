#version 330 core
in vec2 TexCoord;
flat in int vTexLayer;
out vec4 FragColour;

uniform float colours[256 * 3];
uniform sampler2DArray tex;

void main() {
    int colour_index = int(
        clamp(floor(texture(tex,vec3(
                    TexCoord,
                    vTexLayer
                    )).r * 256.0),
            0,255
        ));

    FragColour = vec4(
            colours[3 * colour_index + 0],
            colours[3 * colour_index + 1],
            colours[3 * colour_index + 2],
    1.0);
}
