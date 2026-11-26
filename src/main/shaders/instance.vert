#version 330 core
layout (location = 0) in vec2 aPos;
layout (location = 1) in vec2 aTexCoord;

layout(location = 2) in vec2  instance_pos;  // world-space centre
layout(location = 3) in vec2  instance_scale;// half extents
layout(location = 4) in float instance_angle;   // radians
layout(location = 5) in float aTexLayer;
layout(location = 6) in vec2 instance_uv;

uniform vec2 uWorldSize;
uniform float uPixelsPerMetre;
// uniform vec2 uMaxTexSize;  

out vec2 TexCoord;
flat out int vTexLayer;

void main() {

    // Size of each pixel in the world
    float zoom = 4.0f;

    // vec2 uvMax = (instance_scale * 2.0) / uMaxTexSize;
    // rotate the unit quad corner
    float c = cos(instance_angle), s = sin(instance_angle);
    vec2 rotated = vec2(aPos.x * c - aPos.y * s,
                        aPos.x * s + aPos.y * c);
    vec2 world = instance_pos + rotated * (instance_scale);

    // Scale the world to the screen dimensions, sized so each pixel is [zoom] pixels big
    vec2 ndc = (world / uWorldSize / 4) * zoom * uPixelsPerMetre;
    ndc.y = -ndc.y;

    gl_Position = vec4(ndc, 0.0, 1.0);
    TexCoord = vec2(
            aTexCoord.x * instance_uv.x,
            aTexCoord.y * instance_uv.y
    );
    vTexLayer = int(aTexLayer);}
