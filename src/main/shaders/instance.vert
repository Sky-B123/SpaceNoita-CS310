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
uniform float uZoom;
uniform vec2 uCamera;
uniform vec2 uFboSize;

out vec2 TexCoord;
flat out int vTexLayer;

void main() {

    vec2 scaled = aPos * instance_scale;
    // rotate the unit quad corner
    float c = cos(-instance_angle), s = sin(-instance_angle);
    vec2 rotated = vec2(scaled.x * c - scaled.y * s,
                        scaled.x * s + scaled.y * c);
    vec2 world = -uCamera + instance_pos + rotated;

    // Scale the world to the screen dimensions, sized so each pixel is [zoom] pixels big
    vec2 ndc = world / uWorldSize / 4 * uZoom  * uPixelsPerMetre;
    
    ndc.y = -ndc.y;

    vec2 pixel = (ndc * 0.5 + 0.5) * uFboSize;
    // pixel = floor(pixel + 0.5);
    // ndc = (pixel / uFboSize) * 2.0 - 1.0;

    TexCoord = clamp(vec2(
            aTexCoord.x * instance_uv.x,
            aTexCoord.y * instance_uv.y
    ),vec2(0,0),vec2(1,1));
    vTexLayer = int(aTexLayer);
    gl_Position = vec4(ndc, 0.0, 1.0);}
