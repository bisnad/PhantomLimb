#version 150

// Mean value of neighbouring pixels along one direction. Applied along x and y with a radius of 1,
// this is the same as the 3 x 3 kernel of the original iso_vis_postproc_shader.

uniform sampler2D image;
uniform vec2 stepSize; // distance between two pixels
uniform int radius;

in vec2 texCoord;

out vec4 fragmentColor;

void main()
{
    vec4 sum = vec4(0.0);
    for (int i = -radius; i <= radius; ++i) sum += texture(image, texCoord + float(i) * stepSize);

    fragmentColor = sum / float(2 * radius + 1);
}
