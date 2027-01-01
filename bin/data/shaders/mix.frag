#version 150

// Mixes the images of the creatures. Same calculation as the original iso_vis_postproc_shader.

uniform sampler2D surfaceImage;
uniform sampler2D longWireImage;
uniform sampler2D transWireImage;
uniform sampler2D surfaceBlurImage;
uniform sampler2D longWireBlurImage;
uniform sampler2D transWireBlurImage;

uniform float surfaceScale;
uniform float longWireScale;
uniform float transWireScale;
uniform float surfaceBlurScale;
uniform float longWireBlurScale;
uniform float transWireBlurScale;

uniform vec3 backgroundColor;
uniform float finalScale;

in vec2 texCoord;

out vec4 fragmentColor;

// how much the image changes the background
vec3 change(sampler2D image, float scale)
{
    vec4 color = texture(image, texCoord);
    return scale * (color.rgb - backgroundColor) * color.a;
}

void main()
{
    vec3 color = backgroundColor;

    // unused images are not updated, so they must not be read
    if (surfaceScale != 0.0) color += change(surfaceImage, surfaceScale);
    if (longWireScale != 0.0) color += change(longWireImage, longWireScale);
    if (transWireScale != 0.0) color += change(transWireImage, transWireScale);
    if (surfaceBlurScale != 0.0) color += change(surfaceBlurImage, surfaceBlurScale);
    if (longWireBlurScale != 0.0) color += change(longWireBlurImage, longWireBlurScale);
    if (transWireBlurScale != 0.0) color += change(transWireBlurImage, transWireBlurScale);

    fragmentColor = vec4(color * finalScale, 1.0);
}
