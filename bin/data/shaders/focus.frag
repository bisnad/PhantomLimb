#version 150

// Blurs everything that is not close to the focal plane. Each pixel collects the colors of those pixels
// around it whose blur is large enough to reach it.
// Based on the single pass depth of field by Dennis Gustafsson (blog.tuxedolabs.com, 2018).

uniform sampler2D image;
uniform sampler2D depthImage;

uniform float focusDistance;
uniform float focusRange;
uniform float falloff;
uniform float maxBlur; // radius in pixels

in vec2 texCoord;

out vec4 fragmentColor;

const float goldenAngle = 2.39996323;
const float maxSampleCount = 250.0;
const float backgroundDepth = 1.0e6;

// The edges of objects are smooth in the image but not in the depth image. So edge pixels use the
// depth of the object next to them, otherwise they would be treated as background.
float depthAt(vec2 position)
{
    ivec2 size = textureSize(depthImage, 0);
    ivec2 pixel = ivec2(position * vec2(size));
    float depth = backgroundDepth;

    for (int y = -1; y <= 1; ++y)
    {
        for (int x = -1; x <= 1; ++x) depth = min(depth, texelFetch(depthImage, clamp(pixel + ivec2(x, y), ivec2(0), size - 1), 0).r);
    }

    return depth;
}

float blurRadius(float depth)
{
    return maxBlur * clamp((abs(depth - focusDistance) - 0.5 * focusRange) / falloff, 0.0, 1.0);
}

void main()
{
    vec2 pixelSize = 1.0 / vec2(textureSize(image, 0));

    float centerDepth = depthAt(texCoord);
    float centerBlur = blurRadius(centerDepth);

    vec3 color = texture(image, texCoord).rgb;
    float count = 1.0;

    // the samples are evenly distributed along a spiral
    float spacing = max(0.5, maxBlur * maxBlur / (2.0 * maxSampleCount));
    float angle = 0.0;
    for (float radius = spacing; radius < maxBlur; radius += spacing / radius)
    {
        vec2 position = texCoord + vec2(cos(angle), sin(angle)) * radius * pixelSize;
        angle += goldenAngle;

        float sampleDepth = depthAt(position);
        float sampleBlur = blurRadius(sampleDepth);

        // things behind a sharp object must not be smeared over it
        if (sampleDepth > centerDepth) sampleBlur = min(sampleBlur, centerBlur * 2.0);

        float reached = smoothstep(radius - 0.5, radius + 0.5, sampleBlur);
        color += mix(color / count, texture(image, position).rgb, reached);
        count += 1.0;
    }

    fragmentColor = vec4(color / count, 1.0);
}
