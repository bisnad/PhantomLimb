#version 150

// Surface and lines of wings, without light. Same calculations as the original iso_vis_wing_shader.

uniform vec4 color;
uniform sampler2D textureMap;
uniform float textureColorScale;
uniform float textureAlphaScale;

in VertexData
{
    vec3 normal;
    vec3 lightDir;
    vec2 texCoord;
    float eyeDepth;
    float stripeDistance;
} vertexIn;

out vec4 fragmentColor;

void main()
{
    // dark parts of the texture have the color but are transparent, bright parts are black and opaque
    vec4 textureColor;
    textureColor.rgb = 1.0 - texture(textureMap, vertexIn.texCoord).rgb;
    textureColor.a = 1.0 - (textureColor.r + textureColor.g + textureColor.b);

    fragmentColor.rgb = color.rgb * mix(vec3(1.0), textureColor.rgb, textureColorScale);
    fragmentColor.a = color.a * mix(1.0, textureColor.a, textureAlphaScale);
}
