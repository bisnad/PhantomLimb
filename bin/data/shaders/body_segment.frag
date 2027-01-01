#version 150

// Surface and lines of body segments. Same calculations as the original iso_vis_segment_shader.

uniform vec4 color;
uniform sampler2D textureMap;
uniform float textureColorScale;
uniform float textureAlphaScale;

uniform float diffuseLightScale;
uniform float ambientLightScale;
uniform float specularLightScale;
uniform float specularLightPow;

in VertexData
{
    vec3 normal;
    vec3 lightDir;
    vec2 texCoord;
    float eyeDepth;
} vertexIn;

out vec4 fragmentColor;

void main()
{
    // the highlight depends on the light but not on the direction of view
    float diffuse = max(0.0, dot(normalize(vertexIn.normal), normalize(vertexIn.lightDir)));
    float specular = diffuse > 0.0 ? pow(diffuse, specularLightPow) : 0.0;

    vec4 litColor = color * (diffuse * diffuseLightScale + ambientLightScale);
    litColor.rgb += vec3(specular * specularLightScale);

    // dark parts of the texture have the color but are transparent, bright parts are black and opaque
    vec4 textureColor;
    textureColor.rgb = 1.0 - texture(textureMap, vertexIn.texCoord).rgb;
    textureColor.a = 1.0 - (textureColor.r + textureColor.g + textureColor.b);

    // the color is applied twice, as in the original
    fragmentColor.rgb = litColor.rgb * color.rgb * mix(vec3(1.0), textureColor.rgb, textureColorScale);
    fragmentColor.a = litColor.a * color.a * mix(1.0, textureColor.a, textureAlphaScale);
}
