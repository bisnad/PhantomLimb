#version 150

// Surface and lines of body segments. Same calculations as the original iso_vis_segment_shader,
// except for the stripes that show the twist.

uniform vec4 color;
uniform sampler2D textureMap;
uniform float textureColorScale;
uniform float textureAlphaScale;
uniform float stripeScale; // 0: no stripes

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
    float stripeDistance;
} vertexIn;

out vec4 fragmentColor;

/// The complementary color, which stays visible on a dark background. Grey has none, so it gets black or white.
vec3 stripeColor(vec3 bodyColor)
{
    vec3 complement = 1.0 - clamp(bodyColor, 0.0, 1.0);
    float maxValue = max(complement.r, max(complement.g, complement.b));
    float minValue = min(complement.r, min(complement.g, complement.b));
    float brightness = dot(bodyColor, vec3(0.299, 0.587, 0.114));
    vec3 grey = vec3(brightness > 0.5 ? 0.0 : 1.0);

    return mix(grey, complement / max(maxValue, 0.001), smoothstep(0.1, 0.3, maxValue - minValue));
}

void main()
{
    float stripe = stripeScale * (1.0 - smoothstep(0.25, 0.35, vertexIn.stripeDistance));
    vec3 baseColor = mix(color.rgb, stripeColor(color.rgb), stripe);

    // the highlight depends on the light but not on the direction of view
    float diffuse = max(0.0, dot(normalize(vertexIn.normal), normalize(vertexIn.lightDir)));
    float specular = diffuse > 0.0 ? pow(diffuse, specularLightPow) : 0.0;

    vec4 litColor = vec4(baseColor, color.a) * (diffuse * diffuseLightScale + ambientLightScale);
    litColor.rgb += vec3(specular * specularLightScale);

    // dark parts of the texture have the color but are transparent, bright parts are black and opaque
    vec4 textureColor;
    textureColor.rgb = 1.0 - texture(textureMap, vertexIn.texCoord).rgb;
    textureColor.a = 1.0 - (textureColor.r + textureColor.g + textureColor.b);

    // the color is applied twice, as in the original
    fragmentColor.rgb = litColor.rgb * baseColor * mix(vec3(1.0), textureColor.rgb, textureColorScale);
    fragmentColor.a = litColor.a * color.a * mix(1.0, textureColor.a, textureAlphaScale);
}
