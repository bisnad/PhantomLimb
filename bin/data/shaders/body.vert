#version 150

// vertex shader for body segments and wings

uniform mat4 modelViewMatrix;
uniform mat4 projectionMatrix;
uniform vec3 lightPosition;

in vec4 position;
in vec3 normal;
in vec3 texcoord; // the third value is the distance from the stripes

out VertexData
{
    vec3 normal;
    vec3 lightDir;
    vec2 texCoord;
    float eyeDepth;
    float stripeDistance;
} vertexOut;

void main()
{
    vec4 eyePosition = modelViewMatrix * vec4(position.xyz, 1.0);

    vertexOut.normal = transpose(inverse(mat3(modelViewMatrix))) * normal;
    vertexOut.lightDir = normalize(lightPosition - eyePosition.xyz);
    vertexOut.texCoord = texcoord.xy;
    vertexOut.stripeDistance = texcoord.z;
    vertexOut.eyeDepth = -eyePosition.z;

    gl_Position = projectionMatrix * eyePosition;
}
