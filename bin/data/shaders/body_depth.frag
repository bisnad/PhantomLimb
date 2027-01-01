#version 150

// distance from the camera, measured along the direction of view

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
    fragmentColor = vec4(vertexIn.eyeDepth, 0.0, 0.0, 1.0);
}
