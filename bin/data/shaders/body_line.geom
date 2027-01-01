#version 150

// turns each line into a rectangle with a width in pixels

layout(lines) in;
layout(triangle_strip, max_vertices = 4) out;

uniform vec2 viewportSize;
uniform float lineWidth;

in VertexData
{
    vec3 normal;
    vec3 lightDir;
    vec2 texCoord;
    float eyeDepth;
    float stripeDistance;
} vertexIn[];

out VertexData
{
    vec3 normal;
    vec3 lightDir;
    vec2 texCoord;
    float eyeDepth;
    float stripeDistance;
} vertexOut;

void emitVertex(int index, vec4 position, vec2 offset)
{
    vertexOut.normal = vertexIn[index].normal;
    vertexOut.lightDir = vertexIn[index].lightDir;
    vertexOut.texCoord = vertexIn[index].texCoord;
    vertexOut.eyeDepth = vertexIn[index].eyeDepth;
    vertexOut.stripeDistance = vertexIn[index].stripeDistance;
    gl_Position = position + vec4(offset * position.w, 0.0, 0.0);
    EmitVertex();
}

void main()
{
    vec4 p0 = gl_in[0].gl_Position;
    vec4 p1 = gl_in[1].gl_Position;

    // cut off the part that lies in front of the near plane, where the projection doesn't work
    float d0 = p0.z + p0.w;
    float d1 = p1.z + p1.w;
    if (d0 <= 0.0 && d1 <= 0.0) return;
    if (d0 < 0.0) p0 = mix(p0, p1, d0 / (d0 - d1));
    else if (d1 < 0.0) p1 = mix(p1, p0, d1 / (d1 - d0));

    vec2 direction = (p1.xy / p1.w - p0.xy / p0.w) * viewportSize;
    float len = length(direction);
    if (len < 0.0001) return;
    direction /= len;

    // the visible area has a size of 2, so half the line width is one line width divided by the viewport
    vec2 offset = vec2(-direction.y, direction.x) * lineWidth / viewportSize;

    emitVertex(0, p0, offset);
    emitVertex(0, p0, -offset);
    emitVertex(1, p1, offset);
    emitVertex(1, p1, -offset);
    EndPrimitive();
}
