#version 150

// one color for everything

uniform vec4 color;

out vec4 fragmentColor;

void main()
{
    fragmentColor = color;
}
