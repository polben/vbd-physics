#version 430 core

struct Float3
{
    float x;
    float y;
    float z;
};

layout(std430, binding = 0) readonly buffer PositionBuffer
{
    Float3 positions[];
};

layout(std430, binding = 1) readonly buffer ColorBuffer
{
    Float3 colors[];
};

uniform mat4 u_view_projection;

out vec4 v_color;

vec3 toVec3(Float3 value)
{
    return vec3(
        value.x,
        value.y,
        value.z
    );
}

void main()
{
    int vertexIndex = gl_VertexID;

    vec3 position =
        toVec3(positions[vertexIndex]);

    vec3 color =
        toVec3(colors[vertexIndex]);

    v_color = vec4(color, 1.0);

    gl_Position =
        u_view_projection *
        vec4(position, 1.0);
}