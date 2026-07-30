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

layout(std430, binding = 1) readonly buffer NormalBuffer
{
    Float3 normals[];
};

layout(std430, binding = 2) readonly buffer ColorBuffer
{
    Float3 colors[];
};

uniform mat4 u_view_projection;

out vec3 v_normal;
out vec3 v_color;

vec3 toVec3(Float3 v)
{
    return vec3(
        v.x,
        v.y,
        v.z);
}

void main()
{
    int vertexIndex = gl_VertexID;

    vec3 position = toVec3(positions[vertexIndex]);

    v_normal = toVec3(normals[vertexIndex]);
    v_color = toVec3(colors[vertexIndex]);

    gl_Position =
        u_view_projection *
        vec4(position, 1.0);
}