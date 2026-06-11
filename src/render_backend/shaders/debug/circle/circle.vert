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

layout(std430, binding = 1) readonly buffer CircleDataBuffer
{
    vec4 circleData[];
};

uniform mat4 u_view_projection;

out vec2 v_quad_uv;
out vec4 v_color;

vec3 toVec3(Float3 value)
{
    return vec3(
        value.x,
        value.y,
        value.z
    );
}

vec2 getQuadCorner(int vertexIndex)
{
    if (vertexIndex == 0)
    {
        return vec2(-1.0, -1.0);
    }

    if (vertexIndex == 1)
    {
        return vec2(1.0, -1.0);
    }

    if (vertexIndex == 2)
    {
        return vec2(1.0, 1.0);
    }

    if (vertexIndex == 3)
    {
        return vec2(-1.0, -1.0);
    }

    if (vertexIndex == 4)
    {
        return vec2(1.0, 1.0);
    }

    return vec2(-1.0, 1.0);
}

void main()
{
    const int circleIndex = gl_InstanceID;
    const int quadVertexIndex = gl_VertexID;

    vec3 center = toVec3(positions[circleIndex]);

    vec4 data = circleData[circleIndex];

    float radius = data.x;
    vec3 color = data.yzw;

    /*
        Billboard orientation.

        This keeps the generated quad facing the camera.
    */
    vec3 cameraRight = normalize(vec3(
        u_view_projection[0][0],
        u_view_projection[1][0],
        u_view_projection[2][0]
    ));

    vec3 cameraUp = normalize(vec3(
        u_view_projection[0][1],
        u_view_projection[1][1],
        u_view_projection[2][1]
    ));

    vec2 corner = getQuadCorner(quadVertexIndex);

    vec3 worldPosition =
        center +
        cameraRight * corner.x * radius +
        cameraUp * corner.y * radius;

    v_quad_uv = corner;
    v_color = vec4(color, 1.0);

    gl_Position =
        u_view_projection *
        vec4(worldPosition, 1.0);
}