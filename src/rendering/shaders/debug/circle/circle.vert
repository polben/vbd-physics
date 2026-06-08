#version 430 core

struct Float3
{
    float x;
    float y;
    float z;
};

struct ParticleInfo
{
    float radius;
    int flag;
    int bodyIndex;
    float mass;
    Float3 locality;
};

layout(std430, binding = 0) readonly buffer PositionBuffer
{
    Float3 positions[];
};

layout(std430, binding = 1) readonly buffer ParticleInfoBuffer
{
    ParticleInfo particleInfos[];
};

uniform mat4 u_view_projection;

out vec2 v_quad_uv;
out vec4 v_color;
flat out int v_flags;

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
    /*
        Two triangles:

        0: (-1, -1)
        1: ( 1, -1)
        2: ( 1,  1)

        3: (-1, -1)
        4: ( 1,  1)
        5: (-1,  1)
    */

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
    const int particleIndex = gl_InstanceID;
    const int quadVertexIndex = gl_VertexID;

    ParticleInfo info = particleInfos[particleIndex];

    vec3 center = toVec3(positions[particleIndex]);

    /*
        Since this is a billboard, we offset in view-projection clip space
        indirectly by using camera right/up in world space.

        For a typical OpenGL column-major view-projection matrix:
        - camera right can be approximated from column 0
        - camera up can be approximated from column 1

        This works well for standard camera matrices.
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
        cameraRight * corner.x * info.radius +
        cameraUp * corner.y * info.radius;

    v_quad_uv = corner;

    /*
        Temporary test color.
        Uses particleinfo.locality as RGB.
    */
    v_color = vec4(
        toVec3(info.locality),
        1.0
    );

    v_flags = info.flag;

    gl_Position =
        u_view_projection *
        vec4(worldPosition, 1.0);
}