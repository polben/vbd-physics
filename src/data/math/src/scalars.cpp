#include "scalars_math.h"

quaternion quaternion::fromTo(const quaternion& from, const quaternion& to)
    {
        return to * quaternion::inverse(from);
    }

quaternion quaternion::fromTo(const float3& from, const float3& to)
{
    float3 f = float3::normalizeSafe(from);
    float3 t = float3::normalizeSafe(to);

    float d = float3::dot(f, t);

    if(d > 0.999999f)
        return quaternion(0,0,0,1);

    if(d < -0.999999f)
    {
        float3 axis = float3::cross(float3(1,0,0), f);

        if(float3::length(axis) < 1e-6f)
            axis = float3::cross(float3(0,1,0), f);

        axis = float3::normalizeSafe(axis);

        return quaternion::fromAxisAngle(axis, 3.14159265f);
    }

    float3 axis = float3::cross(f,t);

    quaternion q(
        axis.x,
        axis.y,
        axis.z,
        1.0f + d
    );

    return quaternion::normalizeSafe(q);
}

quaternion quaternion::slerp(
    const quaternion& from,
    const quaternion& to,
    float t)
{
    quaternion q0 = quaternion::normalizeSafe(from);
    quaternion q1 = quaternion::normalizeSafe(to);

    // Cosine of the angle between the quaternions.
    float dot = quaternion::dot(q0, q1);

    // Take the shortest path.
    if (dot < 0.0f)
    {
        q1 = -q1;
        dot = -dot;
    }

    // If they're very close, use normalized lerp.
    constexpr float DOT_THRESHOLD = 0.9995f;
    if (dot > DOT_THRESHOLD)
    {
        quaternion result =
            q0 * (1.0f - t) +
            q1 * t;

        return quaternion::normalizeSafe(result);
    }

    dot = std::clamp(dot, -1.0f, 1.0f);

    float theta0 = acosf(dot);
    float theta  = theta0 * t;

    float sinTheta0 = sinf(theta0);
    float sinTheta  = sinf(theta);

    float s0 = cosf(theta) - dot * sinTheta / sinTheta0;
    float s1 = sinTheta / sinTheta0;

    return q0 * s0 + q1 * s1;
}