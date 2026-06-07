#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <array>


    struct uint2
    {
        std::uint32_t x = 0;
        std::uint32_t y = 0;

        constexpr uint2() = default;
        constexpr uint2(std::uint32_t x_, std::uint32_t y_) : x(x_), y(y_) {}
    };

    struct int2
    {
        int x = 0;
        int y = 0;

        constexpr int2() = default;
        constexpr int2(int x_, int y_) : x(x_), y(y_) {}
    };


    struct float3;
    [[nodiscard]] constexpr float3 operator+(const float3& a, const float3& b);
    [[nodiscard]] constexpr float3 operator-(const float3& a, const float3& b);
    [[nodiscard]] constexpr float3 operator*(const float3& a, const float3& b);
    [[nodiscard]] constexpr float3 operator/(const float3& a, const float3& b);
    [[nodiscard]] constexpr float3 operator*(const float3& a, float s);
    [[nodiscard]] constexpr float3 operator*(float s, const float3& a);
    [[nodiscard]] constexpr float3 operator/(const float3& a, float s);
    [[nodiscard]] constexpr float3 operator-(const float3& v);

    struct float3
    {
        float x = 0.0f;
        float y = 0.0f;
        float z = 0.0f;

        constexpr float3() = default;
        constexpr float3(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}
        explicit constexpr float3(float v) : x(v), y(v), z(v) {}

        static const float3 Zero;
        static const float3 One;
        static const float3 X;
        static const float3 Y;
        static const float3 Z;

        [[nodiscard]] float length() const
        {
            return std::sqrt(x * x + y * y + z * z);
        }

        [[nodiscard]] static float length(const float3& a)
        {
            return std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z);
        }

        [[nodiscard]] static bool ApproxEquals(const float3& a, const float3& b, float eps = 0.00001f)
        {
            return std::fabs(a.x - b.x) <= eps &&
                   std::fabs(a.y - b.y) <= eps &&
                   std::fabs(a.z - b.z) <= eps;
        }

        [[nodiscard]] static float3 normalize(const float3& v)
        {
            return v / length(v);
        }

        [[nodiscard]] static float3 normalizeSafe(const float3& v, float eps = 1e-20f)
        {
            const float len2 = v.x * v.x + v.y * v.y + v.z * v.z;
            if (len2 <= eps)
                return Zero;

            const float invLen = 1.0f / std::sqrt(len2);
            return v * invLen;
        }

        [[nodiscard]] static float distance(const float3& a, const float3& b)
        {
            return length(a - b);
        }

        [[nodiscard]] static constexpr float dot(const float3& a, const float3& b)
        {
            return a.x * b.x + a.y * b.y + a.z * b.z;
        }

        [[nodiscard]] static constexpr float3 cross(const float3& a, const float3& b)
        {
            return float3(
                a.y * b.z - a.z * b.y,
                a.z * b.x - a.x * b.z,
                a.x * b.y - a.y * b.x
            );
        }
    };

    [[nodiscard]] constexpr float3 operator+(const float3& a, const float3& b)
    {
        return float3(a.x + b.x, a.y + b.y, a.z + b.z);
    }

    [[nodiscard]] constexpr float3 operator-(const float3& a, const float3& b)
    {
        return float3(a.x - b.x, a.y - b.y, a.z - b.z);
    }

    [[nodiscard]] constexpr float3 operator*(const float3& a, const float3& b)
    {
        return float3(a.x * b.x, a.y * b.y, a.z * b.z);
    }

    [[nodiscard]] constexpr float3 operator/(const float3& a, const float3& b)
    {
        return float3(a.x / b.x, a.y / b.y, a.z / b.z);
    }

    [[nodiscard]] constexpr float3 operator*(const float3& a, float s)
    {
        return float3(a.x * s, a.y * s, a.z * s);
    }

    [[nodiscard]] constexpr float3 operator*(float s, const float3& a)
    {
        return a * s;
    }

    [[nodiscard]] constexpr float3 operator/(const float3& a, float s)
    {
        return float3(a.x / s, a.y / s, a.z / s);
    }

    [[nodiscard]] constexpr float3 operator-(const float3& v)
    {
        return float3(-v.x, -v.y, -v.z);
    }

    inline const float3 float3::Zero = float3(0.0f);
    inline const float3 float3::One  = float3(1.0f);
    inline const float3 float3::X    = float3(1.0f, 0.0f, 0.0f);
    inline const float3 float3::Y    = float3(0.0f, 1.0f, 0.0f);
    inline const float3 float3::Z    = float3(0.0f, 0.0f, 1.0f);

    struct float4
    {
        float x = 0.0f;
        float y = 0.0f;
        float z = 0.0f;
        float w = 0.0f;

        constexpr float4() = default;
        constexpr float4(float x_, float y_, float z_, float w_) : x(x_), y(y_), z(z_), w(w_) {}
        explicit constexpr float4(float v) : x(v), y(v), z(v), w(v) {}
    };

    [[nodiscard]] constexpr float4 operator+(const float4& a, const float4& b)
    {
        return float4(a.x + b.x, a.y + b.y, a.z + b.z, a.w + b.w);
    }

    [[nodiscard]] constexpr float4 operator-(const float4& a, const float4& b)
    {
        return float4(a.x - b.x, a.y - b.y, a.z - b.z, a.w - b.w);
    }

    [[nodiscard]] constexpr float4 operator*(const float4& a, const float4& b)
    {
        return float4(a.x * b.x, a.y * b.y, a.z * b.z, a.w * b.w);
    }

    [[nodiscard]] constexpr float4 operator/(const float4& a, const float4& b)
    {
        return float4(a.x / b.x, a.y / b.y, a.z / b.z, a.w / b.w);
    }

    [[nodiscard]] constexpr float4 operator*(const float4& a, float s)
    {
        return float4(a.x * s, a.y * s, a.z * s, a.w * s);
    }

    [[nodiscard]] constexpr float4 operator*(float s, const float4& a)
    {
        return a * s;
    }

    [[nodiscard]] constexpr float4 operator/(const float4& a, float s)
    {
        return float4(a.x / s, a.y / s, a.z / s, a.w / s);
    }

    [[nodiscard]] constexpr float4 operator-(const float4& v)
    {
        return float4(-v.x, -v.y, -v.z, -v.w);
    }

    struct int3
    {
        int x = 0;
        int y = 0;
        int z = 0;

        constexpr int3() = default;
        constexpr int3(int x_, int y_, int z_) : x(x_), y(y_), z(z_) {}
        explicit constexpr int3(int v) : x(v), y(v), z(v) {}
        explicit constexpr int3(const float3& v) : x(static_cast<int>(v.x)), y(static_cast<int>(v.y)), z(static_cast<int>(v.z)) {}

        [[nodiscard]] static constexpr int3 min(const int3& a, const int3& b)
        {
            return int3(a.x < b.x ? a.x : b.x, a.y < b.y ? a.y : b.y, a.z < b.z ? a.z : b.z);
        }

        [[nodiscard]] static constexpr int3 max(const int3& a, const int3& b)
        {
            return int3(a.x > b.x ? a.x : b.x, a.y > b.y ? a.y : b.y, a.z > b.z ? a.z : b.z);
        }
    };

    [[nodiscard]] constexpr int3 operator+(const int3& a, const int3& b)
    {
        return int3(a.x + b.x, a.y + b.y, a.z + b.z);
    }

    [[nodiscard]] constexpr int3 operator-(const int3& a, const int3& b)
    {
        return int3(a.x - b.x, a.y - b.y, a.z - b.z);
    }

    [[nodiscard]] constexpr int3 operator*(const int3& a, const int3& b)
    {
        return int3(a.x * b.x, a.y * b.y, a.z * b.z);
    }

    [[nodiscard]] constexpr int3 operator/(const int3& a, const int3& b)
    {
        return int3(a.x / b.x, a.y / b.y, a.z / b.z);
    }

    [[nodiscard]] constexpr int3 operator*(const int3& a, int s)
    {
        return int3(a.x * s, a.y * s, a.z * s);
    }

    [[nodiscard]] constexpr int3 operator*(int s, const int3& a)
    {
        return a * s;
    }

    [[nodiscard]] constexpr int3 operator/(const int3& a, int s)
    {
        return int3(a.x / s, a.y / s, a.z / s);
    }

    [[nodiscard]] constexpr int3 operator-(const int3& v)
    {
        return int3(-v.x, -v.y, -v.z);
    }

    struct mat3;

    struct quaternion
    {
        float x = 0.0f;
        float y = 0.0f;
        float z = 0.0f;
        float w = 1.0f;

        constexpr quaternion() = default;
        constexpr quaternion(float x_, float y_, float z_, float w_) : x(x_), y(y_), z(z_), w(w_) {}

        [[nodiscard]] static constexpr quaternion identity()
        {
            return quaternion(0.0f, 0.0f, 0.0f, 1.0f);
        }

        static const quaternion Identity;


        [[nodiscard]] static constexpr float dot(const quaternion& a, const quaternion& b)
        {
            return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
        }

        [[nodiscard]] static float length(const quaternion& q)
        {
            return std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
        }

        [[nodiscard]] static quaternion normalize(const quaternion& q)
        {
            const float len = length(q);
            return quaternion(q.x / len, q.y / len, q.z / len, q.w / len);
        }

        [[nodiscard]] static quaternion normalizeSafe(const quaternion& q, float eps = 1e-20f)
        {
            const float len2 = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
            if (len2 <= eps)
                return identity();

            const float invLen = 1.0f / std::sqrt(len2);
            return quaternion(q.x * invLen, q.y * invLen, q.z * invLen, q.w * invLen);
        }

        [[nodiscard]] static constexpr quaternion conjugate(const quaternion& q)
        {
            return quaternion(-q.x, -q.y, -q.z, q.w);
        }

        [[nodiscard]] static constexpr quaternion negate(const quaternion& q)
        {
            return quaternion(-q.x, -q.y, -q.z, -q.w);
        }

        [[nodiscard]] static float3 rotate(const quaternion& q, const float3& v)
        {
            const float3 qxyz(q.x, q.y, q.z);
            const float3 t = 2.0f * float3::cross(qxyz, v);
            return v + q.w * t + float3::cross(qxyz, t);
        }

        [[nodiscard]] static quaternion fromAxisAngle(const float3& axis, float angle)
        {
            const float axisLen2 = float3::dot(axis, axis);
            if (axisLen2 <= 1e-20f)
                return identity();

            const float half = angle * 0.5f;
            const float s = std::sin(half);
            const float3 na = float3::normalizeSafe(axis);

            return quaternion(na.x * s, na.y * s, na.z * s, std::cos(half));
        }

        [[nodiscard]] static quaternion fromAngularVelocity(const float3& omega, float dt)
        {
            const float angle = float3::length(omega) * dt;
            if (angle < 1e-6f)
                return identity();

            const float3 axis = float3::normalizeSafe(omega);
            return fromAxisAngle(axis, angle);
        }

        [[nodiscard]] static quaternion inverse(const quaternion& q)
        {
            const float len2 = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
            if (len2 <= 1e-20f)
                return identity();

            const float invLen2 = 1.0f / len2;
            return quaternion(-q.x * invLen2, -q.y * invLen2, -q.z * invLen2, q.w * invLen2);
        }

        [[nodiscard]] static mat3 toMatrix(quaternion q);
        [[nodiscard]] static mat3 fromQuaternion(const quaternion& q);
        [[nodiscard]] static quaternion fromMatrix(const mat3& m);
    };

    inline const quaternion quaternion::Identity =
        quaternion(0.0f, 0.0f, 0.0f, 1.0f);

    [[nodiscard]] constexpr quaternion operator*(const quaternion& a, const quaternion& b)
    {
        return quaternion(
            a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
            a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z
        );
    }

    [[nodiscard]] constexpr quaternion operator-(const quaternion& q)
    {
        return quaternion(-q.x, -q.y, -q.z, -q.w);
    }

    [[nodiscard]] inline float3 operator*(const quaternion& q, const float3& v)
    {
        return quaternion::rotate(q, v);
    }

    struct mat3
    {
        // Column-major layout, matching the original C# code:
        // c0 = first column, c1 = second column, c2 = third column.
        float3 c0;
        float3 c1;
        float3 c2;

        constexpr mat3() = default;
        constexpr mat3(const float3& c0_, const float3& c1_, const float3& c2_) : c0(c0_), c1(c1_), c2(c2_) {}

        [[nodiscard]] static constexpr mat3 identity()
        {
            return mat3(
                float3(1.0f, 0.0f, 0.0f),
                float3(0.0f, 1.0f, 0.0f),
                float3(0.0f, 0.0f, 1.0f)
            );
        }

        [[nodiscard]] static constexpr mat3 zero()
        {
            return mat3(float3(0.0f), float3(0.0f), float3(0.0f));
        }

        [[nodiscard]] static constexpr mat3 fromElements(
            float m00, float m01, float m02,
            float m10, float m11, float m12,
            float m20, float m21, float m22)
        {
            return mat3(
                float3(m00, m10, m20),
                float3(m01, m11, m21),
                float3(m02, m12, m22)
            );
        }

        [[nodiscard]] static constexpr mat3 transpose(const mat3& m)
        {
            return mat3(
                float3(m.c0.x, m.c1.x, m.c2.x),
                float3(m.c0.y, m.c1.y, m.c2.y),
                float3(m.c0.z, m.c1.z, m.c2.z)
            );
        }

        [[nodiscard]] static constexpr float trace(const mat3& m)
        {
            return m.c0.x + m.c1.y + m.c2.z;
        }

        [[nodiscard]] static constexpr float determinant(const mat3& m)
        {
            const float m00 = m.c0.x, m01 = m.c1.x, m02 = m.c2.x;
            const float m10 = m.c0.y, m11 = m.c1.y, m12 = m.c2.y;
            const float m20 = m.c0.z, m21 = m.c1.z, m22 = m.c2.z;

            return
                m00 * (m11 * m22 - m12 * m21) -
                m01 * (m10 * m22 - m12 * m20) +
                m02 * (m10 * m21 - m11 * m20);
        }

        [[nodiscard]] static mat3 inverse(const mat3& m)
        {
            const float m00 = m.c0.x, m01 = m.c1.x, m02 = m.c2.x;
            const float m10 = m.c0.y, m11 = m.c1.y, m12 = m.c2.y;
            const float m20 = m.c0.z, m21 = m.c1.z, m22 = m.c2.z;

            const float c00 = m11 * m22 - m12 * m21;
            const float c01 = -(m10 * m22 - m12 * m20);
            const float c02 = m10 * m21 - m11 * m20;

            const float c10 = -(m01 * m22 - m02 * m21);
            const float c11 = m00 * m22 - m02 * m20;
            const float c12 = -(m00 * m21 - m01 * m20);

            const float c20 = m01 * m12 - m02 * m11;
            const float c21 = -(m00 * m12 - m02 * m10);
            const float c22 = m00 * m11 - m01 * m10;

            const float det = m00 * c00 + m01 * c01 + m02 * c02;
            const float invDet = 1.0f / det;

            return mat3(
                float3(c00, c01, c02) * invDet,
                float3(c10, c11, c12) * invDet,
                float3(c20, c21, c22) * invDet
            );
        }

        [[nodiscard]] static mat3 inverseSafe(const mat3& m, float eps = 1e-8f)
        {
            const float det = determinant(m);
            if (std::fabs(det) <= eps)
                return identity();

            return inverse(m);
        }

        [[nodiscard]] static mat3 inverseTransposeSafe(const mat3& m, float eps = 1e-8f)
        {
            return transpose(inverseSafe(m, eps));
        }

        [[nodiscard]] static constexpr mat3 outerProduct(const float3& a, const float3& b)
        {
            return mat3(
                float3(a.x * b.x, a.y * b.x, a.z * b.x),
                float3(a.x * b.y, a.y * b.y, a.z * b.y),
                float3(a.x * b.z, a.y * b.z, a.z * b.z)
            );
        }

        [[nodiscard]] static constexpr float3 getColumn(const mat3& m, int i)
        {
            return i == 0 ? m.c0 : (i == 1 ? m.c1 : m.c2);
        }

        static void setColumn(mat3& m, int i, const float3& v)
        {
            if (i == 0)
                m.c0 = v;
            else if (i == 1)
                m.c1 = v;
            else
                m.c2 = v;
        }

        [[nodiscard]] static mat3 orthonormalizeColumns(const mat3& m)
        {
            float3 x = float3::normalizeSafe(m.c0);

            float3 y = m.c1 - x * float3::dot(x, m.c1);
            y = float3::normalizeSafe(y);

            float3 z = float3::cross(x, y);
            const float zLen2 = float3::dot(z, z);

            if (zLen2 <= 1e-20f)
            {
                const float3 refAxis = std::fabs(x.x) < 0.9f
                    ? float3(1.0f, 0.0f, 0.0f)
                    : float3(0.0f, 1.0f, 0.0f);

                z = float3::normalizeSafe(float3::cross(x, refAxis));
                y = float3::cross(z, x);
            }
            else
            {
                z = float3::normalizeSafe(z);
            }

            return mat3(x, y, z);
        }
    };

    [[nodiscard]] constexpr float3 operator*(const mat3& m, const float3& v)
    {
        return float3(
            m.c0.x * v.x + m.c1.x * v.y + m.c2.x * v.z,
            m.c0.y * v.x + m.c1.y * v.y + m.c2.y * v.z,
            m.c0.z * v.x + m.c1.z * v.y + m.c2.z * v.z
        );
    }

    [[nodiscard]] constexpr mat3 operator*(const mat3& a, const mat3& b)
    {
        return mat3(a * b.c0, a * b.c1, a * b.c2);
    }

    [[nodiscard]] constexpr mat3 operator+(const mat3& a, const mat3& b)
    {
        return mat3(a.c0 + b.c0, a.c1 + b.c1, a.c2 + b.c2);
    }

    [[nodiscard]] constexpr mat3 operator-(const mat3& a, const mat3& b)
    {
        return mat3(a.c0 - b.c0, a.c1 - b.c1, a.c2 - b.c2);
    }

    [[nodiscard]] constexpr mat3 operator*(const mat3& a, float s)
    {
        return mat3(a.c0 * s, a.c1 * s, a.c2 * s);
    }

    [[nodiscard]] constexpr mat3 operator*(float s, const mat3& a)
    {
        return a * s;
    }

    [[nodiscard]] constexpr mat3 operator/(const mat3& a, float s)
    {
        return mat3(a.c0 / s, a.c1 / s, a.c2 / s);
    }

    

    inline mat3 quaternion::toMatrix(quaternion q)
    {
        q = normalizeSafe(q);

        const float x = q.x, y = q.y, z = q.z, w = q.w;

        const float xx = x * x;
        const float yy = y * y;
        const float zz = z * z;

        const float xy = x * y;
        const float xz = x * z;
        const float yz = y * z;

        const float wx = w * x;
        const float wy = w * y;
        const float wz = w * z;

        return mat3(
            float3(1.0f - 2.0f * (yy + zz), 2.0f * (xy + wz),       2.0f * (xz - wy)),
            float3(2.0f * (xy - wz),       1.0f - 2.0f * (xx + zz), 2.0f * (yz + wx)),
            float3(2.0f * (xz + wy),       2.0f * (yz - wx),       1.0f - 2.0f * (xx + yy))
        );
    }

    inline mat3 quaternion::fromQuaternion(const quaternion& q)
    {
        return toMatrix(q);
    }

    inline quaternion quaternion::fromMatrix(const mat3& m)
    {
        const float m00 = m.c0.x, m01 = m.c1.x, m02 = m.c2.x;
        const float m10 = m.c0.y, m11 = m.c1.y, m12 = m.c2.y;
        const float m20 = m.c0.z, m21 = m.c1.z, m22 = m.c2.z;

        const float trace = m00 + m11 + m22;

        quaternion q;
        if (trace > 0.0f)
        {
            const float s = std::sqrt(trace + 1.0f) * 2.0f;
            q = quaternion((m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s, 0.25f * s);
        }
        else if (m00 > m11 && m00 > m22)
        {
            const float s = std::sqrt(1.0f + m00 - m11 - m22) * 2.0f;
            q = quaternion(0.25f * s, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s);
        }
        else if (m11 > m22)
        {
            const float s = std::sqrt(1.0f + m11 - m00 - m22) * 2.0f;
            q = quaternion((m01 + m10) / s, 0.25f * s, (m12 + m21) / s, (m02 - m20) / s);
        }
        else
        {
            const float s = std::sqrt(1.0f + m22 - m00 - m11) * 2.0f;
            q = quaternion((m02 + m20) / s, (m12 + m21) / s, 0.25f * s, (m10 - m01) / s);
        }

        return normalizeSafe(q);
    }

    struct mat4
{
    // Column-major layout:
    // c0 = first column, c1 = second column, c2 = third column, c3 = fourth column.
    float4 c0;
    float4 c1;
    float4 c2;
    float4 c3;

    constexpr mat4() = default;

    constexpr mat4(
        const float4& c0_,
        const float4& c1_,
        const float4& c2_,
        const float4& c3_)
        : c0(c0_), c1(c1_), c2(c2_), c3(c3_) {}

    static const mat4 Identity;
    static const mat4 Zero;

    [[nodiscard]] static constexpr mat4 identity()
    {
        return mat4(
            float4(1.0f, 0.0f, 0.0f, 0.0f),
            float4(0.0f, 1.0f, 0.0f, 0.0f),
            float4(0.0f, 0.0f, 1.0f, 0.0f),
            float4(0.0f, 0.0f, 0.0f, 1.0f)
        );
    }

    [[nodiscard]] static constexpr mat4 zero()
    {
        return mat4(
            float4(0.0f),
            float4(0.0f),
            float4(0.0f),
            float4(0.0f)
        );
    }

    [[nodiscard]] static constexpr mat4 fromElements(
        float m00, float m01, float m02, float m03,
        float m10, float m11, float m12, float m13,
        float m20, float m21, float m22, float m23,
        float m30, float m31, float m32, float m33)
    {
        return mat4(
            float4(m00, m10, m20, m30),
            float4(m01, m11, m21, m31),
            float4(m02, m12, m22, m32),
            float4(m03, m13, m23, m33)
        );
    }

    [[nodiscard]] static constexpr mat4 transpose(const mat4& m)
    {
        return mat4(
            float4(m.c0.x, m.c1.x, m.c2.x, m.c3.x),
            float4(m.c0.y, m.c1.y, m.c2.y, m.c3.y),
            float4(m.c0.z, m.c1.z, m.c2.z, m.c3.z),
            float4(m.c0.w, m.c1.w, m.c2.w, m.c3.w)
        );
    }

    [[nodiscard]] static constexpr mat4 fromMat3(const mat3& m)
    {
        return mat4(
            float4(m.c0.x, m.c0.y, m.c0.z, 0.0f),
            float4(m.c1.x, m.c1.y, m.c1.z, 0.0f),
            float4(m.c2.x, m.c2.y, m.c2.z, 0.0f),
            float4(0.0f,   0.0f,   0.0f,   1.0f)
        );
    }

    [[nodiscard]] static constexpr mat4 fromRotationTranslation(
        const mat3& rotation,
        const float3& translation)
    {
        return mat4(
            float4(rotation.c0.x, rotation.c0.y, rotation.c0.z, 0.0f),
            float4(rotation.c1.x, rotation.c1.y, rotation.c1.z, 0.0f),
            float4(rotation.c2.x, rotation.c2.y, rotation.c2.z, 0.0f),
            float4(translation.x, translation.y, translation.z, 1.0f)
        );
    }

    [[nodiscard]] static constexpr mat4 translation(const float3& t)
    {
        return mat4(
            float4(1.0f, 0.0f, 0.0f, 0.0f),
            float4(0.0f, 1.0f, 0.0f, 0.0f),
            float4(0.0f, 0.0f, 1.0f, 0.0f),
            float4(t.x,   t.y,   t.z,   1.0f)
        );
    }

    [[nodiscard]] static mat4 viewFromCamera(
        const mat3& cameraRotation,
        const float3& cameraPosition)
    {
        const mat3 invRotation = mat3::transpose(cameraRotation);
        const float3 invTranslation = -(invRotation * cameraPosition);

        return fromRotationTranslation(invRotation, invTranslation);
    }

    [[nodiscard]] static mat4 perspective(
        float fovYRadians,
        float aspect,
        float nearPlane,
        float farPlane)
    {
        const float f = 1.0f / std::tan(fovYRadians * 0.5f);

        return mat4(
            float4(f / aspect, 0.0f, 0.0f,                                                   0.0f),
            float4(0.0f,       f,    0.0f,                                                   0.0f),
            float4(0.0f,       0.0f, (farPlane + nearPlane) / (nearPlane - farPlane),        -1.0f),
            float4(0.0f,       0.0f, (2.0f * farPlane * nearPlane) / (nearPlane - farPlane),  0.0f)
        );
    }

    [[nodiscard]] constexpr std::array<float, 16> toArray() const
    {
        return {
            c0.x, c0.y, c0.z, c0.w,
            c1.x, c1.y, c1.z, c1.w,
            c2.x, c2.y, c2.z, c2.w,
            c3.x, c3.y, c3.z, c3.w
        };
    }
};

inline const mat4 mat4::Identity = mat4::identity();
inline const mat4 mat4::Zero = mat4::zero();

[[nodiscard]] constexpr float4 operator*(const mat4& m, const float4& v)
{
    return float4(
        m.c0.x * v.x + m.c1.x * v.y + m.c2.x * v.z + m.c3.x * v.w,
        m.c0.y * v.x + m.c1.y * v.y + m.c2.y * v.z + m.c3.y * v.w,
        m.c0.z * v.x + m.c1.z * v.y + m.c2.z * v.z + m.c3.z * v.w,
        m.c0.w * v.x + m.c1.w * v.y + m.c2.w * v.z + m.c3.w * v.w
    );
}

[[nodiscard]] constexpr mat4 operator*(const mat4& a, const mat4& b)
{
    return mat4(
        a * b.c0,
        a * b.c1,
        a * b.c2,
        a * b.c3
    );
}

[[nodiscard]] constexpr mat4 operator+(const mat4& a, const mat4& b)
{
    return mat4(
        a.c0 + b.c0,
        a.c1 + b.c1,
        a.c2 + b.c2,
        a.c3 + b.c3
    );
}

[[nodiscard]] constexpr mat4 operator-(const mat4& a, const mat4& b)
{
    return mat4(
        a.c0 - b.c0,
        a.c1 - b.c1,
        a.c2 - b.c2,
        a.c3 - b.c3
    );
}

[[nodiscard]] constexpr mat4 operator*(const mat4& m, float s)
{
    return mat4(
        m.c0 * s,
        m.c1 * s,
        m.c2 * s,
        m.c3 * s
    );
}

[[nodiscard]] constexpr mat4 operator*(float s, const mat4& m)
{
    return m * s;
}

[[nodiscard]] constexpr mat4 operator/(const mat4& m, float s)
{
    return mat4(
        m.c0 / s,
        m.c1 / s,
        m.c2 / s,
        m.c3 / s
    );
}

