#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <array>
#include <utility>
#include <vector>
#include <ostream>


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
    constexpr float3& operator+=(float3& a, const float3& b);
    constexpr float3& operator-=(float3& a, const float3& b);
    constexpr float3& operator*=(float3& a, const float3& b);
    constexpr float3& operator/=(float3& a, const float3& b);

    constexpr float3& operator*=(float3& a, float s);
    constexpr float3& operator/=(float3& a, float s);

    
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

        [[nodiscard]] static constexpr float3 abs(const float3& a)
        {
            return float3(
                std::abs(a.x),
                std::abs(a.y),
                std::abs(a.z)
            );
        }

        [[nodiscard]] static constexpr float3 min(const float3& a, const float3& b)
        {
            return float3(
                std::min(a.x, b.x),
                std::min(a.y, b.y),
                std::min(a.z, b.z)
            );
        }

        [[nodiscard]] static constexpr float3 max(const float3& a, const float3& b)
        {
            return float3(
                std::max(a.x, b.x),
                std::max(a.y, b.y),
                std::max(a.z, b.z)
            );
        }

        
    };

    inline std::ostream& operator<<(std::ostream& os, const float3& v)
    {
        return os << "float3(" << v.x << ", " << v.y << ", " << v.z << ")";
    }
    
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

    constexpr float3& operator+=(float3& a, const float3& b)
    {
        a.x += b.x;
        a.y += b.y;
        a.z += b.z;
        return a;
    }

    constexpr float3& operator-=(float3& a, const float3& b)
    {
        a.x -= b.x;
        a.y -= b.y;
        a.z -= b.z;
        return a;
    }

    constexpr float3& operator*=(float3& a, const float3& b)
    {
        a.x *= b.x;
        a.y *= b.y;
        a.z *= b.z;
        return a;
    }

    constexpr float3& operator/=(float3& a, const float3& b)
    {
        a.x /= b.x;
        a.y /= b.y;
        a.z /= b.z;
        return a;
    }

    constexpr float3& operator*=(float3& a, float s)
    {
        a.x *= s;
        a.y *= s;
        a.z *= s;
        return a;
    }

    constexpr float3& operator/=(float3& a, float s)
    {
        a.x /= s;
        a.y /= s;
        a.z /= s;
        return a;
    }

    struct edge{
    public:
        edge(){
            a = 0;
            b = 0;
        };

        edge(int a, int b) {
            this->a = a;
            this->b = b;
        }

        int a;
        int b;
    };

    struct double3{
        double x;
        double y;
        double z;

    public:
        double3(){
            x = 0;
            y = 0;
            z = 0;
        };

        double3(double x, double y, double z){
            this->x = x;
            this->y = y;
            this->z = z;
        }

        double3(const float3& fv3){
            x = fv3.x;
            y = fv3.y;
            z = fv3.z;
        }
    };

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

        

        bool operator<(const int3& other) const noexcept
        {
            return std::tie(x, y, z) < std::tie(other.x, other.y, other.z);
        }

        [[nodiscard]] static constexpr int3 min(const int3& a, const int3& b)
        {
            return int3(a.x < b.x ? a.x : b.x, a.y < b.y ? a.y : b.y, a.z < b.z ? a.z : b.z);
        }

        [[nodiscard]] static constexpr int3 max(const int3& a, const int3& b)
        {
            return int3(a.x > b.x ? a.x : b.x, a.y > b.y ? a.y : b.y, a.z > b.z ? a.z : b.z);
        }
    };

    constexpr int3& operator+=(int3& a, const int3& b)
        {
            a.x += b.x;
            a.y += b.y;
            a.z += b.z;
            return a;
        }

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

        

        [[nodiscard]] static quaternion fromTo(const quaternion& from, const quaternion& to);
        [[nodiscard]] static quaternion fromTo(const float3& from, const float3& to);
        [[nodiscard]] static quaternion slerp(const quaternion& from, const quaternion& to, float t);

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

    [[nodiscard]] constexpr quaternion operator+(
        const quaternion& a,
        const quaternion& b)
    {
        return quaternion(
            a.x + b.x,
            a.y + b.y,
            a.z + b.z,
            a.w + b.w
        );
    }

    [[nodiscard]] constexpr quaternion operator-(
        const quaternion& a,
        const quaternion& b)
    {
        return quaternion(
            a.x - b.x,
            a.y - b.y,
            a.z - b.z,
            a.w - b.w
        );
    }

    [[nodiscard]] constexpr quaternion operator*(
        const quaternion& q,
        float s)
    {
        return quaternion(
            q.x * s,
            q.y * s,
            q.z * s,
            q.w * s
        );
    }

    [[nodiscard]] constexpr quaternion operator*(
        float s,
        const quaternion& q)
    {
        return q * s;
    }

    [[nodiscard]] constexpr quaternion operator/(
        const quaternion& q,
        float s)
    {
        return quaternion(
            q.x / s,
            q.y / s,
            q.z / s,
            q.w / s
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

    struct aabb
    {
        float3 min;
        float3 max;

        constexpr aabb() = default;
        constexpr aabb(const float3& min_, const float3& max_) : min(min_), max(max_) {}

        constexpr aabb(const double3& min, const double3& max) {
            this->min = float3(min.x, min.y, min.z);
            this->max = float3(max.x, max.y, max.z);
        }

        static const aabb Inverted;
        static const aabb Infinite;
        static const aabb Zero;

        void GrowToFit(float3 position){
            min = float3::min(min, position);
            max = float3::max(max, position);
        }

        void GrowToFit(const aabb& other)
        {
            min = float3::min(min, other.min);
            max = float3::max(max, other.max);
        }

        void IntersectWith(const aabb& other)
        {
            min = float3::max(min, other.min);
            max = float3::min(max, other.max);
        }

        float3 Center(){
            return (min + max) / 2;
        }

        float3 Size(){
            return max - min;
        }

        float3 NormalAt(float3 point) const
        {
            float distMinX = fabs(point.x - min.x);
            float distMaxX = fabs(point.x - max.x);

            float distMinY = fabs(point.y - min.y);
            float distMaxY = fabs(point.y - max.y);

            float distMinZ = fabs(point.z - min.z);
            float distMaxZ = fabs(point.z - max.z);

            float bestDist = distMinX;
            float3 side = float3(-1, 0, 0);

            if (distMaxX < bestDist) {
                bestDist = distMaxX;
                side = float3(1, 0, 0);
            }

            if (distMinY < bestDist) {
                bestDist = distMinY;
                side = float3(0, -1, 0);
            }

            if (distMaxY < bestDist) {
                bestDist = distMaxY;
                side = float3(0, 1, 0);
            }

            if (distMinZ < bestDist) {
                bestDist = distMinZ;
                side = float3(0, 0, -1);
            }

            if (distMaxZ < bestDist) {
                bestDist = distMaxZ;
                side = float3(0, 0, 1);
            }

            return side;
        }
    };

    inline const aabb aabb::Inverted = aabb(
        float3(std::numeric_limits<float>::max(),
               std::numeric_limits<float>::max(),
               std::numeric_limits<float>::max()),
        float3(std::numeric_limits<float>::lowest(),
               std::numeric_limits<float>::lowest(),
               std::numeric_limits<float>::lowest())
    );

    inline const aabb aabb::Infinite = aabb(
        float3(std::numeric_limits<float>::lowest(),
               std::numeric_limits<float>::lowest(),
               std::numeric_limits<float>::lowest()),
        float3(std::numeric_limits<float>::max(),
               std::numeric_limits<float>::max(),
               std::numeric_limits<float>::max())
    );

    inline const aabb aabb::Zero = aabb(
        float3(0.0f, 0.0f, 0.0f),
        float3(0.0f, 0.0f, 0.0f)
    );

    struct particleinfo
    {
        float radius = 0.0f;
        int flag = 0;
        int bodyIndex = -1;
        float mass = -1.0f;
        float3 locality;

        static constexpr int DynamicBit = 0;
        static constexpr int SurfaceBit = 1;
        static constexpr int VisibleBit = 2;
        static constexpr int SelectedBit = 3;

        static constexpr int DynamicMask = 1 << DynamicBit;
        static constexpr int SurfaceMask = 1 << SurfaceBit;
        static constexpr int VisibleMask = 1 << VisibleBit;
        static constexpr int SelectedMask = 1 << SelectedBit;

        constexpr particleinfo() = default;

        void SetMass(float newMass)
        {
            mass = newMass;
        }

        void SetRadius(float newRadius)
        {
            radius = newRadius;
        }

        void SetBit(int mask, bool value)
        {
            if (value)
                flag |= mask;
            else
                flag &= ~mask;
        }

        void SetDynamic(bool value) { SetBit(DynamicMask, value); }
        void SetSurface(bool value) { SetBit(SurfaceMask, value); }
        void SetVisible(bool value) { SetBit(VisibleMask, value); }
        void SetSelected(bool value) { SetBit(SelectedMask, value); }

        [[nodiscard]] constexpr bool IsDynamic() const { return (flag & DynamicMask) != 0; }
        [[nodiscard]] constexpr bool IsSurface() const { return (flag & SurfaceMask) != 0; }
        [[nodiscard]] constexpr bool IsVisible() const { return (flag & VisibleMask) != 0; }
        [[nodiscard]] constexpr bool IsSelected() const { return (flag & SelectedMask) != 0; }

        void SetBodyIndex(int newBodyIndex)
        {
            bodyIndex = newBodyIndex;
        }
    };

    struct distanceconstraint
    {
        int indexA = 0;
        int indexB = 0;
        float distance = 0.0f;
        float lambda = 0.0f;

        constexpr distanceconstraint() = default;
        constexpr distanceconstraint(int indexA_, int indexB_, float distance_)
            : indexA(indexA_), indexB(indexB_), distance(distance_), lambda(0.0f) {}

        [[nodiscard]] static constexpr distanceconstraint Uniquefy(const distanceconstraint& constraint)
        {
            const int a = constraint.indexA;
            const int b = constraint.indexB;

            const int minIndex = a < b ? a : b;
            const int maxIndex = a > b ? a : b;

            return distanceconstraint(minIndex, maxIndex, constraint.distance);
        }
    };

    struct volumeconstraint
    {
        int indexA = 0;
        int indexB = 0;
        int indexC = 0;
        int indexD = 0;
        float v0 = 0.0f;
        float lambda = 0.0f;

        constexpr volumeconstraint() = default;
        constexpr volumeconstraint(int indexA_, int indexB_, int indexC_, int indexD_, float v0_)
            : indexA(indexA_),
              indexB(indexB_),
              indexC(indexC_),
              indexD(indexD_),
              v0(v0_),
              lambda(0.0f) {}
    };

    struct treenode2
    {
        int parent = 0;
        int left = 0;
        int right = 0;
        int objectindex = 0;

        constexpr treenode2() = default;
        constexpr treenode2(int parent_, int left_, int right_, int objectindex_)
            : parent(parent_), left(left_), right(right_), objectindex(objectindex_) {}
    };

    struct ellipsoid
    {
        float3 radii;
        float3 axis0;
        float3 axis1;
        float3 axis2;
        float3 eigen;
        float3 center;

        constexpr ellipsoid() = default;
        constexpr ellipsoid(
            const float3& radii_,
            const float3& axis0_,
            const float3& axis1_,
            const float3& axis2_,
            const float3& eigen_,
            const float3& center_)
            : radii(radii_),
              axis0(axis0_),
              axis1(axis1_),
              axis2(axis2_),
              eigen(eigen_),
              center(center_) {}
    };

    enum class CollisionMode
    {
        COLLISION_MODE_PARTICLE = 0,
        COLLISION_MODE_EDGE = 1,
    };

    enum class FitMode
    {
        ABSOLUTE = 0,
        INCREMENTAL = 1,
    };

    struct traceinfo_t
    {
        float tmax = 9999999.9f;
        float thit = -1.0f;
        int primitiveindex = -1;
        int hitCount = -1;

        constexpr traceinfo_t() = default;

        constexpr traceinfo_t(float tmax_, float thit_, int primitiveindex_)
            : tmax(tmax_),
              thit(thit_),
              primitiveindex(primitiveindex_),
              hitCount(-1) {}

        explicit constexpr traceinfo_t(float tmax_)
            : tmax(tmax_),
              thit(-1.0f),
              primitiveindex(-1),
              hitCount(-1) {}
    };

    using traceinfo = traceinfo_t;

    struct ray
    {
        float3 dir;
        float3 origin;
        traceinfo_t traceinfo;

        constexpr ray() = default;

        constexpr ray(const float3& dir_, const float3& origin_, float tmax)
            : dir(dir_), origin(origin_), traceinfo(tmax) {}

        [[nodiscard]] static ray NullRay()
        {
            ray ret;
            ret.origin = float3(
                std::numeric_limits<float>::max(),
                std::numeric_limits<float>::lowest(),
                std::numeric_limits<float>::lowest()
            );
            ret.dir = float3(
                std::numeric_limits<float>::lowest(),
                std::numeric_limits<float>::max(),
                std::numeric_limits<float>::lowest()
            );
            ret.traceinfo = traceinfo_t(0.0f);

            return ret;
        }

        [[nodiscard]] static bool equal(const ray& r1, const ray& r2)
        {
            return float3::ApproxEquals(r1.dir, r2.dir) &&
                   float3::ApproxEquals(r1.origin, r2.origin) &&
                   float3::ApproxEquals(float3(r1.traceinfo.tmax), float3(r2.traceinfo.tmax));
        }
    };

    struct particlebody
    {
        float3 position;
        quaternion orientation = quaternion::identity();
        float derivedMass = -1.0f;

        int particleStart = 0;
        int particleCount = 0;
        int bodyIndex = 0;

        constexpr particlebody() = default;

        particlebody(
            const float3& position_,
            const quaternion& orientation_,
            int particleStart_,
            int particleCount_,
            int bodyIndex_)
            : position(position_),
              orientation(quaternion::normalize(orientation_)),
              derivedMass(-1.0f),
              particleStart(particleStart_),
              particleCount(particleCount_),
              bodyIndex(bodyIndex_) {}
    };

    struct bodyid
    {
        int bodyNumber = 0;
        int2 particleRange;
        int2 distanceRange;
        int2 volumeRange;
        int2 edgeRange;

        float rigidness = 0.0f;
        float distanceStiffness = 0.0f;
        float volumeStiffness = 0.0f;
        float linearDampening = 0.0f;
        float structuralDampening = 0.0f;
        float collisionFriction = 0.0f;

        static const bodyid nullbody;

        bodyid(){
            bodyNumber = -1;
            particleRange = int2(-1,-1);
            distanceRange = int2(-1,-1);
            volumeRange = int2(-1,-1);
            edgeRange = int2(-1,-1);
        }

        [[nodiscard]] bool IsNull()
        {
            if(bodyNumber == -1 || particleRange.x == -1 || particleRange.y == -1 || distanceRange.x == -1 || distanceRange.y == -1 ||
                volumeRange.x == -1 || volumeRange.y == -1){
                    return true;
            }else{
                return false;
            }
        }

        [[nodiscard]] constexpr int ParticleCount() const
        {
            return particleRange.y - particleRange.x;
        }

        [[nodiscard]] constexpr int DistanceCount() const
        {
            return distanceRange.y - distanceRange.x;
        }

        [[nodiscard]] constexpr int VolumeCount() const
        {
            return volumeRange.y - volumeRange.x;
        }

        [[nodiscard]] constexpr int EdgeCount() const
        {
            return edgeRange.y - edgeRange.x;
        }

        [[nodiscard]] bool TryGetParticleIndex(int id, int& index) const
        {
            if (id >= ParticleCount())
            {
                index = -1;
                return false;
            }

            index = particleRange.x + id;
            return true;
        }

        [[nodiscard]] bool TryGetDistanceIndex(int id, int& index) const
        {
            if (id >= DistanceCount())
            {
                index = -1;
                return false;
            }

            index = distanceRange.x + id;
            return true;
        }

        [[nodiscard]] bool TryGetVolumeIndex(int id, int& index) const
        {
            if (id >= VolumeCount())
            {
                index = -1;
                return false;
            }

            index = volumeRange.x + id;
            return true;
        }
    };

    inline const bodyid bodyid::nullbody = bodyid();

    struct simulationdata
    {
        int numParticles = 0;
        int numDistances = 0;
        int numVolumes = 0;
        int numBodies = 0;
        int numJoints = 0;
    };

    struct simulationsize
    {
        int maxParticles = 0;
        int maxDistances = 0;
        int maxVolumes = 0;
        int maxBodies = 0;
        int maxJoints = 0;
        int maxRays = 0;
    };

    struct simulationsettings
    {
        float deltaTime = 0.0f;
        int substeps = 0;
        std::uint8_t gravity = 0;
        std::uint8_t collisions = 0;

        [[nodiscard]] constexpr bool Collisions() const
        {
            return collisions != 0;
        }

        [[nodiscard]] constexpr bool Gravity() const
        {
            return gravity != 0;
        }
    };

    struct joint
    {
        int bodyA = 0;
        int bodyB = 0;

        float3 localTranslationBodyA;
        float3 localTranslationBodyB;
        float3 jointPosition;

        float constrainDistance = 0.0f;

        constexpr joint() = default;

        constexpr joint(
            int bodyA_,
            int bodyB_,
            const float3& jointPos_,
            float constrainDistance_)
            : bodyA(bodyA_),
              bodyB(bodyB_),
              localTranslationBodyA(0.0f),
              localTranslationBodyB(0.0f),
              jointPosition(jointPos_),
              constrainDistance(constrainDistance_) {}
    };

    struct bodycorrection
    {
        float3 linear;
        float3 angular;
        std::uint32_t linearCount = 0;
        std::uint32_t angularCount = 0;
    };


    struct softbody
    {
        std::vector<float3> particles;
        std::vector<particleinfo> particleinfos;
        std::vector<distanceconstraint> distanceconstraints;
        std::vector<volumeconstraint> volumeconstraints;
        std::vector<std::uint32_t> neighborhoods;

        softbody() = default;

        softbody(
            std::vector<float3> particles_,
            std::vector<particleinfo> particleinfos_,
            std::vector<distanceconstraint> distanceconstraints_,
            std::vector<volumeconstraint> volumeconstraints_,
            std::vector<std::uint32_t> neighborhoods_)
            : particles(std::move(particles_)),
              particleinfos(std::move(particleinfos_)),
              distanceconstraints(std::move(distanceconstraints_)),
              volumeconstraints(std::move(volumeconstraints_)),
              neighborhoods(std::move(neighborhoods_)) {}

        static const softbody NullBody;
    };

    inline const softbody softbody::NullBody = softbody();


struct triangle{
    int a;
    int b;
    int c;

public:
    triangle(int a, int b, int c){
        this->a = a;
        this->b = b;
        this->c = c;
    }

    triangle(){
        this->a = -1;
        this->b = -1;
        this->c = -1;
    }
};