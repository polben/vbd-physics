#include "double_math.h"


const dvec3 dvec3::one{
    1, 1, 1
};

const dvec3 dvec3::zero{
    0, 0, 0
};

dvec3 dvec3::operator-() const
{
    return dvec3(-x, -y, -z);
}


dvec3 dvec3::operator+=(const dvec3& rhs)
{
    x += rhs.x;
    y += rhs.y;
    z += rhs.z;

    return *this;
}


dvec3 dvec3::operator+(const dvec3& rhs) const
{
    return dvec3(
        x + rhs.x,
        y + rhs.y,
        z + rhs.z
    );
}


dvec3 dvec3::operator-=(const dvec3& rhs)
{
    x -= rhs.x;
    y -= rhs.y;
    z -= rhs.z;

    return *this;
}


dvec3 dvec3::operator-(const dvec3& rhs) const
{
    return dvec3(
        x - rhs.x,
        y - rhs.y,
        z - rhs.z
    );
}


dvec3 dvec3::operator*=(double scalar)
{
    x *= scalar;
    y *= scalar;
    z *= scalar;

    return *this;
}


dvec3 dvec3::operator/=(double scalar)
{
    x /= scalar;
    y /= scalar;
    z /= scalar;

    return *this;
}



const dmat3 dmat3::identity{
    dvec3(1, 0, 0),
    dvec3(0, 1, 0),
    dvec3(0, 0, 1)
};
