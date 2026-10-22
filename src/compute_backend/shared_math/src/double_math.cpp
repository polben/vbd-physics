#include "double_math.h"
#include <cmath>


const dvec3 dvec3::one{
    1, 1, 1
};

const dvec3 dvec3::zero{
    0, 0, 0
};

const dvec3 dvec3::gravity{
    0, -9.81, 0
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

dvec3 dvec3::operator/(double scalar)
{
    x /= scalar;
    y /= scalar;
    z /= scalar;

    return *this;
}

dvec3 dvec3::operator*(double scalar) const
{
    return dvec3(
        x * scalar,
        y * scalar,
        z * scalar
    );
}


dvec3 operator*(double scalar, const dvec3& v)
{
    return dvec3(
        v.x * scalar,
        v.y * scalar,
        v.z * scalar
    );
}


const dmat3 dmat3::identity{
    dvec3(1, 0, 0),
    dvec3(0, 1, 0),
    dvec3(0, 0, 1)
};

const dmat3 dmat3::zero{
    dvec3(0, 0, 0),
    dvec3(0, 0, 0),
    dvec3(0, 0, 0)
};

dvec3 dmat3::operator*(const dvec3& v){
    dvec3 ret;
    ret.x = c0.x * v.x + c1.x * v.y + c2.x * v.z;
    ret.y = c0.y * v.x + c1.y * v.y + c2.y * v.z;
    ret.z = c0.z * v.x + c1.z * v.y + c2.z * v.z;
    return ret;
}

dmat3 dmat3::operator*(double scalar){
    dmat3 ret;
    ret.c0 = c0 * scalar;
    ret.c1 = c1 * scalar;
    ret.c2 = c2 * scalar;
    
    return ret;
}

dmat3 dmat3::operator*=(double scalar){
    dmat3 ret;
    ret.c0 = c0 * scalar;
    ret.c1 = c1 * scalar;
    ret.c2 = c2 * scalar;
    
    return ret;
}

dmat3 dmat3::operator+=(dmat3 other){
    dmat3 ret;
    ret.c0 = c0 + other.c0;
    ret.c1 = c1 + other.c1;
    ret.c2 = c2 + other.c2;
    
    return ret;
}

dmat3 dmat3::operator-() const{
    dmat3 ret;

    ret.c0 = -c0;
    ret.c1 = -c1;
    ret.c2 = -c2;
    
    return ret;
}

dmat3 dmat3::operator-(const dmat3& mOther){
    return dmat3(c0 - mOther.c0, c1 - mOther.c1, c2 - mOther.c2);
}

dmat3 dmat3::operator+(const dmat3& mOther){
    return dmat3(c0 + mOther.c0, c1 + mOther.c1, c2 + mOther.c2);
}


dmat3 operator*(const dmat3& m, const double& scalar)
{
    dmat3 ret;
    ret.c0 = m.c0 * scalar;
    ret.c1 = m.c1 * scalar;
    ret.c2 = m.c2 * scalar;
    
    return ret;
}

dmat3 operator*(const double& scalar, const dmat3& m)
{
    dmat3 ret;
    ret.c0 = m.c0 * scalar;
    ret.c1 = m.c1 * scalar;
    ret.c2 = m.c2 * scalar;
    
    return ret;
}