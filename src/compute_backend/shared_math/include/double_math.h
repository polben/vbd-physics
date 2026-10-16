#pragma once

#include <cstddef>
#include <cmath>

struct dvec3{
    double x;
    double y;
    double z;
    double _padding;

public:
    dvec3(){
        x = 0; y = 0; z = 0;
        pad0();
    }

    dvec3(double val){
        x = val; y = val; z = val;
        pad0();
    }

    dvec3(double x, double y, double z){
        this->x = x;
        this->y = y;
        this->z = z;
        pad0();
    }

// operators
public:
    dvec3 operator-() const;

    dvec3 operator+=(const dvec3& rhs);
    dvec3 operator+(const dvec3& rhs) const;

    dvec3 operator-=(const dvec3& rhs);
    dvec3 operator-(const dvec3& rhs) const;

    dvec3 operator*=(double scalar);
    dvec3 operator/=(double scalar);
    dvec3 operator/(double scalar);
    dvec3 operator*(double scalar) const;
    double& operator[](std::size_t i) {
        return (&x)[i];
    }
    const double& operator[](std::size_t i) const {
        return (&x)[i];
    }

    [[nodiscard]] static constexpr float dot(const dvec3& a, const dvec3& b)
    {
        return a.x * b.x + a.y * b.y + a.z * b.z;
    }

private:
    // testing against opengl operators
    void pad0(){
        _padding = 0.0;
    }

//constants
public:
    static const dvec3 one;
    static const dvec3 zero;
    static const dvec3 gravity;
};

// important: binary op, this ptr would be the 3rd param
dvec3 operator*(double scalar, const dvec3& v);


struct dmat3{

public:
    dvec3 c0;
    dvec3 c1;
    dvec3 c2;

    static const dmat3 identity;
    static const dmat3 zero;

    dmat3(){
        this->c0 = dmat3::identity.c0;
        this->c1 = dmat3::identity.c1;
        this->c2 = dmat3::identity.c2;
    }

    dmat3(const dvec3& c0, const dvec3& c1, const dvec3& c2){
        this->c0 = c0;
        this->c1 = c1;
        this->c2 = c2;
    }



    
public:
    dvec3 operator*(const dvec3& v);
    dmat3 operator*(double scalar);
    dmat3 operator*=(double scalar);
    dmat3 operator-() const;
    // row, column
    double& operator()(std::size_t row, std::size_t col) {
        return (*this)[col][row];
    }

    const double& operator()(std::size_t row, std::size_t col) const {
        return (*this)[col][row];
    }

    // column access
    dvec3& operator[](std::size_t col) {
        return (&c0)[col];
    }

    const dvec3& operator[](std::size_t col) const {
        return (&c0)[col];
    }

    dmat3 operator-(const dmat3& mOther);
    dmat3 operator+(const dmat3& mOther);



};

dmat3 operator*(const dmat3& m, const double& scalar);
dmat3 operator*(const double& scalar, const dmat3& m);



static inline double dot(const dvec3& lhs, const dvec3& rhs){
    return lhs.x * rhs.x + lhs.y * rhs.y + lhs.z * rhs.z;
}
static inline double length(const dvec3& v){
    return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
}
static inline dvec3 cross(const dvec3& lhs, const dvec3& rhs){
    return {
        lhs.y * rhs.z - lhs.z * rhs.y,
        lhs.z * rhs.x - lhs.x * rhs.z,
        lhs.x * rhs.y - lhs.y * rhs.x
    };
}

static dmat3 outerProduct(dvec3 v1, dvec3 v2)
{
    return dmat3(
        dvec3(
            v1.x * v2.x,
            v1.y * v2.x,
            v1.z * v2.x
        ),
        dvec3(
            v1.x * v2.y,
            v1.y * v2.y,
            v1.z * v2.y
        ),
        dvec3(
            v1.x * v2.z,
            v1.y * v2.z,
            v1.z * v2.z
        )
    );
}


static inline dvec3 normalize(dvec3& v){
    return v / length(v);
}

struct alignas(32) idmat3 {
    dmat3 m;
    unsigned int r;
    unsigned int c;
};

static_assert(alignof(idmat3) == 32);
static_assert(sizeof(idmat3) == 128);
static_assert(offsetof(idmat3, m) == 0);
static_assert(offsetof(idmat3, r) == 96);
static_assert(offsetof(idmat3, c) == 100);

struct dvec3x2{
    dvec3 e0;
    dvec3 e1;
};

struct dvec3x4{
    dvec3 e0;
    dvec3 e1;
    dvec3 e2;
    dvec3 e3;
};

struct dmat3x2x2{
    dmat3 m00, m01;
    dmat3 m10, m11;
};

struct spring{ // same as distanceconstraint
    int a;
    int b;
    float dist;
    float lambda;
};

struct tetrahedron{
    int v0;
    int v1;
    int v2;
    int v3;
    double restVolume;
};

struct range{
    unsigned int key;
    unsigned int start;
    unsigned int end;
};