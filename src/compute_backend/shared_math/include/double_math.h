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

static inline double absd(double x)
{
    return x < 0.0 ? -x : x;
}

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

    static double determinant(dmat3 m) {
        return
            m[0][0] * (m[1][1] * m[2][2] - m[2][1] * m[1][2])
            - m[1][0] * (m[0][1] * m[2][2] - m[2][1] * m[0][2])
            + m[2][0] * (m[0][1] * m[1][2] - m[1][1] * m[0][2]);
    }

    static dmat3 dmat3inverse(dmat3 m) {
        double invDet = 1.0 / determinant(m);

        return dmat3(
            dvec3(
                (m[1][1] * m[2][2] - m[2][1] * m[1][2]) * invDet,
                (m[2][0] * m[1][2] - m[1][0] * m[2][2]) * invDet,
                (m[1][0] * m[2][1] - m[2][0] * m[1][1]) * invDet
            ),
            dvec3(
                (m[2][1] * m[0][2] - m[0][1] * m[2][2]) * invDet,
                (m[0][0] * m[2][2] - m[2][0] * m[0][2]) * invDet,
                (m[2][0] * m[0][1] - m[0][0] * m[2][1]) * invDet
            ),
            dvec3(
                (m[0][1] * m[1][2] - m[1][1] * m[0][2]) * invDet,
                (m[1][0] * m[0][2] - m[0][0] * m[1][2]) * invDet,
                (m[0][0] * m[1][1] - m[1][0] * m[0][1]) * invDet
            )
        );
    }

    static bool isPD(const dmat3& m, double eps = 1e-12)
    {
        // Check for finite entries.
        for (std::size_t r = 0; r < 3; ++r) {
            for (std::size_t c = 0; c < 3; ++c) {
                if (!std::isfinite(m(r, c))) {
                    return false;
                }
            }
        }

        // A real positive-definite matrix must be symmetric.
        for (std::size_t r = 0; r < 3; ++r) {
            for (std::size_t c = r + 1; c < 3; ++c) {
                if (std::abs(m(r, c) - m(c, r)) > eps) {
                    return false;
                }
            }
        }

        const double a = m(0, 0);
        const double b = m(0, 1);
        const double d = m(1, 1);

        // First leading principal minor.
        if (a <= eps) {
            return false;
        }

        // Second leading principal minor.
        const double minor2 = a * d - b * b;

        if (!std::isfinite(minor2) || minor2 <= eps) {
            return false;
        }

        // Third leading principal minor.
        const double det = determinant(m);

        if (!std::isfinite(det) || det <= eps) {
            return false;
        }

        return true;
    }


    static bool isFinite(dmat3 m){
        for (std::size_t row = 0; row < 3; ++row) {
            for (std::size_t col = 0; col < 3; ++col) {
                if (!std::isfinite(m(row, col))) {
                    return false;
                }
            }
        }

        return true;
    }


public:
    dvec3 operator*(const dvec3& v);
    dmat3 operator*(double scalar);
    dmat3 operator*=(double scalar);
    dmat3 operator+=(dmat3 other);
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

    

    dmat3 operator*(const dmat3& mOther) {
        dmat3 result(dvec3(0.0, 0.0, 0.0),
                    dvec3(0.0, 0.0, 0.0),
                    dvec3(0.0, 0.0, 0.0));

        for (std::size_t r = 0; r < 3; ++r) {
            for (std::size_t c = 0; c < 3; ++c) {
                for (std::size_t k = 0; k < 3; ++k) {
                    result(r, c) += (*this)(r, k) * mOther(k, c);
                }
            }
        }

        return result;
    }

    dmat3 operator*(const dmat3& mOther) const{
        dmat3 result(dvec3(0.0, 0.0, 0.0),
                    dvec3(0.0, 0.0, 0.0),
                    dvec3(0.0, 0.0, 0.0));

        for (std::size_t r = 0; r < 3; ++r) {
            for (std::size_t c = 0; c < 3; ++c) {
                for (std::size_t k = 0; k < 3; ++k) {
                    result(r, c) += (*this)(r, k) * mOther(k, c);
                }
            }
        }

        return result;
    }

    

};

inline bool operator==(dmat3 m1, dmat3 m2){
    double kTol = 1e-4;
    
    for(int i = 0; i < 3; i++){
        for(int j = 0; j < 3; j++){
            double diff = std::abs(m1[i][j] - m2[i][j]);
            if(diff > kTol){
                return false;
            }
        }
    }


    return true;
}

dmat3 operator*(const dmat3& m, const double& scalar);
dmat3 operator*(const double& scalar, const dmat3& m);




static constexpr double kSMALL_DOUBLE =
    -1e300;

static constexpr double kLARGE_DOUBLE =
    1e300;
static constexpr double LN2 = 0.69314718055994530942;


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

static inline double max(double v1, double v2){
    return std::max(v1, v2);
}

static inline double min(double v1, double v2){
    return std::min(v1, v2);
}

static inline double sign(double v1){
    if(v1 < 0.0){
        return -1.0;
    }else if(v1 == 0.0){
        return 0.0;
    }else{
        return 1.0;
    }
}




static inline double expd(double x)
{
    // exp(x) = 2^k * exp(r)
    // Reduce r to a small interval for faster convergence.

    const double LN2 = 0.69314718055994530942;

    int k = int(floor(x / LN2));
    double r = x - double(k) * LN2;

    double term = 1.0;
    double sum = 1.0;

    for (int i = 1; i <= 40; ++i) {
        term *= r / double(i);
        sum += term;
    }

    return ldexp(sum, k);
}

static inline double logd(double x)
{
    if (x <= 0.0) {
        return kSMALL_DOUBLE;
    }

    // Write x = m * 2^k, where m is near 1.
    int k = 0;

    while (x >= 2.0) {
        x *= 0.5;
        ++k;
    }

    while (x < 1.0) {
        x *= 2.0;
        --k;
    }

    // ln(m) = 2 * (z + z^3/3 + z^5/5 + ...)
    // where z = (m - 1) / (m + 1).

    double z = (x - 1.0) / (x + 1.0);
    double z2 = z * z;

    double term = z;
    double sum = z;

    for (int i = 1; i <= 60; ++i) {
        term *= z2;
        sum += term / double(2 * i + 1);
    }


    return 2.0 * sum + double(k) * LN2;
}

static inline double powd(double x, double power)
{
    if (power == 0.0) {
        return 1.0;
    }

    if (x == 0.0) {
        return power > 0.0 ? 0.0 : kLARGE_DOUBLE;
    }

    if (x < 0.0) {
        // General real powers of negative numbers are not
        // necessarily real. Handle integer exponents only.
        double ip = floor(power);

        if (ip != power) {
            return 0.0; // Invalid real result.
        }

        double val = power * logd(-x);
        double result = expd(val);

        // Determine whether the integer exponent is odd.
        double val3 = power * 0.5;
        double halfPower = floor(val3);

        if (power - 2.0 * halfPower != 0.0) {
            result = -result;
        }

        return result;
    }

    // todo: important: same argument problem
    double val2 = power * logd(x);
    return expd(val2);
}


static inline double clamp(double v1, double mi, double ma){
    if(v1 < mi){
        return mi;
    }

    if(v1 > ma){
        return ma;
    }

    return v1;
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


static inline dvec3 normalize(dvec3 v){
    return v / length(v);
}

struct alignas(32) idmat3 {
    dmat3 m;
    unsigned int r;
    unsigned int c;
    unsigned int elementId;

    static unsigned int hash(unsigned int row, unsigned int column) {
        const unsigned int maxval = 65534; // note: max number of nodes is 65k...
        const unsigned int N = maxval + 1;

        if (row > maxval || column > maxval) {
            return 0;
        }

        return row * N + column;
    }

};

static_assert(alignof(idmat3) == 32);
static_assert(sizeof(idmat3) == 128);
static_assert(offsetof(idmat3, m) == 0);
static_assert(offsetof(idmat3, r) == 96);
static_assert(offsetof(idmat3, c) == 100);
static_assert(offsetof(idmat3, elementId) == 104);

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

struct dmat3x4x4{
    dmat3 m00, m01, m02, m03;
    dmat3 m10, m11, m12, m13;
    dmat3 m20, m21, m22, m23;
    dmat3 m30, m31, m32, m33;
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

struct alignas(32) grabconstraint {
    unsigned int targetIndex;
    unsigned int _pads[7];
    dvec3 targetPos;
};

static_assert(alignof(grabconstraint) == 32);
static_assert(sizeof(grabconstraint) == 64);

static_assert(offsetof(grabconstraint, targetPos) == 32);
static_assert(offsetof(grabconstraint, targetIndex) == 0);

struct packed_dmat3{
    double m00, m01, m02;
    double m10, m11, m12;
    double m20, m21, m22;
};

struct packed_dvec3{
    double v0, v1, v2;
};