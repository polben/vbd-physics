#pragma once

#include "scalars_math.h"

#include <array>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <limits>
#include <ostream>

// ============================================================
// Combinatorics
// ============================================================

constexpr std::size_t dualBinomial(
    std::size_t n,
    std::size_t k
) {
    if (k > n) {
        return 0;
    }

    if (k > n - k) {
        k = n - k;
    }

    std::size_t result = 1;

    for (std::size_t i = 1; i <= k; ++i) {
        result *= n - (k - i);
        result /= i;
    }

    return result;
}

constexpr double dualFactorial(std::size_t n) {
    double result = 1.0;

    for (std::size_t i = 2; i <= n; ++i) {
        result *= static_cast<double>(i);
    }

    return result;
}

constexpr double dualIntegerPower(
    double value,
    std::size_t exponent
) {
    double result = 1.0;

    for (std::size_t i = 0; i < exponent; ++i) {
        result *= value;
    }

    return result;
}

// ============================================================
// DualN<Order>
//
// derivative(0) = primal value
// derivative(1) = first derivative
// derivative(2) = second derivative
// ...
//
// These are actual derivatives, not Taylor coefficients.
// ============================================================

template<std::size_t Order>
class DualN {
public:
    std::array<double, Order + 1> derivatives{};

    constexpr DualN() = default;

    // Construct a constant.
    constexpr DualN(double value) {
        derivatives[0] = value;
    }

    constexpr explicit DualN(
        const std::array<double, Order + 1>& values
    )
        : derivatives(values) {}

    [[nodiscard]]
    constexpr double value() const {
        return derivatives[0];
    }

    [[nodiscard]]
    constexpr double derivative(
        std::size_t order
    ) const {
        assert(order <= Order);
        return derivatives[order];
    }

    constexpr double& derivative(
        std::size_t order
    ) {
        assert(order <= Order);
        return derivatives[order];
    }

    constexpr void setDerivative(
        std::size_t order,
        double value
    ) {
        assert(order <= Order);
        derivatives[order] = value;
    }

    [[nodiscard]]
    constexpr bool isFinite() const {
        for (double entry : derivatives) {
            if (!std::isfinite(entry)) {
                return false;
            }
        }

        return true;
    }

    [[nodiscard]]
    static constexpr DualN constant(double value) {
        return DualN{value};
    }
};

// ============================================================
// Addition and subtraction
// ============================================================

template<std::size_t Order>
[[nodiscard]]
constexpr DualN<Order> operator+(
    const DualN<Order>& a,
    const DualN<Order>& b
) {
    DualN<Order> result;

    for (std::size_t i = 0; i <= Order; ++i) {
        result.derivatives[i] =
            a.derivatives[i] + b.derivatives[i];
    }

    return result;
}

template<std::size_t Order>
[[nodiscard]]
constexpr DualN<Order> operator-(
    const DualN<Order>& a,
    const DualN<Order>& b
) {
    DualN<Order> result;

    for (std::size_t i = 0; i <= Order; ++i) {
        result.derivatives[i] =
            a.derivatives[i] - b.derivatives[i];
    }

    return result;
}

template<std::size_t Order>
[[nodiscard]]
constexpr DualN<Order> operator-(
    const DualN<Order>& value
) {
    DualN<Order> result;

    for (std::size_t i = 0; i <= Order; ++i) {
        result.derivatives[i] =
            -value.derivatives[i];
    }

    return result;
}

// ============================================================
// Multiplication
//
// (fg)^(n) = sum C(n,k) f^(k) g^(n-k)
// ============================================================

template<std::size_t Order>
[[nodiscard]]
constexpr DualN<Order> operator*(
    const DualN<Order>& a,
    const DualN<Order>& b
) {
    DualN<Order> result;

    for (std::size_t n = 0; n <= Order; ++n) {
        double sum = 0.0;

        for (std::size_t k = 0; k <= n; ++k) {
            sum +=
                static_cast<double>(dualBinomial(n, k))
                * a.derivatives[k]
                * b.derivatives[n - k];
        }

        result.derivatives[n] = sum;
    }

    return result;
}

// ============================================================
// Scalar operations
// ============================================================

template<std::size_t Order>
[[nodiscard]]
constexpr DualN<Order> operator+(
    const DualN<Order>& value,
    double scalar
) {
    DualN<Order> result = value;
    result.derivatives[0] += scalar;
    return result;
}

template<std::size_t Order>
[[nodiscard]]
constexpr DualN<Order> operator+(
    double scalar,
    const DualN<Order>& value
) {
    return value + scalar;
}

template<std::size_t Order>
[[nodiscard]]
constexpr DualN<Order> operator-(
    const DualN<Order>& value,
    double scalar
) {
    DualN<Order> result = value;
    result.derivatives[0] -= scalar;
    return result;
}

template<std::size_t Order>
[[nodiscard]]
constexpr DualN<Order> operator-(
    double scalar,
    const DualN<Order>& value
) {
    return DualN<Order>{scalar} - value;
}

template<std::size_t Order>
[[nodiscard]]
constexpr DualN<Order> operator*(
    const DualN<Order>& value,
    double scalar
) {
    DualN<Order> result;

    for (std::size_t i = 0; i <= Order; ++i) {
        result.derivatives[i] =
            value.derivatives[i] * scalar;
    }

    return result;
}

template<std::size_t Order>
[[nodiscard]]
constexpr DualN<Order> operator*(
    double scalar,
    const DualN<Order>& value
) {
    return value * scalar;
}

template<std::size_t Order>
[[nodiscard]]
constexpr DualN<Order> operator/(
    const DualN<Order>& value,
    double scalar
) {
    assert(std::isfinite(scalar));
    assert(scalar != 0.0);

    return value * (1.0 / scalar);
}

// ============================================================
// Compound assignment
// ============================================================

template<std::size_t Order>
constexpr DualN<Order>& operator+=(
    DualN<Order>& a,
    const DualN<Order>& b
) {
    a = a + b;
    return a;
}

template<std::size_t Order>
constexpr DualN<Order>& operator-=(
    DualN<Order>& a,
    const DualN<Order>& b
) {
    a = a - b;
    return a;
}

template<std::size_t Order>
constexpr DualN<Order>& operator*=(
    DualN<Order>& a,
    const DualN<Order>& b
) {
    a = a * b;
    return a;
}

template<std::size_t Order>
constexpr DualN<Order>& operator*=(
    DualN<Order>& value,
    double scalar
) {
    value = value * scalar;
    return value;
}

template<std::size_t Order>
constexpr DualN<Order>& operator/=(
    DualN<Order>& value,
    double scalar
) {
    value = value / scalar;
    return value;
}

// ============================================================
// Reciprocal
//
// Let y = 1/x.
//
// Since x*y = 1:
//
// sum C(n,k) x^(k)y^(n-k) = 0, n > 0.
//
// Solve recursively for y^(n).
// ============================================================

template<std::size_t Order>
[[nodiscard]]
constexpr DualN<Order> reciprocal(
    const DualN<Order>& x
) {
    assert(std::isfinite(x.derivatives[0]));
    assert(x.derivatives[0] != 0.0);

    DualN<Order> result;

    result.derivatives[0] =
        1.0 / x.derivatives[0];

    for (std::size_t n = 1; n <= Order; ++n) {
        double knownTerms = 0.0;

        for (std::size_t k = 1; k <= n; ++k) {
            knownTerms +=
                static_cast<double>(dualBinomial(n, k))
                * x.derivatives[k]
                * result.derivatives[n - k];
        }

        result.derivatives[n] =
            -knownTerms / x.derivatives[0];
    }

    return result;
}

template<std::size_t Order>
[[nodiscard]]
constexpr DualN<Order> operator/(
    const DualN<Order>& numerator,
    const DualN<Order>& denominator
) {
    return numerator * reciprocal(denominator);
}

template<std::size_t Order>
[[nodiscard]]
constexpr DualN<Order> operator/(
    double numerator,
    const DualN<Order>& denominator
) {
    return DualN<Order>{numerator}
        * reciprocal(denominator);
}

template<std::size_t Order>
constexpr DualN<Order>& operator/=(
    DualN<Order>& numerator,
    const DualN<Order>& denominator
) {
    numerator = numerator / denominator;
    return numerator;
}

// ============================================================
// Square root for arbitrary Order
//
// Let y = sqrt(x), so y*y = x.
//
// For derivative order n:
//
// x^(n) = sum C(n,k)y^(k)y^(n-k)
//
// The k=0 and k=n terms together equal:
//
// 2*y(0)*y(n)
//
// Therefore:
//
// y(n) =
//   [x(n) - sum(k=1..n-1) C(n,k)y(k)y(n-k)]
//   / [2*y(0)]
// ============================================================

template<std::size_t Order>
[[nodiscard]]
inline DualN<Order> sqrt(
    const DualN<Order>& x
) {
    const double primal = x.derivatives[0];

    assert(std::isfinite(primal));
    assert(primal > 0.0);

    DualN<Order> result;

    result.derivatives[0] =
        std::sqrt(primal);

    for (std::size_t n = 1; n <= Order; ++n) {
        double knownTerms = 0.0;

        for (std::size_t k = 1; k < n; ++k) {
            knownTerms +=
                static_cast<double>(dualBinomial(n, k))
                * result.derivatives[k]
                * result.derivatives[n - k];
        }

        result.derivatives[n] =
            (
                x.derivatives[n]
                - knownTerms
            )
            / (2.0 * result.derivatives[0]);
    }

    return result;
}

// ============================================================
// Integer power
// ============================================================

template<std::size_t Order>
[[nodiscard]]
constexpr DualN<Order> pow(
    DualN<Order> base,
    unsigned int exponent
) {
    DualN<Order> result{1.0};

    while (exponent > 0) {
        if ((exponent & 1U) != 0U) {
            result *= base;
        }

        exponent >>= 1U;

        if (exponent > 0) {
            base *= base;
        }
    }

    return result;
}

// ============================================================
// Internal double-precision vector
// ============================================================

struct DualDouble3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    constexpr DualDouble3() = default;

    constexpr DualDouble3(double x, double y, double z)
        : x(x), y(y), z(z) {}

    constexpr explicit DualDouble3(const float3& value)
        : x(static_cast<double>(value.x)),
          y(static_cast<double>(value.y)),
          z(static_cast<double>(value.z)) {}
};

// ============================================================
// DualN3<Order>
// ============================================================

template<std::size_t Order>
class DualN3 {
public:
    DualN<Order> x;
    DualN<Order> y;
    DualN<Order> z;

    constexpr DualN3() = default;

    constexpr DualN3(
        const DualN<Order>& x,
        const DualN<Order>& y,
        const DualN<Order>& z
    )
        : x(x), y(y), z(z) {}

    // Constant vector.
    constexpr DualN3(const float3& value)
        : x(value.x),
          y(value.y),
          z(value.z) {}

    [[nodiscard]]
    constexpr DualDouble3 derivative(
        std::size_t order
    ) const {
        assert(order <= Order);

        return {
            x.derivatives[order],
            y.derivatives[order],
            z.derivatives[order]
        };
    }

    constexpr void setDerivative(
        std::size_t order,
        const DualDouble3& value
    ) {
        assert(order <= Order);

        x.derivatives[order] = value.x;
        y.derivatives[order] = value.y;
        z.derivatives[order] = value.z;
    }

    constexpr void setDerivative(
        std::size_t order,
        const float3& value
    ) {
        setDerivative(order, DualDouble3{value});
    }

    [[nodiscard]]
    constexpr DualDouble3 value() const {
        return derivative(0);
    }

    [[nodiscard]]
    constexpr bool isFinite() const {
        return
            x.isFinite() &&
            y.isFinite() &&
            z.isFinite();
    }
};

// ============================================================
// Dual vector arithmetic
// ============================================================

template<std::size_t Order>
[[nodiscard]]
constexpr DualN3<Order> operator+(
    const DualN3<Order>& a,
    const DualN3<Order>& b
) {
    return {
        a.x + b.x,
        a.y + b.y,
        a.z + b.z
    };
}

template<std::size_t Order>
[[nodiscard]]
constexpr DualN3<Order> operator-(
    const DualN3<Order>& a,
    const DualN3<Order>& b
) {
    return {
        a.x - b.x,
        a.y - b.y,
        a.z - b.z
    };
}

template<std::size_t Order>
[[nodiscard]]
constexpr DualN3<Order> operator-(
    const DualN3<Order>& value
) {
    return {
        -value.x,
        -value.y,
        -value.z
    };
}

template<std::size_t Order>
[[nodiscard]]
constexpr DualN3<Order> operator*(
    const DualN3<Order>& value,
    double scalar
) {
    return {
        value.x * scalar,
        value.y * scalar,
        value.z * scalar
    };
}

template<std::size_t Order>
[[nodiscard]]
constexpr DualN3<Order> operator*(
    double scalar,
    const DualN3<Order>& value
) {
    return value * scalar;
}

template<std::size_t Order>
[[nodiscard]]
constexpr DualN3<Order> operator*(
    const DualN3<Order>& value,
    const DualN<Order>& scalar
) {
    return {
        value.x * scalar,
        value.y * scalar,
        value.z * scalar
    };
}

template<std::size_t Order>
[[nodiscard]]
constexpr DualN3<Order> operator*(
    const DualN<Order>& scalar,
    const DualN3<Order>& value
) {
    return value * scalar;
}

template<std::size_t Order>
[[nodiscard]]
constexpr DualN3<Order> operator/(
    const DualN3<Order>& value,
    double scalar
) {
    return {
        value.x / scalar,
        value.y / scalar,
        value.z / scalar
    };
}

template<std::size_t Order>
[[nodiscard]]
constexpr DualN3<Order> operator/(
    const DualN3<Order>& value,
    const DualN<Order>& scalar
) {
    const DualN<Order> inverse =
        reciprocal(scalar);

    return value * inverse;
}

template<std::size_t Order>
constexpr DualN3<Order>& operator+=(
    DualN3<Order>& a,
    const DualN3<Order>& b
) {
    a = a + b;
    return a;
}

template<std::size_t Order>
constexpr DualN3<Order>& operator-=(
    DualN3<Order>& a,
    const DualN3<Order>& b
) {
    a = a - b;
    return a;
}

template<std::size_t Order>
constexpr DualN3<Order>& operator*=(
    DualN3<Order>& value,
    double scalar
) {
    value = value * scalar;
    return value;
}

// ============================================================
// Vector operations
// ============================================================

template<std::size_t Order>
[[nodiscard]]
constexpr DualN<Order> dot(
    const DualN3<Order>& a,
    const DualN3<Order>& b
) {
    return
        a.x * b.x
        + a.y * b.y
        + a.z * b.z;
}

template<std::size_t Order>
[[nodiscard]]
constexpr DualN3<Order> cross(
    const DualN3<Order>& a,
    const DualN3<Order>& b
) {
    return {
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    };
}

template<std::size_t Order>
[[nodiscard]]
constexpr DualN<Order> lengthSquared(
    const DualN3<Order>& value
) {
    return dot(value, value);
}

template<std::size_t Order>
[[nodiscard]]
inline DualN<Order> length(
    const DualN3<Order>& value
) {
    return sqrt(lengthSquared(value));
}

template<std::size_t Order>
[[nodiscard]]
inline DualN3<Order> normalize(
    const DualN3<Order>& value
) {
    return value / length(value);
}

// ============================================================
// Trajectory creation
// ============================================================

template<std::size_t Order>
[[nodiscard]]
constexpr DualN3<Order> makeTrajectory(
    const float3& position,
    const float3& velocity
) {
    DualN3<Order> result;

    result.setDerivative(0, position);

    if constexpr (Order >= 1) {
        result.setDerivative(1, velocity);
    }

    return result;
}

// ============================================================
// Diagnostics
// ============================================================

template<std::size_t Order>
inline std::ostream& operator<<(
    std::ostream& out,
    const DualN<Order>& value
) {
    out << '[';

    for (std::size_t i = 0; i <= Order; ++i) {
        if (i > 0) {
            out << ", ";
        }

        out
            << "d"
            << i
            << '='
            << value.derivatives[i];
    }

    return out << ']';
}

template<std::size_t Order>
inline std::ostream& operator<<(
    std::ostream& out,
    const DualN3<Order>& value
) {
    for (std::size_t i = 0; i <= Order; ++i) {
        if (i > 0) {
            out << '\n';
        }

        const DualDouble3 derivative =
            value.derivative(i);

        out
            << "d"
            << i
            << " = ("
            << derivative.x << ", "
            << derivative.y << ", "
            << derivative.z << ')';
    }

    return out;
}