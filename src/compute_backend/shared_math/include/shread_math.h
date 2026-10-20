#pragma once

#include "double_math.h"

namespace SharedMath {

    static constexpr double kMaxMass = 1234567.1234567;

    
    static constexpr double kPI =
        3.1415926535897932384626433832795;

    static constexpr double kTWO_PI =
        6.283185307179586476925286766559;

    static constexpr double kHALF_PI =
        1.5707963267948966192313216916398;

    static constexpr double kTWO_PI_OVER_THREE =
        2.0943951023931954923084289221863;
    
    

    // ------------------------------------------------------------
    // Basic helpers
    // ------------------------------------------------------------

    

    static double det3(dvec3 a, dvec3 b, dvec3 c)
    {
        return dot(a, cross(b, c));
    }


    // ------------------------------------------------------------
    // Cube root
    // ------------------------------------------------------------

    static double cbrt_signed(double x)
    {
        if (x == 0.0) {
            return 0.0;
        }

        double oneThird = 1.0 / 3.0;
        // todo: important: cannot parse 1.0 / 3.0, counts as 2 arguments
        double v1 = -powd(-x, oneThird);
        double v2 = powd( x, oneThird);

        return x < 0.0
            ? v1
            : v2;
    }


    // ------------------------------------------------------------
    // Custom cosine
    //
    // Taylor series:
    //
    // cos(x) = 1 - x^2/2! + x^4/4! - ...
    //
    // Reduce the input to [-PI, PI] first.
    // ------------------------------------------------------------

    static double my_cos(double x)
    {
        

        x -= floor((x + kPI) / kTWO_PI) * kTWO_PI;

        double x2 = x * x;

        double term = 1.0;
        double sum = 1.0;

        for (int n = 1; n <= 20; ++n) {
            term *= -x2 /
                (double(2 * n - 1) * double(2 * n));

            sum += term;
        }

        return sum;
    }


    // ------------------------------------------------------------
    // Custom arcsine
    //
    // asin(x) = x + x^3/6 + 3x^5/40 + ...
    //
    // This series converges for |x| <= 1, but slowly near
    // the endpoints. Our acos implementation transforms its
    // input to keep the arcsine argument <= 1/sqrt(2).
    // ------------------------------------------------------------

    static double my_asin_series(double x)
    {
        double x2 = x * x;

        double term = x;
        double sum = x;

        for (int n = 1; n <= 100; ++n) {
            term *= x2 *
                double(2 * n - 1) *
                double(2 * n - 1) /
                (
                    double(2 * n) *
                    double(2 * n + 1)
                );

            sum += term;
        }

        return sum;
    }


    // ------------------------------------------------------------
    // Custom arccosine
    //
    // acos(x) = 2 asin(sqrt((1-x)/2)), x >= 0
    //
    // acos(-x) = PI - acos(x)
    // ------------------------------------------------------------

    static double my_acos(double x)
    {
        x = clamp(x, -1.0, 1.0);

        bool negative = x < 0.0;
        double ax = negative ? -x : x;

        double u = sqrt(max(0.0, (1.0 - ax) * 0.5));

        double result = 2.0 * my_asin_series(u);

        return negative ? kPI - result : result;
    }



    // ------------------------------------------------------------
    // Time of inversion
    //
    // x_i(t) = x_i + t * dx_i
    //
    // The displacement is the FULL proposed displacement.
    //
    // Returns the earliest degeneracy fraction in [0, 1].
    // Returns 1.0 if no positive degeneracy is found during
    // the proposed motion.
    // ------------------------------------------------------------

    static double time_of_inversion(
        dvec3 x0, dvec3 x1, dvec3 x2, dvec3 x3,
        dvec3 dx0, dvec3 dx1, dvec3 dx2, dvec3 dx3)
    {
        const double EPS = 1e-14;

        // --------------------------------------------------------
        // Relative positions and displacements.
        //
        // Translation of the entire tetrahedron does not affect
        // its volume, so use vertex 0 as the reference.
        // --------------------------------------------------------

        dvec3 e1 = x1 - x0;
        dvec3 e2 = x2 - x0;
        dvec3 e3 = x3 - x0;

        dvec3 w1 = dx1 - dx0;
        dvec3 w2 = dx2 - dx0;
        dvec3 w3 = dx3 - dx0;


        // --------------------------------------------------------
        // Signed volume polynomial:
        //
        // F(t) = a*t^3 + b*t^2 + c*t + d
        //
        // F(t) is six times the signed volume.
        // --------------------------------------------------------

        double a = det3(w1, w2, w3);

        double b =
            det3(w1, w2, e3) +
            det3(w1, e2, w3) +
            det3(e1, w2, w3);

        double c =
            det3(w1, e2, e3) +
            det3(e1, w2, e3) +
            det3(e1, e2, w3);

        double d = det3(e1, e2, e3);


        // --------------------------------------------------------
        // Initial degeneracy.
        // --------------------------------------------------------

        if (d == 0.0) {
            return 0.0;
        }


        // --------------------------------------------------------
        // Normalize polynomial coefficients.
        //
        // The roots do not change when all coefficients are
        // divided by the same nonzero constant.
        // --------------------------------------------------------

        double scale = max(
            max(absd(a), absd(b)),
            max(absd(c), absd(d))
        );

        if (scale == 0.0) {
            return 0.0;
        }

        a /= scale;
        b /= scale;
        c /= scale;
        d /= scale;


        // --------------------------------------------------------
        // Linear case:
        //
        // c*t + d = 0
        // --------------------------------------------------------

        if (absd(a) <= EPS && absd(b) <= EPS) {
            if (absd(c) <= EPS) {
                return 1.0;
            }

            double t = -d / c;

            if (t > 0.0 && t <= 1.0) {
                return t;
            }

            return 1.0;
        }


        // --------------------------------------------------------
        // Quadratic case:
        //
        // b*t^2 + c*t + d = 0
        // --------------------------------------------------------

        if (absd(a) <= EPS) {
            double disc = c * c - 4.0 * b * d;

            if (disc < 0.0) {
                return 1.0;
            }

            double sqrtDisc = sqrt(max(0.0, disc));

            double q = -0.5 * (
                c + (c >= 0.0 ? sqrtDisc : -sqrtDisc)
            );

            double t1;
            double t2;

            if (absd(q) > EPS) {
                t1 = q / b;
                t2 = d / q;
            } else {
                t1 = -c / (2.0 * b);
                t2 = t1;
            }

            double toi = 1.0;

            if (t1 > 0.0 && t1 <= 1.0) {
                toi = min(toi, t1);
            }

            if (t2 > 0.0 && t2 <= 1.0) {
                toi = min(toi, t2);
            }

            return toi;
        }


        // --------------------------------------------------------
        // Cubic case.
        //
        // a*t^3 + b*t^2 + c*t + d = 0
        //
        // Normalize to:
        //
        // t^3 + p2*t^2 + p1*t + p0 = 0
        // --------------------------------------------------------

        double p2 = b / a;
        double p1 = c / a;
        double p0 = d / a;

        // Depressed cubic:
        //
        // y^3 + p*y + q = 0
        //
        // t = y - p2/3

        double p = p1 - p2 * p2 / 3.0;

        double q =
            2.0 * p2 * p2 * p2 / 27.0
            - p2 * p1 / 3.0
            + p0;

        double halfQ = q * 0.5;
        double thirdP = p / 3.0;

        double disc =
            halfQ * halfQ +
            thirdP * thirdP * thirdP;

        double shift = p2 / 3.0;

        double discScale = max(
            halfQ * halfQ,
            absd(thirdP * thirdP * thirdP)
        );

        double discTolerance = EPS * discScale;

        double toi = 1.0;


        // --------------------------------------------------------
        // One real root.
        // --------------------------------------------------------

        if (disc > discTolerance) {
            double sqrtDisc = sqrt(disc);

            double y =
                cbrt_signed(-halfQ + sqrtDisc) +
                cbrt_signed(-halfQ - sqrtDisc);

            double t = y - shift;

            if (t > 0.0 && t <= 1.0) {
                toi = t;
            }

            return toi;
        }


        // --------------------------------------------------------
        // Repeated real roots.
        // --------------------------------------------------------

        if (disc >= -discTolerance) {
            double u = cbrt_signed(-halfQ);

            double t1 = 2.0 * u - shift;
            double t2 = -u - shift;

            if (t1 > 0.0 && t1 <= 1.0) {
                toi = min(toi, t1);
            }

            if (t2 > 0.0 && t2 <= 1.0) {
                toi = min(toi, t2);
            }

            return toi;
        }


        // --------------------------------------------------------
        // Three distinct real roots.
        //
        // This branch uses custom my_acos() and my_cos().
        // --------------------------------------------------------

        double r = 2.0 * sqrt(-thirdP);

        double cosArg =
            (3.0 * q / (2.0 * p)) *
            sqrt(-3.0 / p);

        cosArg = clamp(cosArg, -1.0, 1.0);

        double theta = my_acos(cosArg) / 3.0;

        double t1 =
            r * my_cos(theta) - shift;

        

        double t2 =
            r * my_cos(theta - kTWO_PI_OVER_THREE) - shift;

        double t3 =
            r * my_cos(theta - 2.0 * kTWO_PI_OVER_THREE) - shift;

        if (t1 > 0.0 && t1 <= 1.0) {
            toi = min(toi, t1);
        }

        if (t2 > 0.0 && t2 <= 1.0) {
            toi = min(toi, t2);
        }

        if (t3 > 0.0 && t3 <= 1.0) {
            toi = min(toi, t3);
        }

        return toi;
    }

}