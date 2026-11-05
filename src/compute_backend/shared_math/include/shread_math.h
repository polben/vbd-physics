#pragma once

#include "double_math.h"
#include <array>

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

    

    

    static inline void flatten_dmat3(
        dmat3 mat,
        std::array<double, 9>& flatM)
    {
        flatM[0] = mat[0][0];
        flatM[1] = mat[1][0];
        flatM[2] = mat[2][0];

        flatM[3] = mat[0][1];
        flatM[4] = mat[1][1];
        flatM[5] = mat[2][1];

        flatM[6] = mat[0][2];
        flatM[7] = mat[1][2];
        flatM[8] = mat[2][2];
    }


    static inline dmat3 unflatten_dmat3(
        std::array<double, 9>& flatM)
    {
        return dmat3(
            dvec3(flatM[0], flatM[3], flatM[6]),
            dvec3(flatM[1], flatM[4], flatM[7]),
            dvec3(flatM[2], flatM[5], flatM[8])
        );
    }




    static inline void flatten_dmat3x2x2(
        dmat3x2x2 mat,
        std::array<double, 36>& flatM)
    {
        // Block m00
        flatM[0]  = mat.m00[0][0];
        flatM[1]  = mat.m00[1][0];
        flatM[2]  = mat.m00[2][0];

        flatM[6]  = mat.m00[0][1];
        flatM[7]  = mat.m00[1][1];
        flatM[8]  = mat.m00[2][1];

        flatM[12] = mat.m00[0][2];
        flatM[13] = mat.m00[1][2];
        flatM[14] = mat.m00[2][2];

        // Block m01
        flatM[3]  = mat.m01[0][0];
        flatM[4]  = mat.m01[1][0];
        flatM[5]  = mat.m01[2][0];

        flatM[9]  = mat.m01[0][1];
        flatM[10] = mat.m01[1][1];
        flatM[11] = mat.m01[2][1];

        flatM[15] = mat.m01[0][2];
        flatM[16] = mat.m01[1][2];
        flatM[17] = mat.m01[2][2];

        // Block m10
        flatM[18] = mat.m10[0][0];
        flatM[19] = mat.m10[1][0];
        flatM[20] = mat.m10[2][0];

        flatM[24] = mat.m10[0][1];
        flatM[25] = mat.m10[1][1];
        flatM[26] = mat.m10[2][1];

        flatM[30] = mat.m10[0][2];
        flatM[31] = mat.m10[1][2];
        flatM[32] = mat.m10[2][2];

        // Block m11
        flatM[21] = mat.m11[0][0];
        flatM[22] = mat.m11[1][0];
        flatM[23] = mat.m11[2][0];

        flatM[27] = mat.m11[0][1];
        flatM[28] = mat.m11[1][1];
        flatM[29] = mat.m11[2][1];

        flatM[33] = mat.m11[0][2];
        flatM[34] = mat.m11[1][2];
        flatM[35] = mat.m11[2][2];
    }


    static inline dmat3x2x2 unflatten_dmat3x2x2(
        std::array<double, 36>& flatM)
    {
        dmat3x2x2 mat;

        // Block m00
        mat.m00[0][0] = flatM[0];
        mat.m00[1][0] = flatM[1];
        mat.m00[2][0] = flatM[2];

        mat.m00[0][1] = flatM[6];
        mat.m00[1][1] = flatM[7];
        mat.m00[2][1] = flatM[8];

        mat.m00[0][2] = flatM[12];
        mat.m00[1][2] = flatM[13];
        mat.m00[2][2] = flatM[14];

        // Block m01
        mat.m01[0][0] = flatM[3];
        mat.m01[1][0] = flatM[4];
        mat.m01[2][0] = flatM[5];

        mat.m01[0][1] = flatM[9];
        mat.m01[1][1] = flatM[10];
        mat.m01[2][1] = flatM[11];

        mat.m01[0][2] = flatM[15];
        mat.m01[1][2] = flatM[16];
        mat.m01[2][2] = flatM[17];

        // Block m10
        mat.m10[0][0] = flatM[18];
        mat.m10[1][0] = flatM[19];
        mat.m10[2][0] = flatM[20];

        mat.m10[0][1] = flatM[24];
        mat.m10[1][1] = flatM[25];
        mat.m10[2][1] = flatM[26];

        mat.m10[0][2] = flatM[30];
        mat.m10[1][2] = flatM[31];
        mat.m10[2][2] = flatM[32];

        // Block m11
        mat.m11[0][0] = flatM[21];
        mat.m11[1][0] = flatM[22];
        mat.m11[2][0] = flatM[23];

        mat.m11[0][1] = flatM[27];
        mat.m11[1][1] = flatM[28];
        mat.m11[2][1] = flatM[29];

        mat.m11[0][2] = flatM[33];
        mat.m11[1][2] = flatM[34];
        mat.m11[2][2] = flatM[35];

        return mat;
    }

    static inline void flatten_dmat3x4x4(
        dmat3x4x4 mat,
        std::array<double, 144>& flatM)
    {
        // Block row 0
        // m00
        flatM[0]  = mat.m00[0][0];
        flatM[1]  = mat.m00[1][0];
        flatM[2]  = mat.m00[2][0];

        flatM[12] = mat.m00[0][1];
        flatM[13] = mat.m00[1][1];
        flatM[14] = mat.m00[2][1];

        flatM[24] = mat.m00[0][2];
        flatM[25] = mat.m00[1][2];
        flatM[26] = mat.m00[2][2];

        // m01
        flatM[3]  = mat.m01[0][0];
        flatM[4]  = mat.m01[1][0];
        flatM[5]  = mat.m01[2][0];

        flatM[15] = mat.m01[0][1];
        flatM[16] = mat.m01[1][1];
        flatM[17] = mat.m01[2][1];

        flatM[27] = mat.m01[0][2];
        flatM[28] = mat.m01[1][2];
        flatM[29] = mat.m01[2][2];

        // m02
        flatM[6]  = mat.m02[0][0];
        flatM[7]  = mat.m02[1][0];
        flatM[8]  = mat.m02[2][0];

        flatM[18] = mat.m02[0][1];
        flatM[19] = mat.m02[1][1];
        flatM[20] = mat.m02[2][1];

        flatM[30] = mat.m02[0][2];
        flatM[31] = mat.m02[1][2];
        flatM[32] = mat.m02[2][2];

        // m03
        flatM[9]  = mat.m03[0][0];
        flatM[10] = mat.m03[1][0];
        flatM[11] = mat.m03[2][0];

        flatM[21] = mat.m03[0][1];
        flatM[22] = mat.m03[1][1];
        flatM[23] = mat.m03[2][1];

        flatM[33] = mat.m03[0][2];
        flatM[34] = mat.m03[1][2];
        flatM[35] = mat.m03[2][2];


        // Block row 1
        // m10
        flatM[36] = mat.m10[0][0];
        flatM[37] = mat.m10[1][0];
        flatM[38] = mat.m10[2][0];

        flatM[48] = mat.m10[0][1];
        flatM[49] = mat.m10[1][1];
        flatM[50] = mat.m10[2][1];

        flatM[60] = mat.m10[0][2];
        flatM[61] = mat.m10[1][2];
        flatM[62] = mat.m10[2][2];

        // m11
        flatM[39] = mat.m11[0][0];
        flatM[40] = mat.m11[1][0];
        flatM[41] = mat.m11[2][0];

        flatM[51] = mat.m11[0][1];
        flatM[52] = mat.m11[1][1];
        flatM[53] = mat.m11[2][1];

        flatM[63] = mat.m11[0][2];
        flatM[64] = mat.m11[1][2];
        flatM[65] = mat.m11[2][2];

        // m12
        flatM[42] = mat.m12[0][0];
        flatM[43] = mat.m12[1][0];
        flatM[44] = mat.m12[2][0];

        flatM[54] = mat.m12[0][1];
        flatM[55] = mat.m12[1][1];
        flatM[56] = mat.m12[2][1];

        flatM[66] = mat.m12[0][2];
        flatM[67] = mat.m12[1][2];
        flatM[68] = mat.m12[2][2];

        // m13
        flatM[45] = mat.m13[0][0];
        flatM[46] = mat.m13[1][0];
        flatM[47] = mat.m13[2][0];

        flatM[57] = mat.m13[0][1];
        flatM[58] = mat.m13[1][1];
        flatM[59] = mat.m13[2][1];

        flatM[69] = mat.m13[0][2];
        flatM[70] = mat.m13[1][2];
        flatM[71] = mat.m13[2][2];


        // Block row 2
        // m20
        flatM[72] = mat.m20[0][0];
        flatM[73] = mat.m20[1][0];
        flatM[74] = mat.m20[2][0];

        flatM[84] = mat.m20[0][1];
        flatM[85] = mat.m20[1][1];
        flatM[86] = mat.m20[2][1];

        flatM[96] = mat.m20[0][2];
        flatM[97] = mat.m20[1][2];
        flatM[98] = mat.m20[2][2];

        // m21
        flatM[75] = mat.m21[0][0];
        flatM[76] = mat.m21[1][0];
        flatM[77] = mat.m21[2][0];

        flatM[87] = mat.m21[0][1];
        flatM[88] = mat.m21[1][1];
        flatM[89] = mat.m21[2][1];

        flatM[99] = mat.m21[0][2];
        flatM[100] = mat.m21[1][2];
        flatM[101] = mat.m21[2][2];

        // m22
        flatM[78] = mat.m22[0][0];
        flatM[79] = mat.m22[1][0];
        flatM[80] = mat.m22[2][0];

        flatM[90] = mat.m22[0][1];
        flatM[91] = mat.m22[1][1];
        flatM[92] = mat.m22[2][1];

        flatM[102] = mat.m22[0][2];
        flatM[103] = mat.m22[1][2];
        flatM[104] = mat.m22[2][2];

        // m23
        flatM[81] = mat.m23[0][0];
        flatM[82] = mat.m23[1][0];
        flatM[83] = mat.m23[2][0];

        flatM[93] = mat.m23[0][1];
        flatM[94] = mat.m23[1][1];
        flatM[95] = mat.m23[2][1];

        flatM[105] = mat.m23[0][2];
        flatM[106] = mat.m23[1][2];
        flatM[107] = mat.m23[2][2];


        // Block row 3
        // m30
        flatM[108] = mat.m30[0][0];
        flatM[109] = mat.m30[1][0];
        flatM[110] = mat.m30[2][0];

        flatM[120] = mat.m30[0][1];
        flatM[121] = mat.m30[1][1];
        flatM[122] = mat.m30[2][1];

        flatM[132] = mat.m30[0][2];
        flatM[133] = mat.m30[1][2];
        flatM[134] = mat.m30[2][2];

        // m31
        flatM[111] = mat.m31[0][0];
        flatM[112] = mat.m31[1][0];
        flatM[113] = mat.m31[2][0];

        flatM[123] = mat.m31[0][1];
        flatM[124] = mat.m31[1][1];
        flatM[125] = mat.m31[2][1];

        flatM[135] = mat.m31[0][2];
        flatM[136] = mat.m31[1][2];
        flatM[137] = mat.m31[2][2];

        // m32
        flatM[114] = mat.m32[0][0];
        flatM[115] = mat.m32[1][0];
        flatM[116] = mat.m32[2][0];

        flatM[126] = mat.m32[0][1];
        flatM[127] = mat.m32[1][1];
        flatM[128] = mat.m32[2][1];

        flatM[138] = mat.m32[0][2];
        flatM[139] = mat.m32[1][2];
        flatM[140] = mat.m32[2][2];

        // m33
        flatM[117] = mat.m33[0][0];
        flatM[118] = mat.m33[1][0];
        flatM[119] = mat.m33[2][0];

        flatM[129] = mat.m33[0][1];
        flatM[130] = mat.m33[1][1];
        flatM[131] = mat.m33[2][1];

        flatM[141] = mat.m33[0][2];
        flatM[142] = mat.m33[1][2];
        flatM[143] = mat.m33[2][2];
    }


    static inline dmat3x4x4 unflatten_dmat3x4x4(
        std::array<double, 144>& flatM)
    {
        dmat3x4x4 mat;

        // Block row 0
        mat.m00 = dmat3(
            dvec3(flatM[0], flatM[12], flatM[24]),
            dvec3(flatM[1], flatM[13], flatM[25]),
            dvec3(flatM[2], flatM[14], flatM[26])
        );

        mat.m01 = dmat3(
            dvec3(flatM[3], flatM[15], flatM[27]),
            dvec3(flatM[4], flatM[16], flatM[28]),
            dvec3(flatM[5], flatM[17], flatM[29])
        );

        mat.m02 = dmat3(
            dvec3(flatM[6], flatM[18], flatM[30]),
            dvec3(flatM[7], flatM[19], flatM[31]),
            dvec3(flatM[8], flatM[20], flatM[32])
        );

        mat.m03 = dmat3(
            dvec3(flatM[9], flatM[21], flatM[33]),
            dvec3(flatM[10], flatM[22], flatM[34]),
            dvec3(flatM[11], flatM[23], flatM[35])
        );


        // Block row 1
        mat.m10 = dmat3(
            dvec3(flatM[36], flatM[48], flatM[60]),
            dvec3(flatM[37], flatM[49], flatM[61]),
            dvec3(flatM[38], flatM[50], flatM[62])
        );

        mat.m11 = dmat3(
            dvec3(flatM[39], flatM[51], flatM[63]),
            dvec3(flatM[40], flatM[52], flatM[64]),
            dvec3(flatM[41], flatM[53], flatM[65])
        );

        mat.m12 = dmat3(
            dvec3(flatM[42], flatM[54], flatM[66]),
            dvec3(flatM[43], flatM[55], flatM[67]),
            dvec3(flatM[44], flatM[56], flatM[68])
        );

        mat.m13 = dmat3(
            dvec3(flatM[45], flatM[57], flatM[69]),
            dvec3(flatM[46], flatM[58], flatM[70]),
            dvec3(flatM[47], flatM[59], flatM[71])
        );


        // Block row 2
        mat.m20 = dmat3(
            dvec3(flatM[72], flatM[84], flatM[96]),
            dvec3(flatM[73], flatM[85], flatM[97]),
            dvec3(flatM[74], flatM[86], flatM[98])
        );

        mat.m21 = dmat3(
            dvec3(flatM[75], flatM[87], flatM[99]),
            dvec3(flatM[76], flatM[88], flatM[100]),
            dvec3(flatM[77], flatM[89], flatM[101])
        );

        mat.m22 = dmat3(
            dvec3(flatM[78], flatM[90], flatM[102]),
            dvec3(flatM[79], flatM[91], flatM[103]),
            dvec3(flatM[80], flatM[92], flatM[104])
        );

        mat.m23 = dmat3(
            dvec3(flatM[81], flatM[93], flatM[105]),
            dvec3(flatM[82], flatM[94], flatM[106]),
            dvec3(flatM[83], flatM[95], flatM[107])
        );


        // Block row 3
        mat.m30 = dmat3(
            dvec3(flatM[108], flatM[120], flatM[132]),
            dvec3(flatM[109], flatM[121], flatM[133]),
            dvec3(flatM[110], flatM[122], flatM[134])
        );

        mat.m31 = dmat3(
            dvec3(flatM[111], flatM[123], flatM[135]),
            dvec3(flatM[112], flatM[124], flatM[136]),
            dvec3(flatM[113], flatM[125], flatM[137])
        );

        mat.m32 = dmat3(
            dvec3(flatM[114], flatM[126], flatM[138]),
            dvec3(flatM[115], flatM[127], flatM[139]),
            dvec3(flatM[116], flatM[128], flatM[140])
        );

        mat.m33 = dmat3(
            dvec3(flatM[117], flatM[129], flatM[141]),
            dvec3(flatM[118], flatM[130], flatM[142]),
            dvec3(flatM[119], flatM[131], flatM[143])
        );

        return mat;
    }


    /*
    0(217) : error C5025: lvalue in array access too complex
    0(217) : error C1068: ... or possible array index out of bounds
    */
    static inline void project_to_psd_3x3(std::array<double, 9>& A)
    {
        const int N = 3;

        double Q[9];
        double v[3];
        double w[3];
        double d[3];
        double e[3];

        // Initialize Q to identity.
        for (int i = 0; i < N; ++i)
        {
            for (int j = 0; j < N; ++j)
            {
                int index = i * N + j;

                if (i == j)
                {
                    Q[index] = 1.0;
                }
                else
                {
                    Q[index] = 0.0;
                }
            }
        }

        // ---------------------------------------------------------
        // Householder tridiagonalization.
        // ---------------------------------------------------------

        for (int k = 0; k < N - 2; ++k)
        {
            double norm2 = 0.0;

            for (int i = k + 1; i < N; ++i)
            {
                int index = i * N + k;
                norm2 += A[index] * A[index];
            }

            double norm = sqrt(norm2);

            if (norm == 0.0)
            {
                continue;
            }
            else
            {
                // Continue.
            }

            int x0Index = (k + 1) * N + k;

            double x0 = A[x0Index];
            double alpha;

            if (x0 >= 0.0)
            {
                alpha = -norm;
            }
            else
            {
                alpha = norm;
            }

            for (int i = 0; i < N; ++i)
            {
                v[i] = 0.0;
            }

            v[k + 1] = x0 - alpha;

            for (int i = k + 2; i < N; ++i)
            {
                int index = i * N + k;
                v[i] = A[index];
            }

            double vnorm2 = 0.0;

            for (int i = k + 1; i < N; ++i)
            {
                vnorm2 += v[i] * v[i];
            }

            double beta = 2.0 / vnorm2;

            // w = beta * A * v.
            for (int i = k + 1; i < N; ++i)
            {
                double sum = 0.0;

                for (int j = k + 1; j < N; ++j)
                {
                    int index = i * N + j;
                    sum += A[index] * v[j];
                }

                w[i] = beta * sum;
            }

            // w = beta*A*v - 0.5*beta*(v^T*A*v)*v.
            double vAw = 0.0;

            for (int i = k + 1; i < N; ++i)
            {
                vAw += v[i] * w[i];
            }

            double gamma = -0.5 * beta * vAw;

            for (int i = k + 1; i < N; ++i)
            {
                w[i] += gamma * v[i];
            }

            // A = A - v*w^T - w*v^T.
            for (int i = k + 1; i < N; ++i)
            {
                for (int j = i; j < N; ++j)
                {
                    int ij = i * N + j;
                    int ji = j * N + i;

                    double value =
                        A[ij]
                        - v[i] * w[j]
                        - w[i] * v[j];

                    A[ij] = value;
                    A[ji] = value;
                }
            }

            // Accumulate Q = Q * H.
            for (int i = 0; i < N; ++i)
            {
                double dot = 0.0;

                for (int j = k + 1; j < N; ++j)
                {
                    int index = i * N + j;
                    dot += Q[index] * v[j];
                }

                dot *= beta;

                for (int j = k + 1; j < N; ++j)
                {
                    int index = i * N + j;
                    Q[index] -= dot * v[j];
                }
            }

            // Restore tridiagonal structure.
            int lowerIndex = (k + 1) * N + k;
            int upperIndex = k * N + (k + 1);

            A[lowerIndex] = alpha;
            A[upperIndex] = alpha;

            for (int i = k + 2; i < N; ++i)
            {
                int lower = i * N + k;
                int upper = k * N + i;

                A[lower] = 0.0;
                A[upper] = 0.0;
            }
        }

        // ---------------------------------------------------------
        // Extract diagonal and subdiagonal.
        // ---------------------------------------------------------

        for (int i = 0; i < N; ++i)
        {
            int index = i * N + i;
            d[i] = A[index];
        }

        for (int i = 0; i < N - 1; ++i)
        {
            int index = i * N + i + 1;
            e[i] = A[index];
        }

        e[N - 1] = 0.0;

        // ---------------------------------------------------------
        // Implicit shifted QL algorithm.
        // ---------------------------------------------------------

        for (int l = 0; l < N - 1; ++l)
        {
            int iter = 0;

            while (true)
            {
                int m = l;

                while (m < N - 1)
                {
                    double threshold =
                        1e-14 * (
                            sqrt(d[m] * d[m]) +
                            sqrt(d[m + 1] * d[m + 1])
                        );

                    double eSquared = e[m] * e[m];

                    if (sqrt(eSquared) <= threshold)
                    {
                        break;
                    }
                    else
                    {
                        ++m;
                    }
                }

                if (m == l)
                {
                    e[l] = 0.0;
                    break;
                }
                else
                {
                    // Continue.
                }

                if (iter >= 64)
                {
                    break;
                }
                else
                {
                    ++iter;
                }

                e[m] = 0.0;

                double dl = d[l];
                double dl1 = d[l + 1];
                double el = e[l];

                double g = (dl1 - dl) / (2.0 * el);


                double r = sqrt(g * g + 1.0);
                double denominator;

                if (g >= 0.0)
                {
                    denominator = g + r;
                }
                else
                {
                    denominator = g - r;
                }

                g = d[m] - d[l] + e[l] / denominator;

                double s = 1.0;
                double c = 1.0;
                double p = 0.0;

                for (int i = m - 1; i >= l; --i)
                {
                    double f = s * e[i];
                    double b = c * e[i];

                    r = sqrt(f * f + g * g);

                    e[i + 1] = r;

                    if (r == 0.0)
                    {
                        d[i + 1] -= p;
                        e[m] = 0.0;
                        break;
                    }
                    else
                    {
                        s = f / r;
                        c = g / r;
                    }

                    g = d[i + 1] - p;

                    r = (d[i] - g) * s + 2.0 * c * b;

                    p = s * r;

                    d[i + 1] = g + p;
                    g = c * r - b;

                    // Accumulate eigenvector rotation.
                    for (int j = 0; j < N; ++j)
                    {
                        int qi = j * N + i;
                        int qi1 = j * N + i + 1;

                        double z = Q[qi];
                        double z1 = Q[qi1];

                        Q[qi] = c * z - s * z1;
                        Q[qi1] = s * z + c * z1;
                    }
                }

                d[l] -= p;
                e[l] = g;
                e[m] = 0.0;
            }
        }

        // ---------------------------------------------------------
        // PSD projection and reconstruction.
        // A = Q * max(D, 0) * Q^T
        // ---------------------------------------------------------

        for (int i = 0; i < N; ++i)
        {
            for (int j = i; j < N; ++j)
            {
                double sum = 0.0;

                for (int k = 0; k < N; ++k)
                {
                    double lambda;

                    if (d[k] > 0.0)
                    {
                        lambda = d[k];
                    }
                    else
                    {
                        lambda = 0.0;
                    }

                    int ik = i * N + k;
                    int jk = j * N + k;

                    sum += Q[ik] * lambda * Q[jk];
                }

                int ij = i * N + j;
                int ji = j * N + i;

                A[ij] = sum;
                A[ji] = sum;
            }
        }
    }



    static inline void project_to_psd_3x3x2x2(std::array<double, 36>& A)
    {
        const int N = 6;

        double Q[36];
        double v[6];
        double w[6];
        double d[6];
        double e[6];

        // Initialize Q to identity.
        for (int i = 0; i < N; ++i)
        {
            for (int j = 0; j < N; ++j)
            {
                int index = i * N + j;

                if (i == j)
                {
                    Q[index] = 1.0;
                }
                else
                {
                    Q[index] = 0.0;
                }
            }
        }

        // ---------------------------------------------------------
        // Householder tridiagonalization.
        // ---------------------------------------------------------

        for (int k = 0; k < N - 2; ++k)
        {
            double norm2 = 0.0;

            for (int i = k + 1; i < N; ++i)
            {
                int index = i * N + k;
                norm2 += A[index] * A[index];
            }

            double norm = sqrt(norm2);

            if (norm == 0.0)
            {
                continue;
            }
            else
            {
                // Continue.
            }

            int x0Index = (k + 1) * N + k;

            double x0 = A[x0Index];
            double alpha;

            if (x0 >= 0.0)
            {
                alpha = -norm;
            }
            else
            {
                alpha = norm;
            }

            for (int i = 0; i < N; ++i)
            {
                v[i] = 0.0;
            }

            v[k + 1] = x0 - alpha;

            for (int i = k + 2; i < N; ++i)
            {
                int index = i * N + k;
                v[i] = A[index];
            }

            double vnorm2 = 0.0;

            for (int i = k + 1; i < N; ++i)
            {
                vnorm2 += v[i] * v[i];
            }

            double beta = 2.0 / vnorm2;

            // Calculate w.
            for (int i = k + 1; i < N; ++i)
            {
                double sum = 0.0;

                for (int j = k + 1; j < N; ++j)
                {
                    int index = i * N + j;
                    sum += A[index] * v[j];
                }

                w[i] = beta * sum;
            }

            double vAw = 0.0;

            for (int i = k + 1; i < N; ++i)
            {
                vAw += v[i] * w[i];
            }

            double gamma = -0.5 * beta * vAw;

            for (int i = k + 1; i < N; ++i)
            {
                w[i] += gamma * v[i];
            }

            // Symmetric rank-two update.
            for (int i = k + 1; i < N; ++i)
            {
                for (int j = i; j < N; ++j)
                {
                    int ij = i * N + j;
                    int ji = j * N + i;

                    double value =
                        A[ij]
                        - v[i] * w[j]
                        - w[i] * v[j];

                    A[ij] = value;
                    A[ji] = value;
                }
            }

            // Accumulate Q.
            for (int i = 0; i < N; ++i)
            {
                double dot = 0.0;

                for (int j = k + 1; j < N; ++j)
                {
                    int index = i * N + j;
                    dot += Q[index] * v[j];
                }

                dot *= beta;

                for (int j = k + 1; j < N; ++j)
                {
                    int index = i * N + j;
                    Q[index] -= dot * v[j];
                }
            }

            int lowerIndex = (k + 1) * N + k;
            int upperIndex = k * N + (k + 1);

            A[lowerIndex] = alpha;
            A[upperIndex] = alpha;

            for (int i = k + 2; i < N; ++i)
            {
                int lower = i * N + k;
                int upper = k * N + i;

                A[lower] = 0.0;
                A[upper] = 0.0;
            }
        }

        // ---------------------------------------------------------
        // Extract diagonal and subdiagonal.
        // ---------------------------------------------------------

        for (int i = 0; i < N; ++i)
        {
            int index = i * N + i;
            d[i] = A[index];
        }

        for (int i = 0; i < N - 1; ++i)
        {
            int index = i * N + i + 1;
            e[i] = A[index];
        }

        e[N - 1] = 0.0;

        // ---------------------------------------------------------
        // Implicit shifted QL algorithm.
        // ---------------------------------------------------------

        for (int l = 0; l < N - 1; ++l)
        {
            int iter = 0;

            while (true)
            {
                int m = l;

                while (m < N - 1)
                {
                    double threshold =
                        1e-14 * (
                            sqrt(d[m] * d[m]) +
                            sqrt(d[m + 1] * d[m + 1])
                        );

                    double eSquared = e[m] * e[m];

                    if (sqrt(eSquared) <= threshold)
                    {
                        break;
                    }
                    else
                    {
                        ++m;
                    }
                }

                if (m == l)
                {
                    e[l] = 0.0;
                    break;
                }
                else
                {
                    // Continue.
                }

                if (iter >= 64)
                {
                    break;
                }
                else
                {
                    ++iter;
                }

                e[m] = 0.0;

                double g =
                    (d[l + 1] - d[l]) / (2.0 * e[l]);

                double r = sqrt(g * g + 1.0);
                double denominator;

                if (g >= 0.0)
                {
                    denominator = g + r;
                }
                else
                {
                    denominator = g - r;
                }

                g = d[m] - d[l] + e[l] / denominator;

                double s = 1.0;
                double c = 1.0;
                double p = 0.0;

                for (int i = m - 1; i >= l; --i)
                {
                    double f = s * e[i];
                    double b = c * e[i];

                    r = sqrt(f * f + g * g);

                    e[i + 1] = r;

                    if (r == 0.0)
                    {
                        d[i + 1] -= p;
                        e[m] = 0.0;
                        break;
                    }
                    else
                    {
                        s = f / r;
                        c = g / r;
                    }

                    g = d[i + 1] - p;

                    r = (d[i] - g) * s + 2.0 * c * b;

                    p = s * r;

                    d[i + 1] = g + p;
                    g = c * r - b;

                    // Accumulate eigenvector rotation.
                    for (int j = 0; j < N; ++j)
                    {
                        int qi = j * N + i;
                        int qi1 = j * N + i + 1;

                        double z = Q[qi];
                        double z1 = Q[qi1];

                        Q[qi] = c * z - s * z1;
                        Q[qi1] = s * z + c * z1;
                    }
                }

                d[l] -= p;
                e[l] = g;
                e[m] = 0.0;
            }
        }

        // ---------------------------------------------------------
        // PSD projection and reconstruction.
        // A = Q * max(D, 0) * Q^T
        // ---------------------------------------------------------

        for (int i = 0; i < N; ++i)
        {
            for (int j = i; j < N; ++j)
            {
                double sum = 0.0;

                for (int k = 0; k < N; ++k)
                {
                    double lambda;

                    if (d[k] > 0.0)
                    {
                        lambda = d[k];
                    }
                    else
                    {
                        lambda = 0.0;
                    }

                    int ik = i * N + k;
                    int jk = j * N + k;

                    sum += Q[ik] * lambda * Q[jk];
                }

                int ij = i * N + j;
                int ji = j * N + i;

                A[ij] = sum;
                A[ji] = sum;
            }
        }
    }



    static inline void project_to_psd_3x3x4x4(std::array<double, 144>& A)
    {
        const int N = 12;

        double Q[144];
        double v[12];
        double w[12];
        double d[12];
        double e[12];

        // Initialize Q to identity.
        for (int i = 0; i < N; ++i)
        {
            for (int j = 0; j < N; ++j)
            {
                int index = i * N + j;

                if (i == j)
                {
                    Q[index] = 1.0;
                }
                else
                {
                    Q[index] = 0.0;
                }
            }
        }

        // ---------------------------------------------------------
        // Householder tridiagonalization.
        // ---------------------------------------------------------

        for (int k = 0; k < N - 2; ++k)
        {
            double norm2 = 0.0;

            for (int i = k + 1; i < N; ++i)
            {
                int index = i * N + k;
                norm2 += A[index] * A[index];
            }

            double norm = sqrt(norm2);

            if (norm == 0.0)
            {
                continue;
            }
            else
            {
                // Continue.
            }

            int x0Index = (k + 1) * N + k;

            double x0 = A[x0Index];
            double alpha;

            if (x0 >= 0.0)
            {
                alpha = -norm;
            }
            else
            {
                alpha = norm;
            }

            for (int i = 0; i < N; ++i)
            {
                v[i] = 0.0;
            }

            v[k + 1] = x0 - alpha;

            for (int i = k + 2; i < N; ++i)
            {
                int index = i * N + k;
                v[i] = A[index];
            }

            double vnorm2 = 0.0;

            for (int i = k + 1; i < N; ++i)
            {
                vnorm2 += v[i] * v[i];
            }

            double beta = 2.0 / vnorm2;

            // Calculate w.
            for (int i = k + 1; i < N; ++i)
            {
                double sum = 0.0;

                for (int j = k + 1; j < N; ++j)
                {
                    int index = i * N + j;
                    sum += A[index] * v[j];
                }

                w[i] = beta * sum;
            }

            double vAw = 0.0;

            for (int i = k + 1; i < N; ++i)
            {
                vAw += v[i] * w[i];
            }

            double gamma = -0.5 * beta * vAw;

            for (int i = k + 1; i < N; ++i)
            {
                w[i] += gamma * v[i];
            }

            // Symmetric rank-two update.
            for (int i = k + 1; i < N; ++i)
            {
                for (int j = i; j < N; ++j)
                {
                    int ij = i * N + j;
                    int ji = j * N + i;

                    double value =
                        A[ij]
                        - v[i] * w[j]
                        - w[i] * v[j];

                    A[ij] = value;
                    A[ji] = value;
                }
            }

            // Accumulate Q.
            for (int i = 0; i < N; ++i)
            {
                double dot = 0.0;

                for (int j = k + 1; j < N; ++j)
                {
                    int index = i * N + j;
                    dot += Q[index] * v[j];
                }

                dot *= beta;

                for (int j = k + 1; j < N; ++j)
                {
                    int index = i * N + j;
                    Q[index] -= dot * v[j];
                }
            }

            int lowerIndex = (k + 1) * N + k;
            int upperIndex = k * N + (k + 1);

            A[lowerIndex] = alpha;
            A[upperIndex] = alpha;

            for (int i = k + 2; i < N; ++i)
            {
                int lower = i * N + k;
                int upper = k * N + i;

                A[lower] = 0.0;
                A[upper] = 0.0;
            }
        }

        // ---------------------------------------------------------
        // Extract diagonal and subdiagonal.
        // ---------------------------------------------------------

        for (int i = 0; i < N; ++i)
        {
            int index = i * N + i;
            d[i] = A[index];
        }

        for (int i = 0; i < N - 1; ++i)
        {
            int index = i * N + i + 1;
            e[i] = A[index];
        }

        e[N - 1] = 0.0;

        // ---------------------------------------------------------
        // Implicit shifted QL algorithm.
        // ---------------------------------------------------------

        for (int l = 0; l < N - 1; ++l)
        {
            int iter = 0;

            while (true)
            {
                int m = l;

                while (m < N - 1)
                {
                    double threshold =
                        1e-14 * (
                            sqrt(d[m] * d[m]) +
                            sqrt(d[m + 1] * d[m + 1])
                        );

                    double eSquared = e[m] * e[m];

                    if (sqrt(eSquared) <= threshold)
                    {
                        break;
                    }
                    else
                    {
                        ++m;
                    }
                }

                if (m == l)
                {
                    e[l] = 0.0;
                    break;
                }
                else
                {
                    // Continue.
                }

                if (iter >= 64)
                {
                    break;
                }
                else
                {
                    ++iter;
                }

                e[m] = 0.0;

                double g =
                    (d[l + 1] - d[l]) / (2.0 * e[l]);

                double r = sqrt(g * g + 1.0);
                double denominator;

                if (g >= 0.0)
                {
                    denominator = g + r;
                }
                else
                {
                    denominator = g - r;
                }

                g = d[m] - d[l] + e[l] / denominator;

                double s = 1.0;
                double c = 1.0;
                double p = 0.0;

                for (int i = m - 1; i >= l; --i)
                {
                    double f = s * e[i];
                    double b = c * e[i];

                    r = sqrt(f * f + g * g);

                    e[i + 1] = r;

                    if (r == 0.0)
                    {
                        d[i + 1] -= p;
                        e[m] = 0.0;
                        break;
                    }
                    else
                    {
                        s = f / r;
                        c = g / r;
                    }

                    g = d[i + 1] - p;

                    r = (d[i] - g) * s + 2.0 * c * b;

                    p = s * r;

                    d[i + 1] = g + p;
                    g = c * r - b;

                    // Accumulate eigenvector rotation.
                    for (int j = 0; j < N; ++j)
                    {
                        int qi = j * N + i;
                        int qi1 = j * N + i + 1;

                        double z = Q[qi];
                        double z1 = Q[qi1];

                        Q[qi] = c * z - s * z1;
                        Q[qi1] = s * z + c * z1;
                    }
                }

                d[l] -= p;
                e[l] = g;
                e[m] = 0.0;
            }
        }

        // ---------------------------------------------------------
        // PSD projection and reconstruction.
        // A = Q * max(D, 0) * Q^T
        // ---------------------------------------------------------

        for (int i = 0; i < N; ++i)
        {
            for (int j = i; j < N; ++j)
            {
                double sum = 0.0;

                for (int k = 0; k < N; ++k)
                {
                    double lambda;

                    if (d[k] > 0.0)
                    {
                        lambda = d[k];
                    }
                    else
                    {
                        lambda = 0.0;
                    }

                    int ik = i * N + k;
                    int jk = j * N + k;

                    sum += Q[ik] * lambda * Q[jk];
                }

                int ij = i * N + j;
                int ji = j * N + i;

                A[ij] = sum;
                A[ji] = sum;
            }
        }
    }


}
