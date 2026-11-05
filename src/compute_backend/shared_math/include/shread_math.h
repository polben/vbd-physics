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

    

    

    static inline void flatten_dmat3(dmat3 mat, std::array<double, 9>& flatM)
    {
        flatM[0] = mat[0][0];
        flatM[1] = mat[0][1];
        flatM[2] = mat[0][2];

        flatM[3] = mat[1][0];
        flatM[4] = mat[1][1];
        flatM[5] = mat[1][2];

        flatM[6] = mat[2][0];
        flatM[7] = mat[2][1];
        flatM[8] = mat[2][2];
    }

    static inline dmat3 unflatten_dmat3(std::array<double, 9>& flatM)
    {
        /*
        //todo: note: indexing error, this cannot be done on gpu, check
        for (int row = 0; row < 3; ++row)
        {
            for (int col = 0; col < 3; ++col)
            {
                mat[col][row] = flatM[row * 3 + col];
            }
        }
        */
        return dmat3(
            dvec3(flatM[0], flatM[1], flatM[2]),
            dvec3(flatM[3], flatM[4], flatM[5]),
            dvec3(flatM[6], flatM[7], flatM[8])
        );
    }



    static inline void flatten_dmat3x2x2(
        dmat3x2x2 mat,
        std::array<double, 36>& flatM) // note: todo: literal 36 is needed, 4*9 wont work :)
    {
        dmat3 blocks[2][2] = {
            {mat.m00, mat.m01},
            {mat.m10, mat.m11}
        };

        for (int blockRow = 0; blockRow < 2; ++blockRow)
        {
            for (int row = 0; row < 3; ++row)
            {
                for (int blockCol = 0; blockCol < 2; ++blockCol)
                {
                    for (int col = 0; col < 3; ++col)
                    {
                        int index =
                            (blockRow * 3 + row) * 6 +
                            blockCol * 3 + col;

                        flatM[index] = blocks[blockRow][blockCol][col][row];
                    }
                }
            }
        }
    }



    static inline void flatten_dmat3x4x4(
        dmat3x4x4 mat,
        std::array<double, 144>& flatM)
    {
        dmat3 blocks[4][4] = {
            {mat.m00, mat.m01, mat.m02, mat.m03},
            {mat.m10, mat.m11, mat.m12, mat.m13},
            {mat.m20, mat.m21, mat.m22, mat.m23},
            {mat.m30, mat.m31, mat.m32, mat.m33}
        };

        for (int blockRow = 0; blockRow < 4; ++blockRow)
        {
            for (int row = 0; row < 3; ++row)
            {
                for (int blockCol = 0; blockCol < 4; ++blockCol)
                {
                    for (int col = 0; col < 3; ++col)
                    {
                        int index =
                            (blockRow * 3 + row) * 12 +
                            blockCol * 3 + col;

                        flatM[index] = blocks[blockRow][blockCol][col][row];
                    }
                }
            }
        }
    }

    


    static inline dmat3x2x2 unflatten_dmat3x2x2(
        std::array<double, 36>& flatM)
    {
        dmat3x2x2 mat;

        for (int row = 0; row < 3; ++row)
        {
            for (int col = 0; col < 3; ++col)
            {
                mat.m00[col][row] = flatM[row * 6 + col];
                mat.m01[col][row] = flatM[row * 6 + 3 + col];

                mat.m10[col][row] = flatM[(row + 3) * 6 + col];
                mat.m11[col][row] = flatM[(row + 3) * 6 + 3 + col];
            }
        }

        return mat;
    }


    static inline dmat3x4x4 unflatten_dmat3x4x4(
        std::array<double, 144>& flatM)
    {
        dmat3x4x4 mat;

        for (int row = 0; row < 3; ++row)
        {
            for (int col = 0; col < 3; ++col)
            {
                mat.m00[col][row] = flatM[row * 12 + col];
                mat.m01[col][row] = flatM[row * 12 + 3 + col];
                mat.m02[col][row] = flatM[row * 12 + 6 + col];
                mat.m03[col][row] = flatM[row * 12 + 9 + col];

                mat.m10[col][row] = flatM[(row + 3) * 12 + col];
                mat.m11[col][row] = flatM[(row + 3) * 12 + 3 + col];
                mat.m12[col][row] = flatM[(row + 3) * 12 + 6 + col];
                mat.m13[col][row] = flatM[(row + 3) * 12 + 9 + col];

                mat.m20[col][row] = flatM[(row + 6) * 12 + col];
                mat.m21[col][row] = flatM[(row + 6) * 12 + 3 + col];
                mat.m22[col][row] = flatM[(row + 6) * 12 + 6 + col];
                mat.m23[col][row] = flatM[(row + 6) * 12 + 9 + col];

                mat.m30[col][row] = flatM[(row + 9) * 12 + col];
                mat.m31[col][row] = flatM[(row + 9) * 12 + 3 + col];
                mat.m32[col][row] = flatM[(row + 9) * 12 + 6 + col];
                mat.m33[col][row] = flatM[(row + 9) * 12 + 9 + col];
            }
        }

        return mat;
    }

    /*
    0(217) : error C5025: lvalue in array access too complex
    0(217) : error C1068: ... or possible array index out of bounds
    */
    static inline void project_to_psd_3x3(
        std::array<double, 9>& A)
    {
        // note: todo: this pulls in some other struct dependency too if not handled explicitly in the linker (hash)
        const int N = 3;

        double Q[9];
        double v[3];
        double w[3];
        double d[3];
        double e[3];

        // Initialize Q to identity.
        for (int i = 0; i < N; ++i)
        {
            for (int j = 0; j < N; ++j){
                Q[i * N + j] = (i == j) ? 1.0 : 0.0;
            }
        }

        // ---------------------------------------------------------
        // Householder tridiagonalization.
        // T = Q^T * A * Q
        // ---------------------------------------------------------

        for (int k = 0; k < N - 2; ++k)
        {
            double norm2 = 0.0;

            for (int i = k + 1; i < N; ++i)
                norm2 += A[i * N + k] * A[i * N + k];

            double norm = sqrt(norm2);

            if (norm == 0.0)
                continue;

            double x0 = A[(k + 1) * N + k];
            double alpha = (x0 >= 0.0) ? -norm : norm;

            for (int i = 0; i < N; ++i)
                v[i] = 0.0;

            v[k + 1] = x0 - alpha;

            for (int i = k + 2; i < N; ++i)
                v[i] = A[i * N + k];

            double vnorm2 = 0.0;

            for (int i = k + 1; i < N; ++i)
                vnorm2 += v[i] * v[i];

            double beta = 2.0 / vnorm2;

            // w = beta * A * v.
            for (int i = k + 1; i < N; ++i)
            {
                double sum = 0.0;

                for (int j = k + 1; j < N; ++j)
                    sum += A[i * N + j] * v[j];

                w[i] = beta * sum;
            }

            // w = beta*A*v - 0.5*beta*(v^T*A*v)*v.
            double vAw = 0.0;

            for (int i = k + 1; i < N; ++i)
                vAw += v[i] * w[i];

            double gamma = -0.5 * beta * vAw;

            for (int i = k + 1; i < N; ++i)
                w[i] += gamma * v[i];

            // A = A - v*w^T - w*v^T.
            for (int i = k + 1; i < N; ++i)
            {
                for (int j = i; j < N; ++j)
                {
                    double value =
                        A[i * N + j]
                        - v[i] * w[j]
                        - w[i] * v[j];

                    A[i * N + j] = value;
                    A[j * N + i] = value;
                }
            }

            // Accumulate Q = Q * H.
            for (int i = 0; i < N; ++i)
            {
                double dot = 0.0;

                for (int j = k + 1; j < N; ++j)
                    dot += Q[i * N + j] * v[j];

                dot *= beta;

                for (int j = k + 1; j < N; ++j)
                    Q[i * N + j] -= dot * v[j];
            }

            // Restore tridiagonal structure.
            A[(k + 1) * N + k] = alpha;
            A[k * N + (k + 1)] = alpha;

            for (int i = k + 2; i < N; ++i)
            {
                A[i * N + k] = 0.0;
                A[k * N + i] = 0.0;
            }
        }

        // ---------------------------------------------------------
        // Extract diagonal and subdiagonal.
        // ---------------------------------------------------------

        for (int i = 0; i < N; ++i)
            d[i] = A[i * N + i];

        for (int i = 0; i < N - 1; ++i)
            e[i] = A[i * N + i + 1];

        e[N - 1] = 0.0;

        // ---------------------------------------------------------
        // Implicit shifted QL algorithm.
        // Eigenvectors are accumulated directly into Q.
        // ---------------------------------------------------------

        for (int l = 0; l < N; ++l)
        {
            int iter = 0;

            while (true)
            {
                int m = l;

                while (m < N - 1)
                {
                    double threshold =
                        1e-14 * (sqrt(d[m] * d[m]) +
                                sqrt(d[m + 1] * d[m + 1]));

                    if (sqrt(e[m] * e[m]) <= threshold)
                        break;

                    ++m;
                }

                if (m == l)
                {
                    e[l] = 0.0;
                    break;
                }

                if (iter++ >= 64)
                    break;

                e[m] = 0.0;

                double g =
                    (d[l + 1] - d[l]) / (2.0 * e[l]);

                double r = sqrt(g * g + 1.0);

                g = d[m] - d[l] +
                    e[l] / (g + ((g >= 0.0) ? r : -r));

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

                    s = f / r;
                    c = g / r;

                    g = d[i + 1] - p;

                    r = (d[i] - g) * s + 2.0 * c * b;

                    p = s * r;

                    d[i + 1] = g + p;
                    g = c * r - b;

                    // Accumulate eigenvector rotation.
                    for (int j = 0; j < N; ++j)
                    {
                        double z = Q[j * N + i];

                        Q[j * N + i] =
                            c * z - s * Q[j * N + i + 1];

                        Q[j * N + i + 1] =
                            s * z + c * Q[j * N + i + 1];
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
                    double lambda = (d[k] > 0.0) ? d[k] : 0.0;

                    sum += Q[i * N + k] *
                        lambda *
                        Q[j * N + k];
                }

                A[i * N + j] = sum;
                A[j * N + i] = sum;
            }
        }
    }


    static inline void project_to_psd_3x3x2x2(
        std::array<double, 36>& A)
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
                Q[i * N + j] = (i == j) ? 1.0 : 0.0;
        }

        // Householder tridiagonalization.
        for (int k = 0; k < N - 2; ++k)
        {
            double norm2 = 0.0;

            for (int i = k + 1; i < N; ++i)
                norm2 += A[i * N + k] * A[i * N + k];

            double norm = sqrt(norm2);

            if (norm == 0.0)
                continue;

            double x0 = A[(k + 1) * N + k];
            double alpha = (x0 >= 0.0) ? -norm : norm;

            for (int i = 0; i < N; ++i)
                v[i] = 0.0;

            v[k + 1] = x0 - alpha;

            for (int i = k + 2; i < N; ++i)
                v[i] = A[i * N + k];

            double vnorm2 = 0.0;

            for (int i = k + 1; i < N; ++i)
                vnorm2 += v[i] * v[i];

            double beta = 2.0 / vnorm2;

            // Calculate w.
            for (int i = k + 1; i < N; ++i)
            {
                double sum = 0.0;

                for (int j = k + 1; j < N; ++j)
                    sum += A[i * N + j] * v[j];

                w[i] = beta * sum;
            }

            double vAw = 0.0;

            for (int i = k + 1; i < N; ++i)
                vAw += v[i] * w[i];

            double gamma = -0.5 * beta * vAw;

            for (int i = k + 1; i < N; ++i)
                w[i] += gamma * v[i];

            // Symmetric rank-two update.
            for (int i = k + 1; i < N; ++i)
            {
                for (int j = i; j < N; ++j)
                {
                    double value =
                        A[i * N + j]
                        - v[i] * w[j]
                        - w[i] * v[j];

                    A[i * N + j] = value;
                    A[j * N + i] = value;
                }
            }

            // Accumulate Q.
            for (int i = 0; i < N; ++i)
            {
                double dot = 0.0;

                for (int j = k + 1; j < N; ++j)
                    dot += Q[i * N + j] * v[j];

                dot *= beta;

                for (int j = k + 1; j < N; ++j)
                    Q[i * N + j] -= dot * v[j];
            }

            A[(k + 1) * N + k] = alpha;
            A[k * N + (k + 1)] = alpha;

            for (int i = k + 2; i < N; ++i)
            {
                A[i * N + k] = 0.0;
                A[k * N + i] = 0.0;
            }
        }

        // Extract tridiagonal matrix.
        for (int i = 0; i < N; ++i)
            d[i] = A[i * N + i];

        for (int i = 0; i < N - 1; ++i)
            e[i] = A[i * N + i + 1];

        e[N - 1] = 0.0;

        // Implicit shifted QL algorithm.
        for (int l = 0; l < N; ++l)
        {
            int iter = 0;

            while (true)
            {
                int m = l;

                while (m < N - 1)
                {
                    double threshold =
                        1e-14 * (sqrt(d[m] * d[m]) +
                                sqrt(d[m + 1] * d[m + 1]));

                    if (sqrt(e[m] * e[m]) <= threshold)
                        break;

                    ++m;
                }

                if (m == l)
                {
                    e[l] = 0.0;
                    break;
                }

                if (iter++ >= 64)
                    break;

                e[m] = 0.0;

                double g =
                    (d[l + 1] - d[l]) / (2.0 * e[l]);

                double r = sqrt(g * g + 1.0);

                g = d[m] - d[l] +
                    e[l] / (g + ((g >= 0.0) ? r : -r));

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

                    s = f / r;
                    c = g / r;

                    g = d[i + 1] - p;

                    r = (d[i] - g) * s + 2.0 * c * b;

                    p = s * r;

                    d[i + 1] = g + p;
                    g = c * r - b;

                    // Accumulate eigenvector rotation.
                    for (int j = 0; j < N; ++j)
                    {
                        double z = Q[j * N + i];

                        Q[j * N + i] =
                            c * z - s * Q[j * N + i + 1];

                        Q[j * N + i + 1] =
                            s * z + c * Q[j * N + i + 1];
                    }
                }

                d[l] -= p;
                e[l] = g;
                e[m] = 0.0;
            }
        }

        // Clamp eigenvalues and reconstruct.
        for (int i = 0; i < N; ++i)
        {
            for (int j = i; j < N; ++j)
            {
                double sum = 0.0;

                for (int k = 0; k < N; ++k)
                {
                    double lambda = (d[k] > 0.0) ? d[k] : 0.0;

                    sum += Q[i * N + k] *
                        lambda *
                        Q[j * N + k];
                }

                A[i * N + j] = sum;
                A[j * N + i] = sum;
            }
        }
    }


    static inline void project_to_psd_3x3x4x4(
        std::array<double, 144>& A)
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
                Q[i * N + j] = (i == j) ? 1.0 : 0.0;
        }

        // Householder tridiagonalization.
        for (int k = 0; k < N - 2; ++k)
        {
            double norm2 = 0.0;

            for (int i = k + 1; i < N; ++i)
                norm2 += A[i * N + k] * A[i * N + k];

            double norm = sqrt(norm2);

            if (norm == 0.0)
                continue;

            double x0 = A[(k + 1) * N + k];
            double alpha = (x0 >= 0.0) ? -norm : norm;

            for (int i = 0; i < N; ++i)
                v[i] = 0.0;

            v[k + 1] = x0 - alpha;

            for (int i = k + 2; i < N; ++i)
                v[i] = A[i * N + k];

            double vnorm2 = 0.0;

            for (int i = k + 1; i < N; ++i)
                vnorm2 += v[i] * v[i];

            double beta = 2.0 / vnorm2;

            // Calculate w.
            for (int i = k + 1; i < N; ++i)
            {
                double sum = 0.0;

                for (int j = k + 1; j < N; ++j)
                    sum += A[i * N + j] * v[j];

                w[i] = beta * sum;
            }

            double vAw = 0.0;

            for (int i = k + 1; i < N; ++i)
                vAw += v[i] * w[i];

            double gamma = -0.5 * beta * vAw;

            for (int i = k + 1; i < N; ++i)
                w[i] += gamma * v[i];

            // Symmetric rank-two update.
            for (int i = k + 1; i < N; ++i)
            {
                for (int j = i; j < N; ++j)
                {
                    double value =
                        A[i * N + j]
                        - v[i] * w[j]
                        - w[i] * v[j];

                    A[i * N + j] = value;
                    A[j * N + i] = value;
                }
            }

            // Accumulate Q.
            for (int i = 0; i < N; ++i)
            {
                double dot = 0.0;

                for (int j = k + 1; j < N; ++j)
                    dot += Q[i * N + j] * v[j];

                dot *= beta;

                for (int j = k + 1; j < N; ++j)
                    Q[i * N + j] -= dot * v[j];
            }

            A[(k + 1) * N + k] = alpha;
            A[k * N + (k + 1)] = alpha;

            for (int i = k + 2; i < N; ++i)
            {
                A[i * N + k] = 0.0;
                A[k * N + i] = 0.0;
            }
        }

        // Extract tridiagonal matrix.
        for (int i = 0; i < N; ++i)
            d[i] = A[i * N + i];

        for (int i = 0; i < N - 1; ++i)
            e[i] = A[i * N + i + 1];

        e[N - 1] = 0.0;

        // Implicit shifted QL algorithm.
        for (int l = 0; l < N; ++l)
        {
            int iter = 0;

            while (true)
            {
                int m = l;

                while (m < N - 1)
                {
                    double threshold =
                        1e-14 * (sqrt(d[m] * d[m]) +
                                sqrt(d[m + 1] * d[m + 1]));

                    if (sqrt(e[m] * e[m]) <= threshold)
                        break;

                    ++m;
                }

                if (m == l)
                {
                    e[l] = 0.0;
                    break;
                }

                if (iter++ >= 64)
                    break;

                e[m] = 0.0;

                double g =
                    (d[l + 1] - d[l]) / (2.0 * e[l]);

                double r = sqrt(g * g + 1.0);

                g = d[m] - d[l] +
                    e[l] / (g + ((g >= 0.0) ? r : -r));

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

                    s = f / r;
                    c = g / r;

                    g = d[i + 1] - p;

                    r = (d[i] - g) * s + 2.0 * c * b;

                    p = s * r;

                    d[i + 1] = g + p;
                    g = c * r - b;

                    // Accumulate eigenvector rotation.
                    for (int j = 0; j < N; ++j)
                    {
                        double z = Q[j * N + i];

                        Q[j * N + i] =
                            c * z - s * Q[j * N + i + 1];

                        Q[j * N + i + 1] =
                            s * z + c * Q[j * N + i + 1];
                    }
                }

                d[l] -= p;
                e[l] = g;
                e[m] = 0.0;
            }
        }

        // Clamp eigenvalues and reconstruct.
        for (int i = 0; i < N; ++i)
        {
            for (int j = i; j < N; ++j)
            {
                double sum = 0.0;

                for (int k = 0; k < N; ++k)
                {
                    double lambda = (d[k] > 0.0) ? d[k] : 0.0;

                    sum += Q[i * N + k] *
                        lambda *
                        Q[j * N + k];
                }

                A[i * N + j] = sum;
                A[j * N + i] = sum;
            }
        }
    }



}
