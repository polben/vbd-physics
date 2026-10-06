#include "double_math.h"
#include "ipc_potentials.h"
#include "ipc_second_derivatives.h"
#include "shared_test.h"
#include <gtest/gtest.h>


class IpcSecondDerivativeTest : public ::testing::Test{
    static const inline double etol = 1e-10;
};


TEST_F(IpcSecondDerivativeTest, TestUnscaledInertaHessians){
    
    double mass = 13;
    int idx = 13;

    idmat3 inertaHessian = SharedMath::inerta_hessian(idx, mass);

    ASSERT_EQ(inertaHessian.r, idx);
    ASSERT_EQ(inertaHessian.c, idx);
    SharedMath::ASSERT_DMAT3(inertaHessian.m, dmat3::identity * mass);

    idmat3 inertaHessianZero = SharedMath::inerta_hessian(idx, 0.0);
    SharedMath::ASSERT_DMAT3(inertaHessianZero.m, dmat3::zero);
}

TEST_F(IpcSecondDerivativeTest, TestFiniteInertaHessian) {
    double mass = 1.0;
    double dt = 0.1;
    int idx = 0;

    dvec3 x  = dvec3(1);
    dvec3 v0 = dvec3(2);
    dvec3 x0 = dvec3(7);

    // Analytic Hessian
    idmat3 analyticHessian = SharedMath::inerta_hessian(idx, mass);

    // Finite-difference parameters
    const double h = 1e-3;

    // Potential at the center
    double f0 = SharedMath::inerta_potential(x, x0, v0, dt, mass);

    dmat3 finiteHessian;

    for (int i = 0; i < 3; ++i) {
        dvec3 ei(0);
        ei[i] = 1.0;

        // Diagonal: d^2f/dxi^2
        double fp = SharedMath::inerta_potential(
            x + h * ei, x0, v0, dt, mass);

        double fm = SharedMath::inerta_potential(
            x - h * ei, x0, v0, dt, mass);

        finiteHessian(i, i) = (fp - 2.0 * f0 + fm) / (h * h);

        // Off-diagonal: d^2f/dxi dxj
        for (int j = i + 1; j < 3; ++j) {
            dvec3 ej(0);
            ej[j] = 1.0;

            double fpp = SharedMath::inerta_potential(
                x + h * ei + h * ej, x0, v0, dt, mass);

            double fpm = SharedMath::inerta_potential(
                x + h * ei - h * ej, x0, v0, dt, mass);

            double fmp = SharedMath::inerta_potential(
                x - h * ei + h * ej, x0, v0, dt, mass);

            double fmm = SharedMath::inerta_potential(
                x - h * ei - h * ej, x0, v0, dt, mass);

            double hij = (fpp - fpm - fmp + fmm) / (4.0 * h * h);

            finiteHessian(i, j) = hij;
            finiteHessian(j, i) = hij;
        }
    }

    SharedMath::ASSERT_DMAT3(analyticHessian.m, finiteHessian, 1e-6);
}

TEST_F(IpcSecondDerivativeTest, TestFiniteGroundFieldHessian)
{
    dvec3 x = dvec3(10.0, -1.0, -23.0);

    double groundHeight = 0.0;
    double groundStiffness = 10.0;

    // Analytic Hessian
    dmat3 analyticHessian =
        SharedMath::ground_field_hessian(
            x, groundHeight, groundStiffness);

    // Finite-difference parameters
    const double h = 1e-3;

    // Potential at the center
    double f0 =
        SharedMath::ground_field(
            x, groundHeight, groundStiffness);

    dmat3 finiteHessian;

    for (int i = 0; i < 3; ++i) {
        dvec3 ei(0.0);
        ei[i] = 1.0;

        // Diagonal: d²f / dxi²
        double fp =
            SharedMath::ground_field(
                x + h * ei,
                groundHeight,
                groundStiffness);

        double fm =
            SharedMath::ground_field(
                x - h * ei,
                groundHeight,
                groundStiffness);

        finiteHessian(i, i) =
            (fp - 2.0 * f0 + fm) / (h * h);

        // Off-diagonal: d²f / dxi dxj
        for (int j = i + 1; j < 3; ++j) {
            dvec3 ej(0.0);
            ej[j] = 1.0;

            double fpp =
                SharedMath::ground_field(
                    x + h * ei + h * ej,
                    groundHeight,
                    groundStiffness);

            double fpm =
                SharedMath::ground_field(
                    x + h * ei - h * ej,
                    groundHeight,
                    groundStiffness);

            double fmp =
                SharedMath::ground_field(
                    x - h * ei + h * ej,
                    groundHeight,
                    groundStiffness);

            double fmm =
                SharedMath::ground_field(
                    x - h * ei - h * ej,
                    groundHeight,
                    groundStiffness);

            double hij =
                (fpp - fpm - fmp + fmm)
                / (4.0 * h * h);

            finiteHessian(i, j) = hij;
            finiteHessian(j, i) = hij;
        }
    }

    SharedMath::ASSERT_DMAT3(
        analyticHessian,
        finiteHessian,
        1e-6);
}

TEST_F(IpcSecondDerivativeTest, TestFiniteSpringHessian)
{
    dvec3 s0 = dvec3(10.0, -1.0, -23.0);
    dvec3 s1 = dvec3(4.0, 2.0, -20.0);

    double restLength = 4.0;
    double springStiffness = 10.0;

    // Analytic Hessian
    dmat3x2x2 analyticHessian =
        SharedMath::spring_hessian(
            s0,
            s1,
            restLength,
            springStiffness);

    // Finite-difference parameters
    const double h = 1e-4;

    // Center potential
    double f0 =
        SharedMath::spring_potential(
            s0,
            s1,
            restLength,
            springStiffness);

    dmat3x2x2 finiteHessian;

    // We have 6 variables:
    //
    // 0 -> s0.x
    // 1 -> s0.y
    // 2 -> s0.z
    // 3 -> s1.x
    // 4 -> s1.y
    // 5 -> s1.z

    auto perturb =
        [&](int index, double amount, dvec3& p0, dvec3& p1)
        {
            p0 = s0;
            p1 = s1;

            if (index < 3)
            {
                p0[index] += amount;
            }
            else
            {
                p1[index - 3] += amount;
            }
        };

    // Compute every entry of the 6x6 Hessian.
    for (int i = 0; i < 6; ++i)
    {
        for (int j = i; j < 6; ++j)
        {
            dvec3 pi_plus,  pj_plus;
            dvec3 pi_minus, pj_minus;

            if (i == j)
            {
                // Diagonal:
                //
                // Hii = [f(x+h ei) - 2f(x) + f(x-h ei)] / h²

                dvec3 xp0, xp1;
                dvec3 xm0, xm1;

                perturb(i,  h, xp0, xp1);
                perturb(i, -h, xm0, xm1);

                double fp =
                    SharedMath::spring_potential(
                        xp0, xp1,
                        restLength,
                        springStiffness);

                double fm =
                    SharedMath::spring_potential(
                        xm0, xm1,
                        restLength,
                        springStiffness);

                double Hii =
                    (fp - 2.0 * f0 + fm)
                    / (h * h);

                if (i < 3)
                    finiteHessian.m00(i, i) = Hii;
                else
                    finiteHessian.m11(i - 3, i - 3) = Hii;
            }
            else
            {
                // Off-diagonal:
                //
                // Hij =
                //   [f(+i,+j) - f(+i,-j)
                //    - f(-i,+j) + f(-i,-j)]
                //   / (4h²)

                dvec3 xpp0, xpp1;
                dvec3 xpm0, xpm1;
                dvec3 xmp0, xmp1;
                dvec3 xmm0, xmm1;

                // +i +j
                perturb(i,  h, xpp0, xpp1);
                if (j < 3)
                    xpp0[j] += h;
                else
                    xpp1[j - 3] += h;

                // +i -j
                perturb(i,  h, xpm0, xpm1);
                if (j < 3)
                    xpm0[j] -= h;
                else
                    xpm1[j - 3] -= h;

                // -i +j
                perturb(i, -h, xmp0, xmp1);
                if (j < 3)
                    xmp0[j] += h;
                else
                    xmp1[j - 3] += h;

                // -i -j
                perturb(i, -h, xmm0, xmm1);
                if (j < 3)
                    xmm0[j] -= h;
                else
                    xmm1[j - 3] -= h;

                double fpp =
                    SharedMath::spring_potential(
                        xpp0, xpp1,
                        restLength,
                        springStiffness);

                double fpm =
                    SharedMath::spring_potential(
                        xpm0, xpm1,
                        restLength,
                        springStiffness);

                double fmp =
                    SharedMath::spring_potential(
                        xmp0, xmp1,
                        restLength,
                        springStiffness);

                double fmm =
                    SharedMath::spring_potential(
                        xmm0, xmm1,
                        restLength,
                        springStiffness);

                double Hij =
                    (fpp - fpm - fmp + fmm)
                    / (4.0 * h * h);

                // Store in the appropriate 3x3 block.
                if (i < 3 && j < 3)
                {
                    finiteHessian.m00(i, j) = Hij;
                    finiteHessian.m00(j, i) = Hij;
                }
                else if (i < 3 && j >= 3)
                {
                    finiteHessian.m01(i, j - 3) = Hij;
                    finiteHessian.m10(j - 3, i) = Hij;
                }
                else
                {
                    finiteHessian.m11(i - 3, j - 3) = Hij;
                    finiteHessian.m11(j - 3, i - 3) = Hij;
                }
            }
        }
    }

    SharedMath::ASSERT_DMAT3(analyticHessian.m00, finiteHessian.m00, 1e4);
    SharedMath::ASSERT_DMAT3(analyticHessian.m01, finiteHessian.m01, 1e4);
    SharedMath::ASSERT_DMAT3(analyticHessian.m10, finiteHessian.m10, 1e4);
    SharedMath::ASSERT_DMAT3(analyticHessian.m11, finiteHessian.m11, 1e4);
    
}

