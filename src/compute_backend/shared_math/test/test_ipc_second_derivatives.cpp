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

