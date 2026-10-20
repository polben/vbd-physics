#include "double_math.h"
#include "ipc_derivatives.h"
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

TEST_F(IpcSecondDerivativeTest, TestFiniteVolumeHessian)
{
    dvec3 v0(0.6, 0.1, -0.1);
    dvec3 v1(0.01, 1.11, 0.0);
    dvec3 v2(0.1, -0.02, 0.01);
    dvec3 v3(-0.01, 0.0, 1.1);

    double scalingMin = 0.8;
    double scalingMax = 2.8;
    double scaleIncrement = 0.5;

    for(double s = scalingMin; s <= scalingMax; s += scaleIncrement){

        double restVolume = SharedMath::signed_tetrahedron_volume(
            v0 * s,
            v1 * s,
            v2 * s,
            v3 * s
        );

        double volumeStiffness = 1000.0;

        // Analytic Hessian.
        dmat3x4x4 analyticHessian =
            SharedMath::volume_potential_second_derivative(
                v0, v1, v2, v3,
                restVolume,
                volumeStiffness
            );

        // Finite-difference parameters.
        const double h = 1e-3;

        double f0 = SharedMath::volume_potential(
            v0, v1, v2, v3,
            restVolume,
            volumeStiffness
        );

        // Numerical 12x12 Hessian.
        double finiteHessian[12][12] = {};

        // Map a scalar degree of freedom to its vertex and coordinate.
        auto perturb =
            [&](int index, double amount,
                dvec3& p0, dvec3& p1,
                dvec3& p2, dvec3& p3)
            {
                p0 = v0;
                p1 = v1;
                p2 = v2;
                p3 = v3;

                int vertex = index / 3;
                int axis = index % 3;

                switch (vertex)
                {
                    case 0: p0[axis] += amount; break;
                    case 1: p1[axis] += amount; break;
                    case 2: p2[axis] += amount; break;
                    case 3: p3[axis] += amount; break;
                }
            };

        auto potential =
            [&](int i, double di, int j, double dj) -> double
            {
                dvec3 p0, p1, p2, p3;

                perturb(i, di, p0, p1, p2, p3);

                if (i != j)
                {
                    int vertex = j / 3;
                    int axis = j % 3;

                    switch (vertex)
                    {
                        case 0: p0[axis] += dj; break;
                        case 1: p1[axis] += dj; break;
                        case 2: p2[axis] += dj; break;
                        case 3: p3[axis] += dj; break;
                    }
                }

                return SharedMath::volume_potential(
                    p0, p1, p2, p3,
                    restVolume,
                    volumeStiffness
                );
            };

        // Compute the upper triangle of the numerical Hessian.
        for (int i = 0; i < 12; ++i)
        {
            for (int j = i; j < 12; ++j)
            {
                if (i == j)
                {
                    double fp = potential(i, h, i, 0.0);
                    double fm = potential(i, -h, i, 0.0);

                    finiteHessian[i][i] =
                        (fp - 2.0 * f0 + fm) / (h * h);
                }
                else
                {
                    double fpp = potential(i, h, j, h);
                    double fpm = potential(i, h, j, -h);
                    double fmp = potential(i, -h, j, h);
                    double fmm = potential(i, -h, j, -h);

                    double hij =
                        (fpp - fpm - fmp + fmm) / (4.0 * h * h);

                    finiteHessian[i][j] = hij;
                    finiteHessian[j][i] = hij;
                }
            }
        }

        // Extract the numerical 3x3 blocks and compare.
        dmat3x4x4 finiteBlocks;

        dmat3* blocks[4][4] =
        {
            { &finiteBlocks.m00, &finiteBlocks.m01,
            &finiteBlocks.m02, &finiteBlocks.m03 },

            { &finiteBlocks.m10, &finiteBlocks.m11,
            &finiteBlocks.m12, &finiteBlocks.m13 },

            { &finiteBlocks.m20, &finiteBlocks.m21,
            &finiteBlocks.m22, &finiteBlocks.m23 },

            { &finiteBlocks.m30, &finiteBlocks.m31,
            &finiteBlocks.m32, &finiteBlocks.m33 }
        };

        for (int a = 0; a < 4; ++a)
        {
            for (int b = 0; b < 4; ++b)
            {
                for (int i = 0; i < 3; ++i)
                {
                    for (int j = 0; j < 3; ++j)
                    {
                        (*blocks[a][b])(i, j) =
                            finiteHessian[a * 3 + i][b * 3 + j];
                    }
                }
            }
        }

        const double tolerance = 1e-4;

        SharedMath::ASSERT_DMAT3(
            analyticHessian.m00, finiteBlocks.m00, tolerance);
        SharedMath::ASSERT_DMAT3(
            analyticHessian.m01, finiteBlocks.m01, tolerance);
        SharedMath::ASSERT_DMAT3(
            analyticHessian.m02, finiteBlocks.m02, tolerance);
        SharedMath::ASSERT_DMAT3(
            analyticHessian.m03, finiteBlocks.m03, tolerance);

        SharedMath::ASSERT_DMAT3(
            analyticHessian.m10, finiteBlocks.m10, tolerance);
        SharedMath::ASSERT_DMAT3(
            analyticHessian.m11, finiteBlocks.m11, tolerance);
        SharedMath::ASSERT_DMAT3(
            analyticHessian.m12, finiteBlocks.m12, tolerance);
        SharedMath::ASSERT_DMAT3(
            analyticHessian.m13, finiteBlocks.m13, tolerance);

        SharedMath::ASSERT_DMAT3(
            analyticHessian.m20, finiteBlocks.m20, tolerance);
        SharedMath::ASSERT_DMAT3(
            analyticHessian.m21, finiteBlocks.m21, tolerance);
        SharedMath::ASSERT_DMAT3(
            analyticHessian.m22, finiteBlocks.m22, tolerance);
        SharedMath::ASSERT_DMAT3(
            analyticHessian.m23, finiteBlocks.m23, tolerance);

        SharedMath::ASSERT_DMAT3(
            analyticHessian.m30, finiteBlocks.m30, tolerance);
        SharedMath::ASSERT_DMAT3(
            analyticHessian.m31, finiteBlocks.m31, tolerance);
        SharedMath::ASSERT_DMAT3(
            analyticHessian.m32, finiteBlocks.m32, tolerance);
        SharedMath::ASSERT_DMAT3(
            analyticHessian.m33, finiteBlocks.m33, tolerance);

    }
}

TEST_F(IpcSecondDerivativeTest, TestVolumeBarrierSecondDerivative)
{
    const double volumeEpsilon = 0.1;
    const double eps = 1e-6;
    const double kTol = 1e-4;

    // Test volumes strictly inside the active barrier region.
    const double testVolumes[] = {
        0.01,
        0.025,
        0.05,
        0.075,
        0.099
    };

    for (double V : testVolumes) {

        // Analytical second derivative.
        double analyticalSecondDerivative =
            SharedMath::volume_barrier_second_derivative(
                V, volumeEpsilon
            );

        // Central finite differences of the first derivative.
        double Dplus = SharedMath::volume_barrier_derivative(
            V + eps, volumeEpsilon
        );

        double Dminus = SharedMath::volume_barrier_derivative(
            V - eps, volumeEpsilon
        );

        double finiteSecondDerivative =
            (Dplus - Dminus) / (2.0 * eps);

        EXPECT_NEAR(
            analyticalSecondDerivative,
            finiteSecondDerivative,
            kTol
        ) << "V = " << V
          << ", analytical = " << analyticalSecondDerivative
          << ", finite difference = " << finiteSecondDerivative;
    }
}

TEST_F(IpcSecondDerivativeTest, FiniteVolumeBarrierPotentialHessian)
{
    const double volumeEpsilon = 0.5;
    const double volumeBarrierStiffness = 1000.0;
    const double eps = 1e-6;
    const double kTol = 1e-3;

    dvec3 v0(1.02,  0.03, -0.02);
    dvec3 v1(0.02,  0.97,  0.04);
    dvec3 v2(0.01, -0.02,  0.03);
    dvec3 v3(-0.03, 0.02,  1.04);

    double V = SharedMath::signed_tetrahedron_volume(v0, v1, v2, v3);

    ASSERT_GT(V, 0.0);
    ASSERT_LT(V, volumeEpsilon);

    // Analytical positional Hessian.
    dmat3x4x4 analyticalHessian =
        SharedMath::volume_barrier_potential_second_derivative(
            v0, v1, v2, v3,
            volumeEpsilon,
            volumeBarrierStiffness
        );

    dmat3x4x4 finiteHessian;

    dvec3* vertices[] = { &v0, &v1, &v2, &v3 };

    dvec3x4* gradientsPlus[] = {
        nullptr, nullptr, nullptr, nullptr
    };

    dvec3x4* gradientsMinus[] = {
        nullptr, nullptr, nullptr, nullptr
    };

    // Access the four analytical gradient vectors for each perturbation.
    auto getGradient = [&](dvec3x4& G, int i) -> dvec3& {
        switch (i) {
            case 0: return G.e0;
            case 1: return G.e1;
            case 2: return G.e2;
            default: return G.e3;
        }
    };

    // Store pointers to the 16 Hessian blocks.
    dmat3* Hblocks[4][4] = {
        { &finiteHessian.m00, &finiteHessian.m01,
          &finiteHessian.m02, &finiteHessian.m03 },

        { &finiteHessian.m10, &finiteHessian.m11,
          &finiteHessian.m12, &finiteHessian.m13 },

        { &finiteHessian.m20, &finiteHessian.m21,
          &finiteHessian.m22, &finiteHessian.m23 },

        { &finiteHessian.m30, &finiteHessian.m31,
          &finiteHessian.m32, &finiteHessian.m33 }
    };

    // Initialize all finite-difference Hessian blocks to zero.
    dmat3 Z = dmat3(dvec3(0), dvec3(0), dvec3(0));

    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            *Hblocks[i][j] = Z;
        }
    }

    // Differentiate each vertex gradient with respect to each vertex coordinate.
    for (int j = 0; j < 4; ++j) {
        for (int axis = 0; axis < 3; ++axis) {

            dvec3 original = *vertices[j];

            // Positive perturbation.
            (*vertices[j])[axis] = original[axis] + eps;

            dvec3x4 Gplus =
                SharedMath::volume_barrier_potential_derivative(
                    v0, v1, v2, v3,
                    volumeEpsilon,
                    volumeBarrierStiffness
                );

            // Negative perturbation.
            (*vertices[j])[axis] = original[axis] - eps;

            dvec3x4 Gminus =
                SharedMath::volume_barrier_potential_derivative(
                    v0, v1, v2, v3,
                    volumeEpsilon,
                    volumeBarrierStiffness
                );

            *vertices[j] = original;

            for (int i = 0; i < 4; ++i) {

                dvec3 giPlus = getGradient(Gplus, i);
                dvec3 giMinus = getGradient(Gminus, i);

                dvec3 column =
                    (giPlus - giMinus) / (2.0 * eps);

                // The perturbed coordinate is the Hessian column.
                (*Hblocks[i][j])[axis] = column;
            }
        }
    }

    // Compare all 16 analytical and numerical Hessian blocks.
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {

            dmat3* analyticalBlocks[4][4] = {
                { &analyticalHessian.m00, &analyticalHessian.m01,
                  &analyticalHessian.m02, &analyticalHessian.m03 },

                { &analyticalHessian.m10, &analyticalHessian.m11,
                  &analyticalHessian.m12, &analyticalHessian.m13 },

                { &analyticalHessian.m20, &analyticalHessian.m21,
                  &analyticalHessian.m22, &analyticalHessian.m23 },

                { &analyticalHessian.m30, &analyticalHessian.m31,
                  &analyticalHessian.m32, &analyticalHessian.m33 }
            };

            for (int row = 0; row < 3; ++row) {
                for (int col = 0; col < 3; ++col) {

                    EXPECT_NEAR(
                        (*Hblocks[i][j])[col][row],
                        (*analyticalBlocks[i][j])[col][row],
                        kTol
                    ) << "Hessian block (" << i << ", " << j
                      << "), element (" << row << ", " << col << ")";
                }
            }
        }
    }
}
