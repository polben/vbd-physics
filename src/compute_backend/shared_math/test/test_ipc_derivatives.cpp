#include "double_math.h"
#include "ipc_derivatives.h"
#include "ipc_potentials.h"
#include "shared_test.h"
#include <gtest/gtest.h>


class IpcDerivativeTest : public ::testing::Test{
    static const inline double etol = 1e-10;
};


TEST_F(IpcDerivativeTest, UnscaledGravityTest){
    dvec3 pos = dvec3(1);
    double mass = 1.0;

    dvec3 gravityForce = SharedMath::gravity_derivative(pos, dvec3::gravity, mass);

    dvec3 expectedDerivative = -dvec3::gravity;

    SharedMath::ASSERT_DVEC3(expectedDerivative,  gravityForce);
}

TEST_F(IpcDerivativeTest, UnscaledGravityTest2){
    dvec3 pos = dvec3(2,-3,4);
    double mass = 3.0;
    dvec3 gravity2 = dvec3(12, 3.2, 33);

    dvec3 gravityForce = SharedMath::gravity_derivative(pos, gravity2, mass);

    dvec3 expectedDerivative = -gravity2 * mass;

    SharedMath::ASSERT_DVEC3(expectedDerivative,  gravityForce);
}

TEST_F(IpcDerivativeTest, TestUnscaledInerta){
    dvec3 x = dvec3(3);
    dvec3 x0 = dvec3(0);
    dvec3 v0 = dvec3(0);
    double dt = 0.1;
    double mass = 3.0;
    
    dvec3 inertraGradient = SharedMath::inerta_derivative(x, x0, v0, dt, mass);
    dvec3 expectedGradient = (x - x0) * mass;
    SharedMath::ASSERT_DVEC3(inertraGradient, expectedGradient);
    
}

TEST_F(IpcDerivativeTest, TestUnscaledInerta2){
    dvec3 x = dvec3(3);
    dvec3 x0 = dvec3(0);
    dvec3 v0 = dvec3(1);
    double dt = 0.1;
    double mass = 3.0;
    
    dvec3 inertraGradient = SharedMath::inerta_derivative(x, x0, v0, dt, mass);
    dvec3 pred = x0 + v0 * dt;
    dvec3 expectedGradient = (x - pred) * mass;
    SharedMath::ASSERT_DVEC3(inertraGradient, expectedGradient);
    
}

// Finite difference energies to see gradient validity

TEST_F(IpcDerivativeTest, FiniteGravity){
    dvec3 x = dvec3(1,2,23);
    double mass = 1.3;

    dvec3 gravityGradient = SharedMath::gravity_derivative(x, dvec3::gravity, mass);

    dvec3 finiteGradient;
    double eps = 1e-6;

    dvec3 xpx = x + dvec3(1, 0, 0) * eps;
    dvec3 xmx = x - dvec3(1, 0, 0) * eps;

    dvec3 xpy = x + dvec3(0, 1, 0) * eps;
    dvec3 xmy = x - dvec3(0, 1, 0) * eps;

    dvec3 xpz = x + dvec3(0, 0, 1) * eps;
    dvec3 xmz = x - dvec3(0, 0, 1) * eps;

    finiteGradient.x = 
        (SharedMath::gravity_potential(xpx, dvec3::gravity, mass) 
            - SharedMath::gravity_potential(xmx, dvec3::gravity, mass)) 
                / (2.0 * eps);

    finiteGradient.y = 
        (SharedMath::gravity_potential(xpy, dvec3::gravity, mass) 
            - SharedMath::gravity_potential(xmy, dvec3::gravity, mass)) 
                / (2.0 * eps);

    finiteGradient.z = 
        (SharedMath::gravity_potential(xpz, dvec3::gravity, mass) 
            - SharedMath::gravity_potential(xmz, dvec3::gravity, mass)) 
                / (2.0 * eps);

    SharedMath::ASSERT_DVEC3(finiteGradient, gravityGradient);

}

TEST_F(IpcDerivativeTest, FiniteInerta){
    dvec3 x = dvec3(1, 2, 23);
    dvec3 x0 = dvec3(0.5, 1, 2);
    dvec3 v0 = dvec3(1, 2, 3);
    double dt = 0.1;
    double mass = 1.3;

    dvec3 inertaGradient =
        SharedMath::inerta_derivative(x, x0, v0, dt, mass);

    dvec3 finiteGradient;
    // for smaller epsilons this will fail because of floating point cancellation
    // with this, its down to the 10th digit accuracy
    double eps = 1e-3;

    dvec3 xpx = x + dvec3(1, 0, 0) * eps;
    dvec3 xmx = x - dvec3(1, 0, 0) * eps;

    dvec3 xpy = x + dvec3(0, 1, 0) * eps;
    dvec3 xmy = x - dvec3(0, 1, 0) * eps;

    dvec3 xpz = x + dvec3(0, 0, 1) * eps;
    dvec3 xmz = x - dvec3(0, 0, 1) * eps;

    finiteGradient.x =
        (SharedMath::inerta_potential(xpx, x0, v0, dt, mass)
            - SharedMath::inerta_potential(xmx, x0, v0, dt, mass))
                / (2.0 * eps);

    finiteGradient.y =
        (SharedMath::inerta_potential(xpy, x0, v0, dt, mass)
            - SharedMath::inerta_potential(xmy, x0, v0, dt, mass))
                / (2.0 * eps);

    finiteGradient.z =
        (SharedMath::inerta_potential(xpz, x0, v0, dt, mass)
            - SharedMath::inerta_potential(xmz, x0, v0, dt, mass))
                / (2.0 * eps);

    SharedMath::ASSERT_DVEC3(finiteGradient, inertaGradient);
}

TEST_F(IpcDerivativeTest, TestUnscaledGroundField){
    dvec3 p0 = dvec3(0, 1, 0);

    dvec3 Gground_field_p0 = SharedMath::ground_field_derivative(p0, 0.0, 1.0);
    SharedMath::ASSERT_DVEC3(Gground_field_p0, dvec3::zero);

    dvec3 p1 = dvec3(10, -1, -10);

    dvec3 Gground_field_p1 = SharedMath::ground_field_derivative(p1, 0.0, 1.0);
    SharedMath::ASSERT_DVEC3(Gground_field_p1, dvec3(0, -1, 0) * 1.0 / 2.0);
    
}

TEST_F(IpcDerivativeTest, FiniteGroundField){
    dvec3 p0 = dvec3(0,-1,23);
    double groundHeight = 0;
    double groundStiffness = 10.0;

    dvec3 Gground_field = SharedMath::ground_field_derivative(p0, groundHeight, groundStiffness);

    dvec3 finiteGradient;
    double eps = 1e-6;

    dvec3 xpx = p0 + dvec3(1, 0, 0) * eps;
    dvec3 xmx = p0 - dvec3(1, 0, 0) * eps;

    dvec3 xpy = p0 + dvec3(0, 1, 0) * eps;
    dvec3 xmy = p0 - dvec3(0, 1, 0) * eps;

    dvec3 xpz = p0 + dvec3(0, 0, 1) * eps;
    dvec3 xmz = p0 - dvec3(0, 0, 1) * eps;

    finiteGradient.x = 
        (SharedMath::ground_field(xpx, groundHeight, groundStiffness) 
            - SharedMath::ground_field(xmx, groundHeight, groundStiffness)) 
                / (2.0 * eps);

    finiteGradient.y = 
        (SharedMath::ground_field(xpy, groundHeight, groundStiffness) 
            - SharedMath::ground_field(xmy, groundHeight, groundStiffness)) 
                / (2.0 * eps);

    finiteGradient.z = 
        (SharedMath::ground_field(xpz, groundHeight, groundStiffness) 
            - SharedMath::ground_field(xmz, groundHeight, groundStiffness)) 
                / (2.0 * eps);

    SharedMath::ASSERT_DVEC3(finiteGradient, Gground_field);
}

TEST_F(IpcDerivativeTest, TestSpringGradient){
    
    double springStiffness = 1000.0;
    
    dvec3 s0 = dvec3(1, 0, 0);
    dvec3 s1 = dvec3(1, 2, 3);

    double dist = length(s0 - s1);
    double restLength = 1.0;

    dvec3x2 springGradient = SharedMath::spring_derivative(s0, s1, restLength, springStiffness);

    dvec3 Gs0 = springGradient.e0;

    dvec3 fromS0toS1 = s1 - s0;
    dvec3 fromS1toS0 = s0 - s1;

    dvec3 Gs0_direction = normalize(Gs0);
    dvec3 s1s0_normalized = normalize(fromS1toS0);

    SharedMath::ASSERT_DVEC3(Gs0_direction, s1s0_normalized);

    ASSERT_DOUBLE_EQ(length(springGradient.e0), (dist - restLength) * springStiffness);
}

TEST_F(IpcDerivativeTest, GroundFieldGradient) {

    const double groundHeight = 0.5;
    const double groundStiffness = 1000.0;
    const double eps = 1e-6;
    const double kTol = 1e-6;

    const double testHeights[] = {
        -0.5,                 // Deep in the active region.
        0.0,                  // Active region.
        groundHeight - 1e-3,  // Just below the transition.
        groundHeight,         // Exactly at the transition.
        groundHeight + 1e-3,  // Just above the transition.
        1.0                   // Outside the active region.
    };

    for (double y : testHeights) {

        dvec3 x(0.37, y, -0.21);

        dvec3 analyticalGradient =
            SharedMath::ground_field_derivative(
                x, groundHeight, groundStiffness
            );

        dvec3 finiteGradient;

        for (int axis = 0; axis < 3; ++axis) {

            dvec3 xPlus = x;
            dvec3 xMinus = x;

            xPlus[axis] += eps;
            xMinus[axis] -= eps;

            double Eplus = SharedMath::ground_field(
                xPlus, groundHeight, groundStiffness
            );

            double Eminus = SharedMath::ground_field(
                xMinus, groundHeight, groundStiffness
            );

            finiteGradient[axis] =
                (Eplus - Eminus) / (2.0 * eps);
        }

        SharedMath::ASSERT_DVEC3(
            finiteGradient,
            analyticalGradient,
            kTol
        );
    }
}


TEST_F(IpcDerivativeTest, SpringGradient) {

    const double springStiffness = 1250.0;
    const double eps = 1e-6;
    const double kTol = 1e-6;

    struct SpringTestCase {
        dvec3 s0;
        dvec3 s1;
        double restLength;
    };

    const SpringTestCase testCases[] = {
        // Stretched spring.
        {
            dvec3(1.2, 0.4, -0.3),
            dvec3(0.1, 0.2, 0.5),
            0.8
        },

        // Compressed spring.
        {
            dvec3(0.8, 0.5, 0.2),
            dvec3(0.1, -0.2, 0.3),
            1.5
        },

        // Near-rest-length spring.
        {
            dvec3(1.0, 0.0, 0.0),
            dvec3(0.0, 0.0, 0.0),
            1.01
        }
    };

    for (const auto& testCase : testCases) {

        dvec3 s0 = testCase.s0;
        dvec3 s1 = testCase.s1;
        double restLength = testCase.restLength;

        dvec3x2 analyticalGradient =
            SharedMath::spring_derivative(
                s0, s1, restLength, springStiffness
            );

        dvec3x2 finiteGradient;

        dvec3* vertices[] = { &s0, &s1 };

        dvec3* gradients[] = {
            &finiteGradient.e0,
            &finiteGradient.e1
        };

        for (int i = 0; i < 2; ++i) {
            for (int axis = 0; axis < 3; ++axis) {

                dvec3 original = *vertices[i];

                // Positive perturbation.
                (*vertices[i])[axis] = original[axis] + eps;

                double Eplus = SharedMath::spring_potential(
                    s0, s1, restLength, springStiffness
                );

                // Negative perturbation.
                (*vertices[i])[axis] = original[axis] - eps;

                double Eminus = SharedMath::spring_potential(
                    s0, s1, restLength, springStiffness
                );

                // Restore the vertex.
                *vertices[i] = original;

                (*gradients[i])[axis] =
                    (Eplus - Eminus) / (2.0 * eps);
            }
        }

        SharedMath::ASSERT_DVEC3(
            finiteGradient.e0,
            analyticalGradient.e0,
            kTol
        );

        SharedMath::ASSERT_DVEC3(
            finiteGradient.e1,
            analyticalGradient.e1,
            kTol
        );
    }
}


TEST_F(IpcDerivativeTest, FiniteVolumeGradient) {

    double volumeStiffness = 1000.0;

    dvec3 v0(1.02,  0.03, -0.02);
    dvec3 v1(0.02,  0.97,  0.04);
    dvec3 v2(0.01, -0.02,  0.03);
    dvec3 v3(-0.03, 0.02,  1.04);



    double scalingMin = 0.5;
    double scalingMax = 2.8;
    double scaleIncrement = 0.5;

    for(double s = scalingMin; s <= scalingMax; s += scaleIncrement){

        double restVolume = SharedMath::signed_tetrahedron_volume(
            v0 * s,
            v1 * s,
            v2 * s,
            v3 * s
        );

        dvec3x4 analyticalGradient = SharedMath::volume_potential_derivative(
            v0, v1, v2, v3, restVolume, volumeStiffness
        );

        dvec3x4 finiteGradient;

        // Central finite differences.
        double eps = 1e-3;

        dvec3* vertices[] = { &v0, &v1, &v2, &v3 };
        dvec3* gradients[] = {
            &finiteGradient.e0,
            &finiteGradient.e1,
            &finiteGradient.e2,
            &finiteGradient.e3
        };

        for (int i = 0; i < 4; ++i) {
            for (int axis = 0; axis < 3; ++axis) {

                dvec3 original = *vertices[i];

                // Positive perturbation.
                (*vertices[i])[axis] = original[axis] + eps;

                double Eplus = SharedMath::volume_potential(
                    v0, v1, v2, v3, restVolume, volumeStiffness
                );

                // Negative perturbation.
                (*vertices[i])[axis] = original[axis] - eps;

                double Eminus = SharedMath::volume_potential(
                    v0, v1, v2, v3, restVolume, volumeStiffness
                );

                // Restore the original vertex.
                *vertices[i] = original;

                (*gradients[i])[axis] = (Eplus - Eminus) / (2.0 * eps);
            }
        }

        const double kTol = 1e-8;

        // Compare analytical and numerical gradients.
        SharedMath::ASSERT_DVEC3(finiteGradient.e0, analyticalGradient.e0, kTol);
        SharedMath::ASSERT_DVEC3(finiteGradient.e1, analyticalGradient.e1, kTol);
        SharedMath::ASSERT_DVEC3(finiteGradient.e2, analyticalGradient.e2, kTol);
        SharedMath::ASSERT_DVEC3(finiteGradient.e3, analyticalGradient.e3, kTol);
    }
}


TEST_F(IpcDerivativeTest, TestVolumeBarrierDerivative){
    const double volumeEpsilon = 0.1;
    const double eps = 1e-6;
    const double kTol = 1e-6;

    // Test several volumes inside the active barrier region.
    const double testVolumes[] = {
        0.01,
        0.025,
        0.05,
        0.075,
        0.099
    };

    for (double V : testVolumes) {

        // Analytical derivative.
        double analyticalDerivative =
            SharedMath::volume_barrier_derivative(
                V, volumeEpsilon
            );

        // Central finite differences.
        double Eplus = SharedMath::volume_barrier(
            V + eps, volumeEpsilon
        );

        double Eminus = SharedMath::volume_barrier(
            V - eps, volumeEpsilon
        );

        double finiteDerivative =
            (Eplus - Eminus) / (2.0 * eps);

        EXPECT_NEAR(
            analyticalDerivative,
            finiteDerivative,
            kTol
        ) << "V = " << V
          << ", analytical = " << analyticalDerivative
          << ", finite difference = " << finiteDerivative;
    }
}

TEST_F(IpcDerivativeTest, FiniteVolumeBarrierPotentialGradient)
{
    const double volumeEpsilon = 0.5;
    const double volumeBarrierStiffness = 1000.0;
    const double eps = 1e-6;
    const double kTol = 1e-4;

    dvec3 v0(1.02,  0.03, -0.02);
    dvec3 v1(0.02,  0.97,  0.04);
    dvec3 v2(0.01, -0.02,  0.03);
    dvec3 v3(-0.03, 0.02,  1.04);

    // Ensure the tetrahedron is inside the active barrier region.
    double V = SharedMath::signed_tetrahedron_volume(v0, v1, v2, v3);

    ASSERT_GT(V, 0.0);
    ASSERT_LT(V, volumeEpsilon);

    // Analytical positional gradient.
    dvec3x4 analyticalGradient =
        SharedMath::volume_barrier_potential_derivative(
            v0, v1, v2, v3,
            volumeEpsilon,
            volumeBarrierStiffness
        );

    dvec3x4 finiteGradient;

    dvec3* vertices[] = { &v0, &v1, &v2, &v3 };

    dvec3* gradients[] = {
        &finiteGradient.e0,
        &finiteGradient.e1,
        &finiteGradient.e2,
        &finiteGradient.e3
    };

    // Central finite differences of the potential.
    for (int i = 0; i < 4; ++i) {
        for (int axis = 0; axis < 3; ++axis) {

            dvec3 original = *vertices[i];

            (*vertices[i])[axis] = original[axis] + eps;

            double Eplus =
                SharedMath::volume_barrier_potential(
                    v0, v1, v2, v3,
                    volumeEpsilon,
                    volumeBarrierStiffness
                );

            (*vertices[i])[axis] = original[axis] - eps;

            double Eminus =
                SharedMath::volume_barrier_potential(
                    v0, v1, v2, v3,
                    volumeEpsilon,
                    volumeBarrierStiffness
                );

            *vertices[i] = original;

            (*gradients[i])[axis] =
                (Eplus - Eminus) / (2.0 * eps);
        }
    }

    SharedMath::ASSERT_DVEC3(
        finiteGradient.e0, analyticalGradient.e0, kTol
    );

    SharedMath::ASSERT_DVEC3(
        finiteGradient.e1, analyticalGradient.e1, kTol
    );

    SharedMath::ASSERT_DVEC3(
        finiteGradient.e2, analyticalGradient.e2, kTol
    );

    SharedMath::ASSERT_DVEC3(
        finiteGradient.e3, analyticalGradient.e3, kTol
    );
}
