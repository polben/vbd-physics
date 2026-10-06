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