#include "double_math.h"
#include "ipc_potentials.h"
#include <gtest/gtest.h>


class IpcPotentialTest : public ::testing::Test{

};


TEST_F(IpcPotentialTest, TestGravityPotential){
    
    dvec3 pos = dvec3(1,2,3);
    double mass = 2;

    double actualPotential = SharedMath::gravity_potential(pos, dvec3::gravity, mass);
    double expectedPotentialEnergy = -dot(pos, dvec3::gravity) * mass;

    ASSERT_DOUBLE_EQ(actualPotential, expectedPotentialEnergy);
}

TEST_F(IpcPotentialTest, TestInertaPotentialRest){
    
    dvec3 x0 = dvec3(1, 0, 0);
    dvec3 x = dvec3(0, 0, 0);
    dvec3 v0 = dvec3(-1, 0, 0);
    double mass = 5;
    double dt = 1;

    double inertalEnergy = SharedMath::inerta_potential(x, x0, v0, dt, mass);

    ASSERT_DOUBLE_EQ(inertalEnergy, 0);
}

TEST_F(IpcPotentialTest, TestInertaPotentialEnergy){
    
    dvec3 x0 = dvec3(0, 0, 0);
    dvec3 x = dvec3(0, 0, 0);
    dvec3 v0 = dvec3(2, 0, 0);
    double mass = 5;
    double dt = 1;

    double inertalEnergy = SharedMath::inerta_potential(x, x0, v0, dt, mass);
    double expectedEnergy = (2 - 0) * 5;
    ASSERT_DOUBLE_EQ(inertalEnergy, expectedEnergy);
}

TEST_F(IpcPotentialTest, TestSpringEnergy){
    
    dvec3 s0 = dvec3(0, 0, 0);
    dvec3 s1 = dvec3(1, 1, 1);

    double springStiffness = 10.0;
    double restLength = 1.0;


    double Es = SharedMath::spring_potential(s0, s1, restLength, springStiffness);

    double Eexpected = (length(s0 - s1) - restLength) * springStiffness;
    
    ASSERT_DOUBLE_EQ(Es, Eexpected);
}