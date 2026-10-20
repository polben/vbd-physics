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
    dvec3 s1 = dvec3(2, 0, 0);

    double springStiffness = 10.0;
    double restLength = 1.0;


    double Es = SharedMath::spring_potential(s0, s1, restLength, springStiffness);

    double stretch = abs(length(s0 - s1 ) - restLength);
    double Eexpected = 0.5 * stretch * stretch * springStiffness;
    
    ASSERT_DOUBLE_EQ(Es, Eexpected);
}

TEST_F(IpcPotentialTest, TestGroundField){
    dvec3 p0 = dvec3(0, 1, 0);
    double groundHeight = 0.0;
    double groundStiffness = 1.0;

    double Eground_field = SharedMath::ground_field(p0, groundHeight, groundStiffness);

    ASSERT_DOUBLE_EQ(Eground_field, 0.0);

    double Eground_zero = SharedMath::ground_field(dvec3(0), 0, 1.0);
    ASSERT_DOUBLE_EQ(Eground_zero, 0);

    double Eground_below = SharedMath::ground_field(dvec3(0, -1, 0), 0, 1.0);
    ASSERT_EQ(Eground_below, 1.0/6.0); // 1^3/6

    double Eground_below_sideways = SharedMath::ground_field(dvec3(1, -1, -6), 0, 2.0);
    ASSERT_EQ(Eground_below_sideways, 1.0/6.0 * 2.0); // 1^3/6 * groundstiffness := 2
}

TEST_F(IpcPotentialTest, TestVolume){
    dvec3 v0, v1, v2, v3;
    v0 = dvec3(1,0,0);
    v1 = dvec3(0,1,0);
    v3 = dvec3(0,0,1);
    v2 = dvec3(0,0,0);

    double expectedVolume = 1.0 / 6.0;

    double actualVolume = SharedMath::signed_tetrahedron_volume(v0, v1, v2, v3);
    ASSERT_EQ(expectedVolume, actualVolume);

}

TEST_F(IpcPotentialTest, TestVolumePotential){
    dvec3 v0, v1, v2, v3;
    v0 = dvec3(1,0,0);
    v1 = dvec3(0,1,0);
    v3 = dvec3(0,0,1);
    v2 = dvec3(0,0,0);

    double volumestiffness = 2.0;
    double volume = SharedMath::signed_tetrahedron_volume(v0, v1, v2, v3);
    double restVolume = SharedMath::signed_tetrahedron_volume(v0, v1, v2, v3) / 2;
    double Evol = SharedMath::volume_potential(v0, v1, v2, v3, restVolume, volumestiffness);

    double Eexpected = 1.0 / 2.0 * volumestiffness * (restVolume - volume) * (restVolume - volume);
    ASSERT_EQ(Evol, Eexpected);

}