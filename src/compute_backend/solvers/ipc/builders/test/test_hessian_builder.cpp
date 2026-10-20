#include "app.h"
#include "compute_buffer_manager.h"
#include "compute_utilities.h"
#include "double_math.h"
#include "hessian_builder2.h"
#include "ipc_second_derivatives.h"
#include "ipc_solver.h"
#include "shared_test.h"
#include "test_context.h"
#include <gtest/gtest.h>
#include <vector>


class TestHessianBuilder : public ::testing::Test{
public:

    std::unique_ptr<Application> app;
    std::unique_ptr<TestContext> ctx;
    std::unique_ptr<IpcSolver> solver; // todo: important: reverse order of destruction! segfault!

    HessianBuilder2* hBuilder;

protected:
    void SetUp() override{
        app = std::make_unique<Application>();
        ctx = std::make_unique<TestContext>(app.get());
        solver = std::make_unique<IpcSolver>(ctx.get());

        hBuilder = solver->GetHessianBuilder();

    }

    void TearDown() override{
        

    }

};

TEST_F(TestHessianBuilder, TestCopyTmpHessians){
    int numElements = 10;

    ComputeBufferManager* bm = solver->BufferManager();

    std::vector<idmat3> builtHessians(numElements);
    for(int i = 0; i < numElements; i++){
        idmat3 Mij;
        Mij.r = i;
        Mij.c = i;
        Mij.m = dmat3::identity * i;
        builtHessians[i] = Mij;
    }

    auto TEMP_H = hBuilder->GetTempH();

    ComputeUtilities::ensureBuffer<idmat3>(TEMP_H, numElements, bm);
    bm->setData(TEMP_H, builtHessians);
    
    hBuilder->CopyTempHessians(numElements);

    ASSERT_EQ(hBuilder->NumHessians(), numElements);

    std::vector<idmat3> copiedHessians;
    bm->getData(hBuilder->GetH(), copiedHessians);

    for(int i = 0; i < numElements; i++){
        SharedMath::ASSERT_DMAT3(
            copiedHessians[i].m, dmat3::identity * i);
        ASSERT_EQ(
            copiedHessians[i].r, i);
        ASSERT_EQ(
            copiedHessians[i].c, i);        
    }

    hBuilder->CopyTempHessians(numElements);

    ASSERT_EQ(hBuilder->NumHessians(), numElements * 2);

    bm->getData(hBuilder->GetH(), copiedHessians);

    for(int i = 0; i < numElements; i++){
        SharedMath::ASSERT_DMAT3(
            copiedHessians[i].m, dmat3::identity * i);
        ASSERT_EQ(
            copiedHessians[i].r, i);
        ASSERT_EQ(
            copiedHessians[i].c, i);        
    }

    for(int i = 0; i < numElements; i++){
        SharedMath::ASSERT_DMAT3(
            copiedHessians[i + numElements].m, dmat3::identity * i);
        ASSERT_EQ(
            copiedHessians[i + numElements].r, i);
        ASSERT_EQ(
            copiedHessians[i + numElements].c, i);        
    }

    hBuilder->CopyTempHessians(1);

    ASSERT_EQ(hBuilder->NumHessians(), numElements * 2 + 1);

    bm->getData(hBuilder->GetH(), copiedHessians);

    SharedMath::ASSERT_DMAT3(copiedHessians[numElements * 2].m, dmat3::identity * 0);
}

TEST_F(TestHessianBuilder, TestInerta){

    ComputeBufferManager* bm = solver->BufferManager();

    int numElements = 100;

    std::vector<dvec3> position(numElements);
    std::vector<dvec3> velocity(numElements);
    std::vector<double> mass(numElements);
    for(int i = 0; i < numElements; i++){
        position[i] = dvec3(i);
        velocity[i] = dvec3(i);
        mass[i] = i;
    }


    ComputeUtilities::ensureBuffer<dvec3>(solver->POSITION, numElements, bm);
    ComputeUtilities::ensureBuffer<dvec3>(solver->VELOCITY, numElements, bm);
    ComputeUtilities::ensureBuffer<dvec3>(solver->GetIpcUtils()->GetX(), numElements, bm);
    ComputeUtilities::ensureBuffer<double>(solver->GetIpcUtils()->GetM(), numElements, bm);

    bm->setData(solver->POSITION, position);
    bm->setData(solver->VELOCITY, velocity);
    bm->setData(solver->GetIpcUtils()->GetX(), position);
    bm->setData(solver->GetIpcUtils()->GetM(), mass);

    int builtHessians = hBuilder->BuildInertaHessians();

    ASSERT_EQ(builtHessians, numElements);

    std::vector<idmat3> hessians;
    bm->getData(hBuilder->GetTempH(), hessians);

    ASSERT_EQ(hessians.size(), numElements);

    for(int i = 0; i < builtHessians; i++){
        idmat3 h = hessians[i];
        ASSERT_EQ(h.r, i);
        ASSERT_EQ(h.c, i);
        SharedMath::ASSERT_DMAT3(hessians[i].m, dmat3::identity * mass[i]);
    }
}

TEST_F(TestHessianBuilder, TestGroundFieldHessians){

    ComputeBufferManager* bm = solver->BufferManager();

    int numElements = 100;

    std::vector<dvec3> position(numElements);
    for(int i = 0; i < numElements; i++){
        position[i] = dvec3(i);
    }


    ComputeUtilities::ensureBuffer<dvec3>(solver->GetIpcUtils()->GetX(), numElements, bm);

    bm->setData(solver->GetIpcUtils()->GetX(), position);

    double deltatime = 0.1;
    double groundHeight = 0.0;
    double groundStiffness = 2.0;

    int builtHessians = hBuilder->BuildGroundFieldHessians(deltatime, groundHeight, groundStiffness);

    ASSERT_EQ(builtHessians, numElements);

    std::vector<idmat3> hessians;
    bm->getData(hBuilder->GetTempH(), hessians);

    ASSERT_EQ(hessians.size(), numElements);

    for(int i = 0; i < builtHessians; i++){
        idmat3 h = hessians[i];
        ASSERT_EQ(h.r, i);
        ASSERT_EQ(h.c, i);

        dmat3 expectedHessian = SharedMath::ground_field_hessian(position[i], groundHeight, groundStiffness) 
            * deltatime * deltatime;

        SharedMath::ASSERT_DMAT3(hessians[i].m, expectedHessian);
    }
}

TEST_F(TestHessianBuilder, TestSpringHessian){

    int numElements = 3;
    
    ComputeBufferManager* bm = solver->BufferManager();

    std::vector<dvec3> position(numElements);
    for(int i = 0; i < numElements; i++){
        position[i] = dvec3(i - numElements / 2.0);
    }

    std::vector<spring> springs;
    for(int i = 0; i < numElements; i++){
        for(int j = 0; j < numElements; j++){
            dvec3 p0 = position[i];
            dvec3 p1 = position[j];
            double dist = length(p0 - p1) / 2.0;
            spring s;
            s.a = i;
            s.b = j;
            s.dist = dist;
            springs.push_back(s);
        }
    }


    ComputeUtilities::ensureBuffer<dvec3>(solver->GetIpcUtils()->GetX(), numElements, bm);
    ComputeUtilities::ensureBuffer<dvec3>(solver->POSITION, numElements, bm);
    ComputeUtilities::ensureBuffer<spring>(solver->DISTANCE, springs.size(), bm);
    bm->setData(solver->GetIpcUtils()->GetX(), position);
    bm->setData(solver->POSITION, position);
    bm->setData(solver->DISTANCE, springs);

    double dt = 0.1;
    double springStiffness = 10;

    int builtHessians = hBuilder->BuildSpringHessians(dt, springStiffness);

    ASSERT_EQ(builtHessians, springs.size() * 4);

    std::vector<idmat3> springHessians;
    bm->getData(hBuilder->GetTempH(), springHessians);

    ASSERT_EQ(springHessians.size(), springs.size() * 4);

    for(int i = 0; i < springs.size(); i++){
        const auto& spring = springs[i];

        dvec3 s0 = position[spring.a];
        dvec3 s1 = position[spring.b];

        dmat3x2x2 springH = SharedMath::spring_hessian(s0, s1, spring.dist, springStiffness);

        SharedMath::ASSERT_DMAT3(springH.m00 * dt * dt, springHessians[i * 4 + 0].m);
        SharedMath::ASSERT_DMAT3(springH.m01 * dt * dt, springHessians[i * 4 + 1].m);
        SharedMath::ASSERT_DMAT3(springH.m10 * dt * dt, springHessians[i * 4 + 2].m);
        SharedMath::ASSERT_DMAT3(springH.m11 * dt * dt, springHessians[i * 4 + 3].m);

    }

}

TEST_F(TestHessianBuilder, TestVolumeHessian){
    int numTets = 10;

    ComputeBufferManager* bm = solver->BufferManager();

    std::vector<dvec3> position;
    for(int i = 0; i < numTets; i++){
        dvec3 v0 = dvec3(0,0,0) * (i + 1) * 0.1;
        dvec3 v1 = dvec3(0,1,0) * (i + 1) * 0.1;
        dvec3 v2 = dvec3(1,0,0) * (i + 1) * 0.1;
        dvec3 v3 = dvec3(1) * (i + 1);

        position.push_back(v0);
        position.push_back(v1);
        position.push_back(v2);
        position.push_back(v3);
    }

    std::vector<tetrahedron> tetras;
    for(int i = 0; i < numTets; i++){
        tetrahedron t;
        t.v0 = i * 4 + 0;
        t.v1 = i * 4 + 1;
        t.v2 = i * 4 + 2;
        t.v3 = i * 4 + 3;

        t.restVolume = SharedMath::signed_tetrahedron_volume(
            position[t.v0], position[t.v1], position[t.v2], position[t.v3]);

        t.restVolume /= 2; // tense volumes

        tetras.push_back(t);
    }

    std::string TETS = "testTetrahedralVolumeTets";
    std::string X = "testTetrahedralVolumeX";

    ComputeUtilities::ensureBuffer<tetrahedron>(TETS, numTets, bm);
    bm->setData(TETS, tetras);
    ComputeUtilities::ensureBuffer<dvec3>(X, position.size(), bm);
    bm->setData(X, position);
    
    double deltatime = 0.1;
    double volumestiffness = 1000.0;

        int numBuilt = hBuilder->VolumeHessians(X, TETS, deltatime, volumestiffness);

    ASSERT_EQ(numBuilt, tetras.size() * 16);

    std::vector<idmat3> actualHessians;
    bm->getData(hBuilder->GetTempH(), actualHessians);

    ASSERT_EQ(actualHessians.size(), tetras.size() * 16);

    std::vector<idmat3> expectedHessians;

    for (int i = 0; i < tetras.size(); ++i)
    {
        const auto& tet = tetras[i];

        dvec3 v0 = position[tet.v0];
        dvec3 v1 = position[tet.v1];
        dvec3 v2 = position[tet.v2];
        dvec3 v3 = position[tet.v3];

        dmat3x4x4 volumeHessian =
            SharedMath::volume_potential_second_derivative(
                v0, v1, v2, v3,
                double(tet.restVolume),
                volumestiffness);

        dmat3 H00expected =
            volumeHessian.m00 * deltatime * deltatime;

        SharedMath::ASSERT_DMAT3(
            H00expected,
            actualHessians[i * 16].m,
            1e-5);
    }

}