#include "app.h"
#include "compute_buffer_manager.h"
#include "compute_utilities.h"
#include "double_math.h"
#include "hessian_module.h"
#include "ipc_solver.h"
#include "shared_test.h"
#include "test_context.h"
#include <gtest/gtest.h>
#include <vector>


class TestHessianModule : public ::testing::Test{
public:

    std::unique_ptr<Application> app;
    std::unique_ptr<TestContext> ctx;
    std::unique_ptr<IpcSolver> solver; // todo: important: reverse order of destruction! segfault!

    HessianModule* hmodule;

protected:
    void SetUp() override{
        app = std::make_unique<Application>();
        ctx = std::make_unique<TestContext>(app.get());
        solver = std::make_unique<IpcSolver>(ctx.get());

        hmodule = solver->GrabHessianModule();

    }

    void TearDown() override{
        

    }

};

TEST_F(TestHessianModule, MatchInvDiagonal){

    const auto bm = solver->BufferManager();

    int numNodes = 500;

    std::vector<idmat3> compactHessians(numNodes);

    for(int i = 0; i < numNodes; i++){
        dmat3 m = dmat3::identity * (i + 1);
        idmat3 Hentry;
        Hentry.m = m;
        Hentry.r = i;
        Hentry.c = i;

        compactHessians[i] = Hentry;
    }

    std::string kCOMPACT_HESSIANS = "testHessianModuleCompactHessians";
    
    ComputeUtilities::ensureBuffer<idmat3>(kCOMPACT_HESSIANS, numNodes, bm);
    bm->setData(kCOMPACT_HESSIANS, compactHessians);

    hmodule->CpuInverseDiagonal(numNodes, kCOMPACT_HESSIANS);
    std::vector<dmat3> cpuInvDiag;
    bm->getData(hmodule->GrabInverseDiagonal(), cpuInvDiag);

    hmodule->GpuInverseDiagonal(numNodes, kCOMPACT_HESSIANS);
    std::vector<dmat3> gpuInverseDiagonal;
    bm->getData(hmodule->GrabInverseDiagonal(), gpuInverseDiagonal);

    ASSERT_EQ(cpuInvDiag.size(), gpuInverseDiagonal.size());

    for(int i = 0; i < cpuInvDiag.size(); i++){
        SharedMath::ASSERT_DMAT3(cpuInvDiag[i], gpuInverseDiagonal[i]);
    }


}


TEST_F(TestHessianModule, MatchCpuHessian)
{
    // todo: note: important: this seems much less accurate then cpu gradients, and the potentials
    constexpr double kAccuracy = 1e-5;

    auto data = SharedMath::CreateUniformGrid(2, 5.0);

    const auto& bm = solver->BufferManager();

    SharedMath::SetSystemData(solver.get(), data);

    std::vector<idmat3> cpuHessians;
    std::vector<idmat3> gpuHessians;

    // all terms
    SimulationSettings settings;

    hmodule->CpuHessians(settings);
    bm->getData(hmodule->GrabTmpHessian(), cpuHessians);
    hmodule->GpuHessians(settings);
    bm->getData(hmodule->GrabTmpHessian(), gpuHessians);

    for(int i = 0; i < cpuHessians.size(); i++){
        idmat3 Hcpu = cpuHessians[i];
        idmat3 Hgpu = gpuHessians[i];

        // todo: note: important: if the shader does not even build this passes
        // SharedMath::ASSERT_DMAT3(Hcpu.m, dmat3::zero, kAccuracy);

        SharedMath::ASSERT_DMAT3(Hcpu.m, Hgpu.m, kAccuracy);
        ASSERT_EQ(Hcpu.r, Hgpu.r);
        ASSERT_EQ(Hcpu.c, Hgpu.c);
    }


    settings.doVolume = false;

    hmodule->CpuHessians(settings);
    bm->getData(hmodule->GrabTmpHessian(), cpuHessians);
    hmodule->GpuHessians(settings);
    bm->getData(hmodule->GrabTmpHessian(), gpuHessians);

    for(int i = 0; i < cpuHessians.size(); i++){
        idmat3 Hcpu = cpuHessians[i];
        idmat3 Hgpu = gpuHessians[i];

        SharedMath::ASSERT_DMAT3(Hcpu.m, Hgpu.m, kAccuracy);
        ASSERT_EQ(Hcpu.r, Hgpu.r);
        ASSERT_EQ(Hcpu.c, Hgpu.c);
    }



    settings.doVolume = true;
    settings.doSprings = false;

    hmodule->CpuHessians(settings);
    bm->getData(hmodule->GrabTmpHessian(), cpuHessians);
    hmodule->GpuHessians(settings);
    bm->getData(hmodule->GrabTmpHessian(), gpuHessians);

    for(int i = 0; i < cpuHessians.size(); i++){
        idmat3 Hcpu = cpuHessians[i];
        idmat3 Hgpu = gpuHessians[i];

        SharedMath::ASSERT_DMAT3(Hcpu.m, Hgpu.m, kAccuracy);
        ASSERT_EQ(Hcpu.r, Hgpu.r);
        ASSERT_EQ(Hcpu.c, Hgpu.c);
    }


    settings.doSprings = true;
    settings.doGroundField = false;

    hmodule->CpuHessians(settings);
    bm->getData(hmodule->GrabTmpHessian(), cpuHessians);
    hmodule->GpuHessians(settings);
    bm->getData(hmodule->GrabTmpHessian(), gpuHessians);

    for(int i = 0; i < cpuHessians.size(); i++){
        idmat3 Hcpu = cpuHessians[i];
        idmat3 Hgpu = gpuHessians[i];

        SharedMath::ASSERT_DMAT3(Hcpu.m, Hgpu.m, kAccuracy);
        ASSERT_EQ(Hcpu.r, Hgpu.r);
        ASSERT_EQ(Hcpu.c, Hgpu.c);
    }


    settings.doGroundField = true;
    settings.doGravity = false;

    hmodule->CpuHessians(settings);
    bm->getData(hmodule->GrabTmpHessian(), cpuHessians);
    hmodule->GpuHessians(settings);
    bm->getData(hmodule->GrabTmpHessian(), gpuHessians);

    for(int i = 0; i < cpuHessians.size(); i++){
        idmat3 Hcpu = cpuHessians[i];
        idmat3 Hgpu = gpuHessians[i];

        SharedMath::ASSERT_DMAT3(Hcpu.m, Hgpu.m, kAccuracy);
        ASSERT_EQ(Hcpu.r, Hgpu.r);
        ASSERT_EQ(Hcpu.c, Hgpu.c);
    }


    settings.doGravity = true;
    settings.doInerta = false;

    hmodule->CpuHessians(settings);
    bm->getData(hmodule->GrabTmpHessian(), cpuHessians);
    hmodule->GpuHessians(settings);
    bm->getData(hmodule->GrabTmpHessian(), gpuHessians);

    for(int i = 0; i < cpuHessians.size(); i++){
        idmat3 Hcpu = cpuHessians[i];
        idmat3 Hgpu = gpuHessians[i];

        SharedMath::ASSERT_DMAT3(Hcpu.m, Hgpu.m, kAccuracy);
        ASSERT_EQ(Hcpu.r, Hgpu.r);
        ASSERT_EQ(Hcpu.c, Hgpu.c);
    }


    settings.doInerta = true;

    hmodule->CpuHessians(settings);
    bm->getData(hmodule->GrabTmpHessian(), cpuHessians);
    hmodule->GpuHessians(settings);
    bm->getData(hmodule->GrabTmpHessian(), gpuHessians);

    for(int i = 0; i < cpuHessians.size(); i++){
        idmat3 Hcpu = cpuHessians[i];
        idmat3 Hgpu = gpuHessians[i];

        SharedMath::ASSERT_DMAT3(Hcpu.m, Hgpu.m, kAccuracy);
        ASSERT_EQ(Hcpu.r, Hgpu.r);
        ASSERT_EQ(Hcpu.c, Hgpu.c);
    }

}




