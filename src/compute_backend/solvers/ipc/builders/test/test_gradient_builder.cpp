#include "app.h"
#include "compute_buffer_manager.h"
#include "double_math.h"
#include "gradient_builder.h"
#include "ipc_solver.h"
#include "ipc_utils.h"
#include "shared_test.h"
#include "test_context.h"
#include <gtest/gtest.h>
#include <memory>
#include <vector>


class GradientBuilderTest : public ::testing::Test{
public:

    std::unique_ptr<Application> app;
    std::unique_ptr<TestContext> ctx;
    std::unique_ptr<IpcSolver> solver; // todo: important: reverse order of destruction! segfault!

    GradientBuilder* gradientBuilder;

protected:
    void SetUp() override{
        app = std::make_unique<Application>();
        ctx = std::make_unique<TestContext>(app.get());
        solver = std::make_unique<IpcSolver>(ctx.get());

        gradientBuilder = solver->GetGradientBuilder();

    }

    void TearDown() override{
        

    }

    

};

TEST_F(GradientBuilderTest, MatchCpuGpuGradient)
{
    // todo: note: important: this seems much less accurate then cpu gradients, and the potentials
    constexpr double kAccuracy = 1e-4;

    auto data = SharedMath::CreateUniformGrid(3, 5.0);

    const auto& bm = solver->BufferManager();

    SharedMath::SetSystemData(solver.get(), data);

    std::vector<dvec3> cpuGradients;
    std::vector<dvec3> gpuGradients;

    // all terms
    SimulationSettings settings;

    gradientBuilder->CpuGradients(settings);
    bm->getData(gradientBuilder->GrabGradient(), cpuGradients);
    gradientBuilder->GpuGradients(settings);
    bm->getData(gradientBuilder->GrabGradient(), gpuGradients);

    for(int i = 0; i < gpuGradients.size(); i++){
        dvec3 Gcpu = cpuGradients[i];
        dvec3 Ggpu = gpuGradients[i];

        SharedMath::ASSERT_DVEC3(Gcpu, Ggpu, kAccuracy);
    }


    settings.doVolume = false;

    gradientBuilder->CpuGradients(settings);
    bm->getData(gradientBuilder->GrabGradient(), cpuGradients);
    gradientBuilder->GpuGradients(settings);
    bm->getData(gradientBuilder->GrabGradient(), gpuGradients);

    for(int i = 0; i < gpuGradients.size(); i++){
        dvec3 Gcpu = cpuGradients[i];
        dvec3 Ggpu = gpuGradients[i];

        SharedMath::ASSERT_DVEC3(Gcpu, Ggpu, kAccuracy);
    }


    settings.doVolume = true;
    settings.doSprings = false;

    gradientBuilder->CpuGradients(settings);
    bm->getData(gradientBuilder->GrabGradient(), cpuGradients);
    gradientBuilder->GpuGradients(settings);
    bm->getData(gradientBuilder->GrabGradient(), gpuGradients);

    for(int i = 0; i < gpuGradients.size(); i++){
        dvec3 Gcpu = cpuGradients[i];
        dvec3 Ggpu = gpuGradients[i];

        SharedMath::ASSERT_DVEC3(Gcpu, Ggpu, kAccuracy);
    }

    settings.doSprings = true;
    settings.doGroundField = false;

    gradientBuilder->CpuGradients(settings);
    bm->getData(gradientBuilder->GrabGradient(), cpuGradients);
    gradientBuilder->GpuGradients(settings);
    bm->getData(gradientBuilder->GrabGradient(), gpuGradients);

    for(int i = 0; i < gpuGradients.size(); i++){
        dvec3 Gcpu = cpuGradients[i];
        dvec3 Ggpu = gpuGradients[i];

        SharedMath::ASSERT_DVEC3(Gcpu, Ggpu, kAccuracy);
    }

    settings.doGroundField = true;
    settings.doGravity = false;

    gradientBuilder->CpuGradients(settings);
    bm->getData(gradientBuilder->GrabGradient(), cpuGradients);
    gradientBuilder->GpuGradients(settings);
    bm->getData(gradientBuilder->GrabGradient(), gpuGradients);

    for(int i = 0; i < gpuGradients.size(); i++){
        dvec3 Gcpu = cpuGradients[i];
        dvec3 Ggpu = gpuGradients[i];

        SharedMath::ASSERT_DVEC3(Gcpu, Ggpu, kAccuracy);
    }

    settings.doGravity = true;
    settings.doInerta = false;

    gradientBuilder->CpuGradients(settings);
    bm->getData(gradientBuilder->GrabGradient(), cpuGradients);
    gradientBuilder->GpuGradients(settings);
    bm->getData(gradientBuilder->GrabGradient(), gpuGradients);

    for(int i = 0; i < gpuGradients.size(); i++){
        dvec3 Gcpu = cpuGradients[i];
        dvec3 Ggpu = gpuGradients[i];

        SharedMath::ASSERT_DVEC3(Gcpu, Ggpu, kAccuracy);
    }

    settings.doInerta = true;

    gradientBuilder->CpuGradients(settings);
    bm->getData(gradientBuilder->GrabGradient(), cpuGradients);
    gradientBuilder->GpuGradients(settings);
    bm->getData(gradientBuilder->GrabGradient(), gpuGradients);

    for(int i = 0; i < gpuGradients.size(); i++){
        dvec3 Gcpu = cpuGradients[i];
        dvec3 Ggpu = gpuGradients[i];

        SharedMath::ASSERT_DVEC3(Gcpu, Ggpu, kAccuracy);
    }
}



