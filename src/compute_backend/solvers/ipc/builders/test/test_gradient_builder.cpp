#include "app.h"
#include "compute_buffer_manager.h"
#include "compute_utilities.h"
#include "double_math.h"
#include "gradient_builder.h"
#include "ipc_derivatives.h"
#include "ipc_solver.h"
#include "ipc_utils.h"
#include "potential_builder.h"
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

TEST_F(GradientBuilderTest, TestReset)
{
    int numElements = 123;

    ComputeBufferManager* bm = solver->BufferManager();

    std::vector<dvec3> gradients(numElements);
    for(int i = 0; i < numElements; i++){
        gradients[i] = dvec3(i);
    }

    ComputeUtilities::ensureBuffer<dvec3>(gradientBuilder->GetPotentialGradient(), numElements, bm);
    ComputeUtilities::ensureBuffer<dvec3>(gradientBuilder->GetBarrierGradient(), numElements, bm);
    bm->setData(gradientBuilder->GetPotentialGradient(), gradients);
    bm->setData(gradientBuilder->GetBarrierGradient(), gradients);

    std::vector<dvec3> initPotentialGradients;
    bm->getData(solver->GetGradientBuilder()->GetPotentialGradient(), initPotentialGradients);
    std::vector<dvec3> initBarrierGradients;
    bm->getData(solver->GetGradientBuilder()->GetPotentialGradient(), initBarrierGradients);
    
    for(int i = 0; i <numElements; i++){
        SharedMath::ASSERT_DVEC3(initPotentialGradients[i], dvec3(i));
        SharedMath::ASSERT_DVEC3(initBarrierGradients[i], dvec3(i));
    }
    
    gradientBuilder->ResetGradient(numElements);

    std::vector<dvec3> actualPotentialGradient;
    bm->getData(solver->GetGradientBuilder()->GetPotentialGradient(), actualPotentialGradient);
    std::vector<dvec3> actualBarrierGradient;
    bm->getData(solver->GetGradientBuilder()->GetPotentialGradient(), actualBarrierGradient);

    for(int i = 0; i <numElements; i++){
        SharedMath::ASSERT_DVEC3(actualPotentialGradient[i], dvec3(0));
        SharedMath::ASSERT_DVEC3(actualBarrierGradient[i], dvec3(0));
    }
    
}


TEST_F(GradientBuilderTest, TestGravityGradient)
{
    int numElements = 123;

    ComputeBufferManager* bm = solver->BufferManager();

    std::vector<dvec3> position(numElements);
    std::vector<double> mass(numElements);
    for(int i = 0; i < numElements; i++){
        position[i] = dvec3(i);
        mass[i] = (double)i;
    }

    gradientBuilder->ResetGradient(numElements);

    ComputeUtilities::ensureBuffer<dvec3>(solver->GetIpcUtils()->GetX(), numElements, bm);
    ComputeUtilities::ensureBuffer<double>(solver->GetIpcUtils()->GetM(), numElements, bm);
    bm->setData(solver->GetIpcUtils()->GetX(), position);
    bm->setData(solver->GetIpcUtils()->GetM(), mass);

    double dt = 0.1;
    gradientBuilder->GravityGradient(dt, dvec3::gravity);

    std::vector<dvec3> actualGradient;
    bm->getData(solver->GetGradientBuilder()->GetPotentialGradient(), actualGradient);

    // todo: add some literal-expected value tests
    for(int i = 0; i < numElements; i++){
        dvec3 expectedGradient = SharedMath::gravity_derivative(position[i], dvec3::gravity, mass[i])
            * dt * dt;
        SharedMath::ASSERT_DVEC3(expectedGradient, actualGradient[i]);
    }
    
}

TEST_F(GradientBuilderTest, TestInertaGradient)
{
    int numElements = 123;

    ComputeBufferManager* bm = solver->BufferManager();

    std::vector<dvec3> position(numElements);
    std::vector<double> mass(numElements);
    std::vector<dvec3> velocities(numElements);
    for(int i = 0; i < numElements; i++){
        position[i] = dvec3(i);
        mass[i] = (double)i;
        velocities[i] = dvec3(i);
    }

    gradientBuilder->ResetGradient(numElements);

    ComputeUtilities::ensureBuffer<dvec3>(solver->GetIpcUtils()->GetX(), numElements, bm);
    ComputeUtilities::ensureBuffer<double>(solver->GetIpcUtils()->GetM(), numElements, bm);
    ComputeUtilities::ensureBuffer<dvec3>(solver->POSITION, numElements, bm);
    ComputeUtilities::ensureBuffer<dvec3>(solver->VELOCITY, numElements, bm);
    bm->setData(solver->GetIpcUtils()->GetX(), position);
    bm->setData(solver->GetIpcUtils()->GetM(), mass);
    bm->setData(solver->POSITION, position);
    bm->setData(solver->VELOCITY, velocities);

    double dt = 0.1;
    gradientBuilder->InertalGradient(dt);

    std::vector<dvec3> actualGradient;
    bm->getData(solver->GetGradientBuilder()->GetPotentialGradient(), actualGradient);

    for(int i = 0; i < numElements; i++){
        dvec3 expectedGradient = SharedMath::inerta_derivative(position[i], position[i], velocities[i], dt, mass[i]);

        SharedMath::ASSERT_DVEC3(expectedGradient, actualGradient[i]);
    }
    
}

TEST_F(GradientBuilderTest, TestGroundFieldGradient)
{
    int numElements = 123;

    ComputeBufferManager* bm = solver->BufferManager();

    std::vector<dvec3> position(numElements);
    for(int i = 0; i < numElements; i++){
        position[i] = dvec3(i - numElements / 2.0);
    }

    gradientBuilder->ResetGradient(numElements);

    ComputeUtilities::ensureBuffer<dvec3>(solver->GetIpcUtils()->GetX(), numElements, bm);
    ComputeUtilities::ensureBuffer<dvec3>(solver->POSITION, numElements, bm);
    bm->setData(solver->GetIpcUtils()->GetX(), position);
    bm->setData(solver->POSITION, position);

    double dt = 0.1;
    double groundHeight = 0.0;
    double groundStiffness = 10.0;
    gradientBuilder->GroundFieldGradient(dt, groundHeight, groundStiffness);

    std::vector<dvec3> actualGradient;
    bm->getData(solver->GetGradientBuilder()->GetPotentialGradient(), actualGradient);

    for(int i = 0; i < numElements; i++){
        dvec3 expectedGradient = SharedMath::ground_field_derivative(position[i], groundHeight, groundStiffness)
            * dt * dt;

        SharedMath::ASSERT_DVEC3(expectedGradient, actualGradient[i]);
    }
    
}

TEST_F(GradientBuilderTest, TestSpringGradient)
{
    int repeats = 2;

    for(int r = repeats; r > 0; r--){
        int numElements = 100 * r;
        
        ComputeBufferManager* bm = solver->BufferManager();

        std::vector<dvec3> position(numElements);
        for(int i = 0; i < numElements; i++){
            position[i] = dvec3(i - numElements / 2.0);
        }

        std::vector<spring> springs;
        for(int i = 0; i < numElements; i++){
            for(int j = 0; j < numElements; j++){
                if(i == j){
                    continue;
                }

                dvec3 p0 = position[i];
                dvec3 p1 = position[j];
                double dist = length(p0 - p1);
                spring s;
                s.a = i;
                s.b = j;
                s.dist = dist / 2;
                springs.push_back(s);
            }
        }

        gradientBuilder->ResetGradient(numElements);

        ComputeUtilities::ensureBuffer<dvec3>(solver->GetIpcUtils()->GetX(), numElements, bm);
        ComputeUtilities::ensureBuffer<dvec3>(solver->POSITION, numElements, bm);
        ComputeUtilities::ensureBuffer<spring>(solver->DISTANCE, springs.size(), bm);
        bm->setData(solver->GetIpcUtils()->GetX(), position);
        bm->setData(solver->POSITION, position);
        bm->setData(solver->DISTANCE, springs);

        double dt = 0.1;
        double springStiffness = 10.0;
        
        gradientBuilder->SpringGradient(dt, springStiffness);

        std::vector<dvec3> actualGradient;
        bm->getData(solver->GetGradientBuilder()->GetPotentialGradient(), actualGradient);

        std::vector<dvec3> expectedGradients(numElements);
        for(const auto& spr : springs){
            dvec3 s0 = position[spr.a];
            dvec3 s1 = position[spr.b];
            double restLen = spr.dist;

            dvec3x2 springGradient = SharedMath::spring_derivative(s0, s1, restLen, springStiffness);

            expectedGradients[spr.a] += springGradient.e0 * dt * dt;
            expectedGradients[spr.b] += springGradient.e1 * dt * dt;
        }

        for(int i = 0; i < numElements; i++){
            SharedMath::ASSERT_DVEC3(expectedGradients[i], actualGradient[i]);
        }
    }

}

TEST_F(GradientBuilderTest, TestIpcGradient)
{
    int numElements = 123;

    ComputeBufferManager* bm = solver->BufferManager();

    std::vector<dvec3> gradients(numElements);
    for(int i = 0; i < numElements; i++){
        gradients[i] = dvec3(i);
    }

    gradientBuilder->ResetGradient(numElements);
    
    bm->setData(gradientBuilder->GetPotentialGradient(), gradients);
    bm->setData(gradientBuilder->GetBarrierGradient(), gradients);

    gradientBuilder->CombineGradients(numElements / 2);

    std::vector<dvec3> combinedGradients;
    bm->getData(gradientBuilder->GetIpcGradient(), combinedGradients);

    ASSERT_EQ(combinedGradients.size(), numElements / 2);

    for(int i = 0; i < numElements / 2; i++){
        SharedMath::ASSERT_DVEC3(combinedGradients[i], dvec3(i) * 2);
    }

    gradientBuilder->CombineGradients(numElements);
    bm->getData(gradientBuilder->GetIpcGradient(), combinedGradients);


    ASSERT_EQ(combinedGradients.size(), numElements);

    for(int i = 0; i < numElements; i++){
        SharedMath::ASSERT_DVEC3(combinedGradients[i], dvec3(i) * 2);
    }
   
}

TEST_F(GradientBuilderTest, MatchCpuGpuGradient)
{
    constexpr double kAccuracy = 1e-8;

    auto data = SharedMath::CreateUniformGrid(3, 1.0);

    const auto& bm = solver->BufferManager();

    SharedMath::SetSystemData(solver.get(), data);

    std::vector<dvec3> cpuGradients;
    std::vector<dvec3> gpuGradients;

    // all terms
    SimulationSettings settings;

    gradientBuilder->CpuGradients(settings);
    bm->getData(gradientBuilder->GetIpcGradient(), cpuGradients);
    gradientBuilder->GpuGradients(settings);
    bm->getData(gradientBuilder->GetIpcGradient(), gpuGradients);

    for(int i = 0; i < gpuGradients.size(); i++){
        dvec3 Gcpu = cpuGradients[i];
        dvec3 Ggpu = gpuGradients[i];

        SharedMath::ASSERT_DVEC3(Gcpu, Ggpu, kAccuracy);
    }


    settings.doVolume = false;

    gradientBuilder->CpuGradients(settings);
    bm->getData(gradientBuilder->GetIpcGradient(), cpuGradients);
    gradientBuilder->GpuGradients(settings);
    bm->getData(gradientBuilder->GetIpcGradient(), gpuGradients);

    for(int i = 0; i < gpuGradients.size(); i++){
        dvec3 Gcpu = cpuGradients[i];
        dvec3 Ggpu = gpuGradients[i];

        SharedMath::ASSERT_DVEC3(Gcpu, Ggpu, kAccuracy);
    }


    settings.doVolume = true;
    settings.doSprings = false;

    gradientBuilder->CpuGradients(settings);
    bm->getData(gradientBuilder->GetIpcGradient(), cpuGradients);
    gradientBuilder->GpuGradients(settings);
    bm->getData(gradientBuilder->GetIpcGradient(), gpuGradients);

    for(int i = 0; i < gpuGradients.size(); i++){
        dvec3 Gcpu = cpuGradients[i];
        dvec3 Ggpu = gpuGradients[i];

        SharedMath::ASSERT_DVEC3(Gcpu, Ggpu, kAccuracy);
    }

    settings.doSprings = true;
    settings.doGroundField = false;

    gradientBuilder->CpuGradients(settings);
    bm->getData(gradientBuilder->GetIpcGradient(), cpuGradients);
    gradientBuilder->GpuGradients(settings);
    bm->getData(gradientBuilder->GetIpcGradient(), gpuGradients);

    for(int i = 0; i < gpuGradients.size(); i++){
        dvec3 Gcpu = cpuGradients[i];
        dvec3 Ggpu = gpuGradients[i];

        SharedMath::ASSERT_DVEC3(Gcpu, Ggpu, kAccuracy);
    }

    settings.doGroundField = true;
    settings.doGravity = false;

    gradientBuilder->CpuGradients(settings);
    bm->getData(gradientBuilder->GetIpcGradient(), cpuGradients);
    gradientBuilder->GpuGradients(settings);
    bm->getData(gradientBuilder->GetIpcGradient(), gpuGradients);

    for(int i = 0; i < gpuGradients.size(); i++){
        dvec3 Gcpu = cpuGradients[i];
        dvec3 Ggpu = gpuGradients[i];

        SharedMath::ASSERT_DVEC3(Gcpu, Ggpu, kAccuracy);
    }

    settings.doGravity = true;
    settings.doInerta = false;

    gradientBuilder->CpuGradients(settings);
    bm->getData(gradientBuilder->GetIpcGradient(), cpuGradients);
    gradientBuilder->GpuGradients(settings);
    bm->getData(gradientBuilder->GetIpcGradient(), gpuGradients);

    for(int i = 0; i < gpuGradients.size(); i++){
        dvec3 Gcpu = cpuGradients[i];
        dvec3 Ggpu = gpuGradients[i];

        SharedMath::ASSERT_DVEC3(Gcpu, Ggpu, kAccuracy);
    }

    settings.doInerta = true;

    gradientBuilder->CpuGradients(settings);
    bm->getData(gradientBuilder->GetIpcGradient(), cpuGradients);
    gradientBuilder->GpuGradients(settings);
    bm->getData(gradientBuilder->GetIpcGradient(), gpuGradients);

    for(int i = 0; i < gpuGradients.size(); i++){
        dvec3 Gcpu = cpuGradients[i];
        dvec3 Ggpu = gpuGradients[i];

        SharedMath::ASSERT_DVEC3(Gcpu, Ggpu, kAccuracy);
    }
}



