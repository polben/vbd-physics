#include "app.h"
#include "compute_utilities.h"
#include "double_math.h"
#include "ipc_solver.h"
#include "line_search.h"
#include "potential_builder.h"
#include "simulation_settings.h"
#include "test_context.h"
#include "gmock/gmock.h"
#include <gtest/gtest.h>
#include <memory>
#include <gmock/gmock.h>
#include <vector>

class MockPotentialBuilder : public PotentialBuilder {
public:
    explicit MockPotentialBuilder(IpcSolver* solver)
        : PotentialBuilder(solver) {}

    MOCK_METHOD(
        double,
        FastGpuPotentials,
        (const std::string& X, const SimulationSettings& stepSettings),
        (override)
    );
};


class LineSearchTest : public ::testing::Test{
public:

    std::unique_ptr<Application> app;
    std::unique_ptr<TestContext> ctx;
    std::unique_ptr<IpcSolver> solver; // todo: important: reverse order of destruction! segfault!

    std::unique_ptr<LineSearch> lineSearch;

protected:
    void SetUp() override{
        app = std::make_unique<Application>();
        ctx = std::make_unique<TestContext>(app.get());
        solver = std::make_unique<IpcSolver>(ctx.get());

        lineSearch = std::make_unique<LineSearch>(solver.get());

    }

    void TearDown() override{
        

    }

};

TEST_F(LineSearchTest, AcceptsImmediately) {
    const auto& bm = solver->BufferManager();

    MockPotentialBuilder mockPotentialBuilder(solver.get());

    SimulationSettings stepSettings;


    {
        ::testing::InSequence seq;

        EXPECT_CALL(mockPotentialBuilder, FastGpuPotentials(::testing::_, ::testing::_))
            .WillOnce(::testing::Return(100.0));  // Initial energy

        EXPECT_CALL(mockPotentialBuilder, FastGpuPotentials(::testing::_, ::testing::_))
            .WillOnce(::testing::Return(90.0));   // Immediate decrese

        

    }

    int numElements = 1000;

    std::string X = "mockedX";
    std::string DX = "mockedDX";
    std::string G = "mockedG";

    std::vector<dvec3> dummyData(numElements);
    for(int i = 0; i < numElements; i++){
        dummyData[i] = dvec3(i);
    }

    ComputeUtilities::ensureBuffer<dvec3>(X, numElements, bm);
    ComputeUtilities::ensureBuffer<dvec3>(DX, numElements, bm);
    ComputeUtilities::ensureBuffer<dvec3>(G, numElements, bm);

    bm->setData(X, dummyData);
    bm->setData(DX, dummyData);
    bm->setData(G, dummyData);

    const auto& lsResult = 
        lineSearch->Search(X, DX, G, 0.5, SimulationSettings(), &mockPotentialBuilder);

    ASSERT_EQ(lsResult.GrabIterations(), 0);
    ASSERT_EQ(lsResult.GrabFinalAlpha(), 1.0);
    ASSERT_EQ(lsResult.GrabAlphaFalloff(), 0.5);
    ASSERT_EQ(lsResult.GrabEfinal(), 90.0);
    ASSERT_EQ(lsResult.GrabEinit(), 100.0);
    ASSERT_TRUE(lsResult.GrabSuccess());
}

TEST_F(LineSearchTest, AcceptsTrialWhenEnergyDecreases) {
    const auto& bm = solver->BufferManager();

    MockPotentialBuilder mockPotentialBuilder(solver.get());

    SimulationSettings stepSettings;


    {
        ::testing::InSequence seq;

        EXPECT_CALL(mockPotentialBuilder, FastGpuPotentials(::testing::_, ::testing::_))
            .WillOnce(::testing::Return(100.0));  // Initial energy

        EXPECT_CALL(mockPotentialBuilder, FastGpuPotentials(::testing::_, ::testing::_))
            .WillOnce(::testing::Return(110.0));   // Increase

        EXPECT_CALL(mockPotentialBuilder, FastGpuPotentials(::testing::_, ::testing::_))
            .WillOnce(::testing::Return(90.0));   // Decrease

    }

    int numElements = 1000;

    std::string X = "mockedX";
    std::string DX = "mockedDX";
    std::string G = "mockedG";

    std::vector<dvec3> dummyData(numElements);
    for(int i = 0; i < numElements; i++){
        dummyData[i] = dvec3(1);
    }
    std::vector<dvec3> gradients(numElements, dvec3(-1));

    ComputeUtilities::ensureBuffer<dvec3>(X, numElements, bm);
    ComputeUtilities::ensureBuffer<dvec3>(DX, numElements, bm);
    ComputeUtilities::ensureBuffer<dvec3>(G, numElements, bm);

    bm->setData(X, dummyData);
    bm->setData(DX, dummyData);
    bm->setData(G, gradients);

    const auto& lsResult = 
        lineSearch->Search(X, DX, G, 0.5, SimulationSettings(), &mockPotentialBuilder);

    ASSERT_EQ(lsResult.GrabIterations(), 1);
    ASSERT_EQ(lsResult.GrabFinalAlpha(), 0.5);
    ASSERT_EQ(lsResult.GrabAlphaFalloff(), 0.5);
    ASSERT_EQ(lsResult.GrabEfinal(), 90.0);
    ASSERT_EQ(lsResult.GrabEinit(), 100.0);
    ASSERT_TRUE(lsResult.GrabSuccess());
}


TEST_F(LineSearchTest, FailsWhenDxVanishes) {
    const auto& bm = solver->BufferManager();

    MockPotentialBuilder mockPotentialBuilder(solver.get());

    double alphaFalloff = 0.5;
    int numElements = 1000;

    std::string X = "mockedX";
    std::string DX = "mockedDX";
    std::string G = "mockedG";

    // Calculate the expected number of backtracking steps.
    double dxl = length(dvec3(1));
    int expectedIterations = 0;

    while (dxl > LineSearch::kMinimumDxLength) {
        dxl *= alphaFalloff;
        expectedIterations++;
    }

    // Initial energy and every trial energy remain equal.
    // No trial will be accepted.
    EXPECT_CALL(mockPotentialBuilder, FastGpuPotentials(::testing::_, ::testing::_))
        .WillOnce(::testing::Return(100.0))
        .WillRepeatedly(::testing::Return(100.0));

    // Initialize buffers.
    std::vector<dvec3> positions(numElements, dvec3(0.0));
    std::vector<dvec3> displacements(numElements, dvec3(1.0));
    std::vector<dvec3> gradients(numElements, dvec3(-1));

    ComputeUtilities::ensureBuffer<dvec3>(X, numElements, bm);
    ComputeUtilities::ensureBuffer<dvec3>(DX, numElements, bm);
    ComputeUtilities::ensureBuffer<dvec3>(G, numElements, bm);

    bm->setData(X, positions);
    bm->setData(DX, displacements);
    bm->setData(G, gradients);

    auto result = lineSearch->Search(
        X,
        DX,
        G,
        alphaFalloff,
        SimulationSettings(),
        &mockPotentialBuilder
    );

    EXPECT_FALSE(result.GrabSuccess());
    EXPECT_GT(result.GrabIterations(), expectedIterations - 1);
    EXPECT_DOUBLE_EQ(result.GrabAlphaFalloff(), alphaFalloff);
    EXPECT_DOUBLE_EQ(result.GrabEinit(), 100.0);
    EXPECT_DOUBLE_EQ(result.GrabEfinal(), 100.0);

    EXPECT_LE(
        result.GrabFinalDisplacement(),
        LineSearch::kMinimumDxLength
    );
}