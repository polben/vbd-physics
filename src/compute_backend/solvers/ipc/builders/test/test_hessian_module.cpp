#include "app.h"
#include "compute_buffer_manager.h"
#include "compute_utilities.h"
#include "double_math.h"
#include "hessian_module.h"
#include "ipc_solver.h"
#include "logging.h"
#include "shared_test.h"
#include "test_context.h"
#include <gtest/gtest.h>
#include <unordered_set>
#include <vector>


class TestHessianModule : public ::testing::Test{
public:

    std::unique_ptr<Application> app;
    std::unique_ptr<TestContext> ctx;
    std::unique_ptr<IpcSolver> solver; // todo: important: reverse order of destruction! segfault!

    HessianModule* hmodule;

    bool MatricesEqual(const std::vector<idmat3>& m1, const std::vector<idmat3>& m2, std::string msg = "unknown callee", bool flagDupes = true)
    {
        LOG_INFO() << "M1 size=" << m1.size();
        LOG_INFO() << "M2 size=" << m2.size();

        if (m1.size() != m2.size()) {
            LOG_ERROR() << "m1 and m2 differ in size " << msg;
            return false;
        }

        std::unordered_set<unsigned int> m1Hashes;
        for(const auto& ent1 : m1){
            unsigned int hash = idmat3::hash(ent1.r, ent1.c);

            if (!m1Hashes.insert(hash).second && flagDupes) {
                LOG_ERROR() << "Duplicate entry in m1 " << msg;
                return false;
            }

        }

        std::unordered_set<unsigned int> m2Hashes;
        for(const auto& ent2 : m2){
            unsigned int hash = idmat3::hash(ent2.r, ent2.c);

            if (!m2Hashes.insert(hash).second && flagDupes) {
                LOG_ERROR() << "Duplicate entry in m2 " << msg;
                return false;
            }

        }

        int notFound = 0;

        for(const auto& ent1 : m1){
            bool found = false;

            for(const auto& ent2 : m2){
                if(ent1.r == ent2.r && ent1.c == ent2.c && ent1.m == ent2.m){
                    found = true;
                    break;
                }
            }

            if(!found){
                notFound++;
            }

        }

        if(notFound > 0){
            LOG_ERROR() << notFound << " entries from m1 not found in m2 " << msg;
            return false;
        }

        notFound = 0;

        for(const auto& ent1 : m2){
            bool found = false;

            for(const auto& ent2 : m1){
                if(ent1.r == ent2.r && ent1.c == ent2.c && ent1.m == ent2.m){
                    found = true;
                    break;
                }
            }

            if(!found){
                notFound++;
            }

        }

        if(notFound > 0){
            LOG_ERROR() << notFound << " entries from m2 not found in m1 " << msg;
            return false;
        }

        return true;
    }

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

TEST_F(TestHessianModule, MatchCpuCompaction){
  
    const auto& bm = solver->BufferManager();

    int numLoops = 100;
    std::vector<idmat3> cpuHessians;
    for(int i = 0; i < numLoops; i++){
        idmat3 ent;
        ent.r = i + 1;
        ent.c = i * 5;
        ent.m = dmat3::identity;

        cpuHessians.push_back(ent);
        cpuHessians.push_back(ent);
    }

    // cpu compaction
    std::vector<idmat3> cpuCompact = hmodule->ContractHessiansCpu(cpuHessians);
    // check expected cpu result
    for(int i = 0; i < numLoops; i++){
        const auto& comapctHess = cpuCompact[i];
        ASSERT_EQ(comapctHess.r, i + 1);
        ASSERT_EQ(comapctHess.c, i * 5);
        SharedMath::ASSERT_DMAT3(comapctHess.m, dmat3::identity * 2);
    }

    
    // gpu compaction
    std::vector<idmat3> gpuCompact;
    const std::string kCOMPACT_HESSIAN_TEST = "testCompactHessian";
    const std::string kEXPANDED_HESSIAN_TEST = "testExpandedHessian";
    ComputeUtilities::ensureBuffer<idmat3>(kEXPANDED_HESSIAN_TEST, cpuHessians.size(), bm);
    bm->setData(kEXPANDED_HESSIAN_TEST, cpuHessians);

    for(int r = 0; r < 5; r++){
        hmodule->ContractHessians(kEXPANDED_HESSIAN_TEST, kCOMPACT_HESSIAN_TEST);
        bm->getData(kCOMPACT_HESSIAN_TEST, gpuCompact);

        ASSERT_TRUE(MatricesEqual(cpuCompact, gpuCompact, "MMathCpuCompaction"));
        
        for(int i = 0; i < numLoops; i++){
            const auto& comapctHess = gpuCompact[i];
            ASSERT_EQ(comapctHess.r, i + 1);
            ASSERT_EQ(comapctHess.c, i * 5);
            SharedMath::ASSERT_DMAT3(comapctHess.m, dmat3::identity * 2);
        }
    }
    

}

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

    std::vector<idmat3> cpuInvDiag = hmodule->CpuInverseDiagonal(compactHessians);

    const std::string kGPU_INV_DIAG = "gpuInvDiagTestTempMatchCpu";

    hmodule->GpuInverseDiagonal(numNodes, kCOMPACT_HESSIANS, kGPU_INV_DIAG);
    std::vector<idmat3> gpuInverseDiagonal;
    bm->getData(kGPU_INV_DIAG, gpuInverseDiagonal);

    ASSERT_EQ(cpuInvDiag.size(), gpuInverseDiagonal.size());

    ASSERT_TRUE(MatricesEqual(cpuInvDiag, gpuInverseDiagonal, "MatchInvDiagonal"));

}

TEST_F(TestHessianModule, MatchLu){

    const auto bm = solver->BufferManager();

    int numNodes = 500;

    std::vector<idmat3> compactHessians;

    for(int i = 0; i < numNodes; i++){
        dmat3 m = dmat3::identity * (i + 1);
        idmat3 Hdiag;
        Hdiag.m = m;
        Hdiag.r = i;
        Hdiag.c = i;

        compactHessians.push_back(Hdiag);

        if(i > 0 && i < numNodes - 1){
            Hdiag.r = i;
            Hdiag.c = i + 1;
            Hdiag.m = m * 2;

            compactHessians.push_back(Hdiag);

            Hdiag.r = i;
            Hdiag.c = i - 1;
            Hdiag.m = m * 3;

            compactHessians.push_back(Hdiag);
        }
    }

    std::string kCOMPACT_HESSIANS = "testHessianModuleCompactHessians";
    
    ComputeUtilities::ensureBuffer<idmat3>(kCOMPACT_HESSIANS, numNodes, bm);
    bm->setData(kCOMPACT_HESSIANS, compactHessians);

    std::vector<idmat3> cpuLu = hmodule->CpuLUFactorize(compactHessians);

    const std::string kGPU_LU = "gpuLuTestTempMatchCpu";

    hmodule->GpuLUFactorize(kCOMPACT_HESSIANS, kGPU_LU);
    std::vector<idmat3> gpuLu;
    bm->getData(kGPU_LU, gpuLu);

    ASSERT_EQ(gpuLu.size(), cpuLu.size());

    ASSERT_TRUE(MatricesEqual(cpuLu, gpuLu, "MatchLu"));

}


TEST_F(TestHessianModule, MatchExpandedHessians){
    constexpr double kAccuracy = 1e-5;

    auto data = SharedMath::CreateUniformGrid(3, 5.0);

    const auto& bm = solver->BufferManager();

    SharedMath::SetSystemData(solver.get(), data);

    SimulationSettings settings;

    const std::string kGPU_EXPANDED_HESSIANS = "matchExpandedExpandedHessians";
    std::vector<idmat3> cpuExpandedHessians;
    std::vector<idmat3> gpuExpandedHessians;

    {
        settings.doGravity = true;
        settings.doInerta = true;
        settings.doGroundField = true;
        settings.doSprings = true;
        settings.doVolume = true;

        cpuExpandedHessians = hmodule->CpuHessians(settings);
        hmodule->GpuHessians(settings, kGPU_EXPANDED_HESSIANS);
        bm->getData(kGPU_EXPANDED_HESSIANS, gpuExpandedHessians);

        ASSERT_TRUE(MatricesEqual(cpuExpandedHessians, gpuExpandedHessians, "Expanded hessians dont match", false));

        for(int i = 0; i < cpuExpandedHessians.size(); i++){
            const auto& cpuHess = cpuExpandedHessians[i];
            const auto& gpuHess = gpuExpandedHessians[i];

            ASSERT_EQ(cpuHess.r, gpuHess.r);
            ASSERT_EQ(cpuHess.c, gpuHess.c);

            SharedMath::ASSERT_DMAT3(cpuHess.m, gpuHess.m, 1e-5);
        }
    }

    {
        settings.doGravity = false;
        settings.doInerta = true;
        settings.doGroundField = true;
        settings.doSprings = true;
        settings.doVolume = true;

        cpuExpandedHessians = hmodule->CpuHessians(settings);
        hmodule->GpuHessians(settings, kGPU_EXPANDED_HESSIANS);
        bm->getData(kGPU_EXPANDED_HESSIANS, gpuExpandedHessians);

        ASSERT_TRUE(MatricesEqual(cpuExpandedHessians, gpuExpandedHessians, "Expanded hessians dont match", false));

        for(int i = 0; i < cpuExpandedHessians.size(); i++){
            const auto& cpuHess = cpuExpandedHessians[i];
            const auto& gpuHess = gpuExpandedHessians[i];

            ASSERT_EQ(cpuHess.r, gpuHess.r);
            ASSERT_EQ(cpuHess.c, gpuHess.c);

            SharedMath::ASSERT_DMAT3(cpuHess.m, gpuHess.m, 1e-5);
        }
    }

    {
        settings.doGravity = true;
        settings.doInerta = false;
        settings.doGroundField = true;
        settings.doSprings = true;
        settings.doVolume = true;

        cpuExpandedHessians = hmodule->CpuHessians(settings);
        hmodule->GpuHessians(settings, kGPU_EXPANDED_HESSIANS);
        bm->getData(kGPU_EXPANDED_HESSIANS, gpuExpandedHessians);

        ASSERT_TRUE(MatricesEqual(cpuExpandedHessians, gpuExpandedHessians, "Expanded hessians dont match", false));

        for(int i = 0; i < cpuExpandedHessians.size(); i++){
            const auto& cpuHess = cpuExpandedHessians[i];
            const auto& gpuHess = gpuExpandedHessians[i];

            ASSERT_EQ(cpuHess.r, gpuHess.r);
            ASSERT_EQ(cpuHess.c, gpuHess.c);

            SharedMath::ASSERT_DMAT3(cpuHess.m, gpuHess.m, 1e-5);
        }
    }

    {
        settings.doGravity = true;
        settings.doInerta = true;
        settings.doGroundField = false;
        settings.doSprings = true;
        settings.doVolume = true;

        cpuExpandedHessians = hmodule->CpuHessians(settings);
        hmodule->GpuHessians(settings, kGPU_EXPANDED_HESSIANS);
        bm->getData(kGPU_EXPANDED_HESSIANS, gpuExpandedHessians);

        ASSERT_TRUE(MatricesEqual(cpuExpandedHessians, gpuExpandedHessians, "Expanded hessians dont match", false));

        for(int i = 0; i < cpuExpandedHessians.size(); i++){
            const auto& cpuHess = cpuExpandedHessians[i];
            const auto& gpuHess = gpuExpandedHessians[i];

            ASSERT_EQ(cpuHess.r, gpuHess.r);
            ASSERT_EQ(cpuHess.c, gpuHess.c);

            SharedMath::ASSERT_DMAT3(cpuHess.m, gpuHess.m, 1e-5);
        }
    }

    {
        settings.doGravity = true;
        settings.doInerta = true;
        settings.doGroundField = true;
        settings.doSprings = false;
        settings.doVolume = true;

        cpuExpandedHessians = hmodule->CpuHessians(settings);
        hmodule->GpuHessians(settings, kGPU_EXPANDED_HESSIANS);
        bm->getData(kGPU_EXPANDED_HESSIANS, gpuExpandedHessians);

        ASSERT_TRUE(MatricesEqual(cpuExpandedHessians, gpuExpandedHessians, "Expanded hessians dont match", false));

        for(int i = 0; i < cpuExpandedHessians.size(); i++){
            const auto& cpuHess = cpuExpandedHessians[i];
            const auto& gpuHess = gpuExpandedHessians[i];

            ASSERT_EQ(cpuHess.r, gpuHess.r);
            ASSERT_EQ(cpuHess.c, gpuHess.c);

            SharedMath::ASSERT_DMAT3(cpuHess.m, gpuHess.m, 1e-5);
        }
    }

    {
        settings.doGravity = true;
        settings.doInerta = true;
        settings.doGroundField = true;
        settings.doSprings = true;
        settings.doVolume = false;

        cpuExpandedHessians = hmodule->CpuHessians(settings);
        hmodule->GpuHessians(settings, kGPU_EXPANDED_HESSIANS);
        bm->getData(kGPU_EXPANDED_HESSIANS, gpuExpandedHessians);

        ASSERT_TRUE(MatricesEqual(cpuExpandedHessians, gpuExpandedHessians, "Expanded hessians dont match", false));

        for(int i = 0; i < cpuExpandedHessians.size(); i++){
            const auto& cpuHess = cpuExpandedHessians[i];
            const auto& gpuHess = gpuExpandedHessians[i];

            ASSERT_EQ(cpuHess.r, gpuHess.r);
            ASSERT_EQ(cpuHess.c, gpuHess.c);

            SharedMath::ASSERT_DMAT3(cpuHess.m, gpuHess.m, 1e-5);
        }
    }
}




TEST_F(TestHessianModule, MatchSystemContraction)
{
    // todo: note: important: this seems much less accurate then cpu gradients, and the potentials
    constexpr double kAccuracy = 1e-5;

    auto data = SharedMath::CreateUniformGrid(3, 5.0);

    const auto& bm = solver->BufferManager();

    SharedMath::SetSystemData(solver.get(), data);

    std::vector<idmat3> cpuExpandedHessians;
    std::vector<idmat3> gpuExpandedHessians;
    std::vector<idmat3> cpuCompactedHessians;
    std::vector<idmat3> gpuCompactedHessians;

    // all terms
    SimulationSettings settings;

    const std::string kCOMPACT_HESSIAN_TEST = "testCompactHessian";
    const std::string kEXPANDED_HESSIAN_TEST = "testExpandedHessian";

    cpuExpandedHessians = hmodule->CpuHessians(settings);
    cpuCompactedHessians = hmodule->ContractHessiansCpu(cpuExpandedHessians);

    hmodule->GpuHessians(settings, kEXPANDED_HESSIAN_TEST);
    hmodule->ContractHessians(kEXPANDED_HESSIAN_TEST, kCOMPACT_HESSIAN_TEST);
    bm->getData(kEXPANDED_HESSIAN_TEST, gpuExpandedHessians);
    bm->getData(kCOMPACT_HESSIAN_TEST, gpuCompactedHessians);

    LOG_INFO() << cpuCompactedHessians.size();
    LOG_INFO() << gpuCompactedHessians.size();
    ASSERT_TRUE(MatricesEqual(cpuExpandedHessians, gpuExpandedHessians, "Match expansion error", false));
    ASSERT_TRUE(MatricesEqual(cpuCompactedHessians, gpuCompactedHessians, "Match compaction error", true));

    
}


TEST_F(TestHessianModule, MatchSystemToggles)
{
    // todo: note: important: this seems much less accurate then cpu gradients, and the potentials
    constexpr double kAccuracy = 1e-5;

    auto data = SharedMath::CreateUniformGrid(3, 5.0);

    const auto& bm = solver->BufferManager();

    SharedMath::SetSystemData(solver.get(), data);

    std::vector<idmat3> cpuExpandedHessians;
    std::vector<idmat3> gpuExpandedHessians;
    std::vector<idmat3> cpuCompactedHessians;
    std::vector<idmat3> gpuCompactedHessians;

    // all terms
    SimulationSettings settings;

    

    const std::string kCOMPACT_HESSIAN_TEST = "testCompactHessian";
    const std::string kEXPANDED_HESSIAN_TEST = "testExpandedHessian";

    {
        settings.doGravity = true;
        settings.doInerta = true;
        settings.doGroundField = true;
        settings.doSprings = true;
        settings.doVolume = true;

        cpuExpandedHessians = hmodule->CpuHessians(settings);
        cpuCompactedHessians = hmodule->ContractHessiansCpu(cpuExpandedHessians);

        hmodule->GpuHessians(settings, kEXPANDED_HESSIAN_TEST);
        hmodule->ContractHessians(kEXPANDED_HESSIAN_TEST, kCOMPACT_HESSIAN_TEST);
        bm->getData(kEXPANDED_HESSIAN_TEST, gpuExpandedHessians);
        bm->getData(kCOMPACT_HESSIAN_TEST, gpuCompactedHessians);

        ASSERT_TRUE(MatricesEqual(cpuExpandedHessians, gpuExpandedHessians, "Match expansion error", false));
        ASSERT_TRUE(MatricesEqual(cpuCompactedHessians, gpuCompactedHessians, "Match compaction error", true));
    }

    
    {
        settings.doGravity = false;
        settings.doInerta = true;
        settings.doGroundField = true;
        settings.doSprings = true;
        settings.doVolume = true;

        cpuExpandedHessians = hmodule->CpuHessians(settings);
        cpuCompactedHessians = hmodule->ContractHessiansCpu(cpuExpandedHessians);

        hmodule->GpuHessians(settings, kEXPANDED_HESSIAN_TEST);
        hmodule->ContractHessians(kEXPANDED_HESSIAN_TEST, kCOMPACT_HESSIAN_TEST);
        bm->getData(kEXPANDED_HESSIAN_TEST, gpuExpandedHessians);
        bm->getData(kCOMPACT_HESSIAN_TEST, gpuCompactedHessians);

        ASSERT_TRUE(MatricesEqual(cpuExpandedHessians, gpuExpandedHessians, "Match expansion error", false));
        ASSERT_TRUE(MatricesEqual(cpuCompactedHessians, gpuCompactedHessians, "Match compaction error", true));
    }

    {
        settings.doGravity = true;
        settings.doInerta = false;
        settings.doGroundField = true;
        settings.doSprings = true;
        settings.doVolume = true;

        cpuExpandedHessians = hmodule->CpuHessians(settings);
        cpuCompactedHessians = hmodule->ContractHessiansCpu(cpuExpandedHessians);

        hmodule->GpuHessians(settings, kEXPANDED_HESSIAN_TEST);
        hmodule->ContractHessians(kEXPANDED_HESSIAN_TEST, kCOMPACT_HESSIAN_TEST);
        bm->getData(kEXPANDED_HESSIAN_TEST, gpuExpandedHessians);
        bm->getData(kCOMPACT_HESSIAN_TEST, gpuCompactedHessians);

        ASSERT_TRUE(MatricesEqual(cpuExpandedHessians, gpuExpandedHessians, "Match expansion error", false));
        ASSERT_TRUE(MatricesEqual(cpuCompactedHessians, gpuCompactedHessians, "Match compaction error", true));
    }

    {
        settings.doGravity = true;
        settings.doInerta = true;
        settings.doGroundField = false;
        settings.doSprings = true;
        settings.doVolume = true;

        cpuExpandedHessians = hmodule->CpuHessians(settings);
        cpuCompactedHessians = hmodule->ContractHessiansCpu(cpuExpandedHessians);

        hmodule->GpuHessians(settings, kEXPANDED_HESSIAN_TEST);
        hmodule->ContractHessians(kEXPANDED_HESSIAN_TEST, kCOMPACT_HESSIAN_TEST);
        bm->getData(kEXPANDED_HESSIAN_TEST, gpuExpandedHessians);
        bm->getData(kCOMPACT_HESSIAN_TEST, gpuCompactedHessians);

        ASSERT_TRUE(MatricesEqual(cpuExpandedHessians, gpuExpandedHessians, "Match expansion error", false));
        ASSERT_TRUE(MatricesEqual(cpuCompactedHessians, gpuCompactedHessians, "Match compaction error", true));
    }

    {
        settings.doGravity = true;
        settings.doInerta = true;
        settings.doGroundField = true;
        settings.doSprings = false;
        settings.doVolume = true;

        cpuExpandedHessians = hmodule->CpuHessians(settings);
        cpuCompactedHessians = hmodule->ContractHessiansCpu(cpuExpandedHessians);

        hmodule->GpuHessians(settings, kEXPANDED_HESSIAN_TEST);
        hmodule->ContractHessians(kEXPANDED_HESSIAN_TEST, kCOMPACT_HESSIAN_TEST);
        bm->getData(kEXPANDED_HESSIAN_TEST, gpuExpandedHessians);
        bm->getData(kCOMPACT_HESSIAN_TEST, gpuCompactedHessians);

        ASSERT_TRUE(MatricesEqual(cpuExpandedHessians, gpuExpandedHessians, "Match expansion error", false));
        ASSERT_TRUE(MatricesEqual(cpuCompactedHessians, gpuCompactedHessians, "Match compaction error", true));
    }

    {
        settings.doGravity = true;
        settings.doInerta = true;
        settings.doGroundField = true;
        settings.doSprings = true;
        settings.doVolume = false;

        cpuExpandedHessians = hmodule->CpuHessians(settings);
        cpuCompactedHessians = hmodule->ContractHessiansCpu(cpuExpandedHessians);

        hmodule->GpuHessians(settings, kEXPANDED_HESSIAN_TEST);
        hmodule->ContractHessians(kEXPANDED_HESSIAN_TEST, kCOMPACT_HESSIAN_TEST);
        bm->getData(kEXPANDED_HESSIAN_TEST, gpuExpandedHessians);
        bm->getData(kCOMPACT_HESSIAN_TEST, gpuCompactedHessians);

        ASSERT_TRUE(MatricesEqual(cpuExpandedHessians, gpuExpandedHessians, "Match expansion error", false));
        ASSERT_TRUE(MatricesEqual(cpuCompactedHessians, gpuCompactedHessians, "Match compaction error", true));
    }
    
    
}

TEST_F(TestHessianModule, MatchEigenPsdProjection){
    constexpr double kAccuracy = 1e-5;

    auto data = SharedMath::CreateUniformGrid(3, 5.0);

    const auto& bm = solver->BufferManager();

    SharedMath::SetSystemData(solver.get(), data);

    SimulationSettings settings;

    const std::string kGPU_EXPANDED_HESSIANS = "matchExpandedExpandedHessians";
    std::vector<idmat3> cpuExpandedHessians;
    std::vector<idmat3> gpuExpandedHessians;

    {
        settings.doGravity = true;
        settings.doInerta = true;
        settings.doGroundField = true;
        settings.doSprings = true;
        settings.doVolume = true;

        cpuExpandedHessians = hmodule->CpuHessians(settings);

        auto& eigenProjection = cpuExpandedHessians;
        auto& sharedProjection = cpuExpandedHessians;

        hmodule->ProjectToPSDCpuEigen(eigenProjection);
        hmodule->ProjectToPSDCpuShared(sharedProjection);

        for(int i = 0; i < eigenProjection.size(); i++){
            idmat3 eProj = eigenProjection[i];
            idmat3 sProj = sharedProjection[i];

            ASSERT_EQ(eProj.c, sProj.c);
            ASSERT_EQ(eProj.r, sProj.r);
            ASSERT_EQ(eProj.elementId, sProj.elementId);
            SharedMath::ASSERT_DMAT3(eProj.m, sProj.m, 1e-5);
        }
    }

}


TEST_F(TestHessianModule, MatchGpuProjection){
    constexpr double kAccuracy = 1e-5;

    auto data = SharedMath::CreateUniformGrid(2, 5.0);

    const auto& bm = solver->BufferManager();

    SharedMath::SetSystemData(solver.get(), data);

    SimulationSettings settings;

    const std::string kGPU_EXPANDED_HESSIANS = "matchExpandedExpandedHessians";

    {
        settings.doGravity = true;
        settings.doInerta = true;
        settings.doGroundField = true;
        settings.doSprings = true;
        settings.doVolume = true;

        auto cpuExpandedHessians = hmodule->CpuHessians(settings);
        auto cpuProjectedHessians = cpuExpandedHessians;
        hmodule->ProjectToPSDCpuShared(cpuProjectedHessians);
        
        
        std::vector<idmat3> gpuProjectedHessians;
        hmodule->GpuHessians(settings, kGPU_EXPANDED_HESSIANS);
        bm->getData(kGPU_EXPANDED_HESSIANS, gpuProjectedHessians);
        
        // check pre-project
        for(int i = 0; i < cpuProjectedHessians.size(); i++){
            ASSERT_EQ(cpuExpandedHessians[i].c, gpuProjectedHessians[i].c) << "invalid c id expanded";
            ASSERT_EQ(cpuExpandedHessians[i].r, gpuProjectedHessians[i].r) << "invalid r id expanded";
            ASSERT_EQ(cpuExpandedHessians[i].elementId, gpuProjectedHessians[i].elementId) << "invalid element id expanded";
            SharedMath::ASSERT_DMAT3(cpuExpandedHessians[i].m, gpuProjectedHessians[i].m, 1e-5);
        }
        
        hmodule->ProjectToPsdGpu(kGPU_EXPANDED_HESSIANS);
        bm->getData(kGPU_EXPANDED_HESSIANS, gpuProjectedHessians);


        for(int i = 0; i < cpuProjectedHessians.size(); i++){
            idmat3 cProj = cpuProjectedHessians[i];
            idmat3 gProj = gpuProjectedHessians[i];

            ASSERT_EQ(cProj.c, gProj.c);
            ASSERT_EQ(cProj.r, gProj.r);
            ASSERT_EQ(cProj.elementId, gProj.elementId);
            SharedMath::ASSERT_DMAT3(cProj.m, gProj.m, 1e-4);
        }
    }
}

