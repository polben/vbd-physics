#include "app.h"
#include "compute_buffer_manager.h"
#include "compute_dispatcher.h"
#include "compute_utilities.h"
#include "conjugate_minimizer.h"
#include "double_math.h"
#include "shared_test.h"
#include "test_context.h"
#include <gtest/gtest.h>
#include <vector>

class TestConjugateMinimizer : public ::testing::Test{
public:

    std::unique_ptr<Application> app;
    std::unique_ptr<TestContext> ctx;
    std::unique_ptr<ComputeBufferManager> bufferManager;
    std::unique_ptr<ComputeDispatcher> computeDispatcher;

    std::unique_ptr<ConjugateMinimizer> minimizer;
    
protected:
    void SetUp() override{
        app = std::make_unique<Application>();
        ctx = std::make_unique<TestContext>(app.get());

        bufferManager = std::make_unique<ComputeBufferManager>(ctx.get());
        computeDispatcher = std::make_unique<ComputeDispatcher>(ctx.get(), bufferManager.get());

        minimizer = std::make_unique<ConjugateMinimizer>(computeDispatcher.get());
    }

    void TearDown() override{
        

    }

};



TEST_F(TestConjugateMinimizer, TestIdentityLineq){

    ComputeBufferManager* bm = computeDispatcher->GetBufferManager();

    int numElements = 10;

    std::string M = "testMatrixLinearEquation";
    std::string B = "tesVectorLinearEquation";

    std::vector<idmat3> m(numElements);
    std::vector<dvec3> b(numElements);

    for(int i = 0; i < numElements; i++){
        idmat3 Mij;

        Mij.c = i;
        Mij.r = i;
        Mij.m = dmat3::identity;

        m[i] = Mij;
        b[i] = -dvec3(i); // note: negative sign because i initialize with -g in the init_cg.comp
    }

    ComputeUtilities::ensureBuffer<dvec3>(B, numElements, bm);
    ComputeUtilities::ensureBuffer<idmat3>(M, numElements, bm);

    bm->setData(B, b);
    bm->setData(M, m);

    minimizer->Solve(M, B);

    std::vector<dvec3> solution;
    bm->getData(minimizer->GetDX(), solution);


    for(int i = 0; i < numElements; i++){
        SharedMath::ASSERT_DVEC3(solution[i], dvec3(i));
    }


}

TEST_F(TestConjugateMinimizer, TestTridiagonalLineq){

    ComputeBufferManager* bm = computeDispatcher->GetBufferManager();

    int numElements = 10;

    std::string M = "testMatrixLinearEquation";
    std::string B = "tesVectorLinearEquation";

    std::vector<idmat3> m;
    std::vector<dvec3> b(numElements);

    for(int i = 0; i < numElements; i++){

        dvec3 x = dvec3(i);

        dvec3 bx = 4.0 * x;

        if(i > 0){
            bx -= dvec3(i - 1);
        }

        if(i < numElements - 1){
            bx -= dvec3(i + 1);
        }

        b[i] = -bx;

        if(i > 0){
            idmat3 Mij;

            Mij.c = i - 1;
            Mij.r = i;
            Mij.m = -dmat3::identity;

            m.push_back(Mij);
        }

        idmat3 Mij;

        Mij.c = i;
        Mij.r = i;
        Mij.m = 4.0 * dmat3::identity;

        m.push_back(Mij);

        if(i < numElements - 1){
            idmat3 Mij;

            Mij.c = i + 1;
            Mij.r = i;
            Mij.m = -dmat3::identity;

            m.push_back(Mij);
        }
    }

    ComputeUtilities::ensureBuffer<dvec3>(B, numElements, bm);
    ComputeUtilities::ensureBuffer<idmat3>(M, m.size(), bm);

    bm->setData(B, b);
    bm->setData(M, m);

    unsigned int iterations;
    double tolerance = 1e-8;

    minimizer->Solve(M, B, tolerance, 100, &iterations);

    ASSERT_GT(iterations, 1);
    ASSERT_LE(iterations, numElements);

    std::vector<dvec3> solution;
    bm->getData(minimizer->GetDX(), solution);

    for(int i = 0; i < numElements; i++){
        SharedMath::ASSERT_DVEC3(solution[i], dvec3(i));
    }
}

TEST_F(TestConjugateMinimizer, TestNontrivialLinearEquationResidual){

    ComputeBufferManager* bm = computeDispatcher->GetBufferManager();

    const int numElements = 4;

    const std::string M = "testMatrixLinearEquation";
    const std::string G = "testVectorLinearEquation";

    // Construct a symmetric positive-definite, tridiagonal Hessian.
    //
    // H = [  4  -1   0   0 ]
    //     [ -1   4  -1   0 ]
    //     [  0  -1   4  -1 ]
    //     [  0   0  -1   4 ]

    std::vector<idmat3> hessian;

    for(int i = 0; i < numElements; i++){

        if(i > 0){
            idmat3 entry;
            entry.c = i - 1;
            entry.r = i;
            entry.m = -dmat3::identity;

            hessian.push_back(entry);
        }

        idmat3 diagonal;
        diagonal.c = i;
        diagonal.r = i;
        diagonal.m = 4.0 * dmat3::identity;

        hessian.push_back(diagonal);

        if(i < numElements - 1){
            idmat3 entry;
            entry.c = i + 1;
            entry.r = i;
            entry.m = -dmat3::identity;

            hessian.push_back(entry);
        }
    }

    // Choose a nontrivial right-hand side.
    std::vector<dvec3> b = {
        dvec3(1.0,  2.0,  3.0),
        dvec3(4.0, -1.0,  2.0),
        dvec3(2.0,  5.0, -3.0),
        dvec3(7.0,  1.0, -2.0)
    };

    ComputeUtilities::ensureBuffer<dvec3>(G, numElements, bm);
    ComputeUtilities::ensureBuffer<idmat3>(M, hessian.size(), bm);

    bm->setData(G, b);
    bm->setData(M, hessian);

    // Solve Hx = b.
    unsigned int iterations = 0;
    const double tolerance = 1e-10;

    minimizer->Solve(M, G, tolerance, 100, &iterations);

    ASSERT_GT(iterations, 0u);

    std::vector<dvec3> solution;
    bm->getData(minimizer->GetDX(), solution);

    ASSERT_EQ(solution.size(), numElements);

    // Independently calculate Hx using the original Hessian.
    std::vector<dvec3> Hx(numElements, dvec3(0.0));

    for(idmat3& entry : hessian){
        Hx[entry.r] += entry.m * solution[entry.c];
    }

    // Verify that Hx = b by checking the residual r = Hx - b.
    const double residualTolerance = 1e-8;

    for(int i = 0; i < numElements; i++){
        dvec3 residual = Hx[i] + b[i];

        EXPECT_NEAR(residual.x, 0.0, residualTolerance)
            << "Residual x-component at row " << i;
        EXPECT_NEAR(residual.y, 0.0, residualTolerance)
            << "Residual y-component at row " << i;
        EXPECT_NEAR(residual.z, 0.0, residualTolerance)
            << "Residual z-component at row " << i;
    }
}
