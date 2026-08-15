#include "gipc.h"
#include "compute_dispatcher.h"
#include "dispatch_config.h"
#include "parallel_math.h"
#include "scalars_math.h"
#include "simulation_settings.h"
#include "solver_base.h"
#include <memory>
#include <string>
#include <vector>


GIPC::GIPC(OpenglContext* solverContext) : SolverBase(solverContext){

    this->dispatcher = std::make_unique<ComputeDispatcher>(solverContext, bufferManager.get());

    bufferManager->addBuffer(GRADIENT);
    bufferManager->addBuffer(X);
    bufferManager->addBuffer(SUM_DX);

    bufferManager->addBuffer(R);
    bufferManager->addBuffer(P);
    bufferManager->addBuffer(DX);
    bufferManager->addBuffer(AP);
    bufferManager->addBuffer(FLOAT3_PARALLEL);

    bufferManager->addBuffer(MASS);
    bufferManager->addBuffer(DOUBLE1_BUFFER);

    bufferManager->addBuffer(DOUBLE3_CONCURRENT);
    bufferManager->addBuffer(LOCK_BUFFER);


}

bool failedToConverge = false;

void GIPC::Integrate(SimulationSettings& stepSettings){
    timestep++;

    auto start = std::chrono::system_clock::now();

    matchNewestSizes();

    testParallelDouble3();
    return;

    DispatchConfig initConfig(NumVertices());
    initConfig.Buffer(POSITION);
    initConfig.Buffer(INFO);

    initConfig.Buffer(MASS); // = info.mass
    initConfig.Buffer(X); // = positions
    initConfig.Buffer(DX); // = 0


    initConfig.Uniform(NUM_VERTICES, NumVertices());

    dispatcher->Dispatch("init_gipc.comp", initConfig);

    int maxIterations = 50;
    int i = 0;
    double convergenceEpsilon = 0.01;


    int totalCgIterations = 0;

    Parallel::SetValue(SUM_DX, double3(), NumVertices(), dispatcher);

    while(i < maxIterations){
        i++;

        Parallel::SetValue(GRADIENT, double3(), NumVertices(), dispatcher);
        
        inertalGradient(stepSettings);

        gravityGradient(stepSettings);

        springGradient(stepSettings);


        // gradient calculated
        double maxGradient = Parallel::MaxLength(GRADIENT, DOUBLE1_BUFFER, NumVertices(), dispatcher);
        double sumGradient = Parallel::SumLength(GRADIENT, DOUBLE1_BUFFER, NumVertices(), dispatcher);
        
        if(failedToConverge){
            std::cout
                << "Newton " << i
                << " gradient=" << maxGradient
                << " sumGradients=" << sumGradient
                << std::endl;
        }
        
        if(maxGradient <= convergenceEpsilon){
            break;
        }
        
        newtonStep(stepSettings, &totalCgIterations);

        DispatchConfig finishNewtonConfig(NumVertices());
        finishNewtonConfig.Buffer(X0);
        finishNewtonConfig.Buffer(SUM_DX);
        finishNewtonConfig.Buffer(DX);
        finishNewtonConfig.Buffer(X);

        finishNewtonConfig.Uniform(NUM_VERTICES, NumVertices());

        dispatcher->Dispatch("finish_newton.comp", finishNewtonConfig);

    }


    if(i >= maxIterations){
        std::cerr << "Failed to converge" << std::endl;
        failedToConverge = true;
        return;
    }

    DispatchConfig finishConfig(NumVertices());
    finishConfig.Buffer(X0);
    finishConfig.Buffer(VELOCITY);
    finishConfig.Buffer(X);
    finishConfig.Buffer(INFO);

    finishConfig.Uniform(NUM_VERTICES, NumVertices());
    finishConfig.Uniform("dt", stepSettings.deltaTime);

    dispatcher->Dispatch("finish_gicp.comp", finishConfig);


    CheckGlError("Integrate had GL error");


    auto end = std::chrono::system_clock::now();
    std::chrono::duration<double> elapsedSec = end - start;

    std::cout << "GIPC: [timestep=" << timestep << ", elapsed=" << elapsedSec.count() << "s, newton=" << i << ", totalCg=" << totalCgIterations << "]" << std::endl;

    
}

void GIPC::newtonStep(SimulationSettings& stepSettings, int* totalCgIterations){

    DispatchConfig initCG(NumVertices());
    initCG.Buffer(R);
    initCG.Buffer(P);
    initCG.Buffer(AP);
    initCG.Buffer(GRADIENT);
    initCG.Buffer(DX); // = 0

    initCG.Uniform(NUM_VERTICES, NumVertices());

    dispatcher->Dispatch("init_cg.comp", initCG);


    double rho = Parallel::Dot(R, R, DOUBLE1_BUFFER, NumVertices(), dispatcher);
    double rho0 = rho;

    if (rho0 <= 0.0){
        std::cout << "cg immediately converged" << std::endl;
        return;
    }

    int maxConjugateGradientiterations = 50;
    int i = 0;


    while(i < maxConjugateGradientiterations){
        i++;

        Parallel::SetValue(AP, double3(), NumVertices(), dispatcher);
        

        inertaHessians(stepSettings);

        gravityHessians(); // void, constant
        
        springHessians(stepSettings);



        double pAp = Parallel::Dot(P, AP, DOUBLE1_BUFFER, NumVertices(), dispatcher);
        if(pAp <= 0.0)
        {
            // Hessian isn't positive definite.
            std::cout << "Hessian isn't positive definite" << std::endl;
            break;
        }

        double alpha = rho / pAp;

        DispatchConfig alphaUpdateConfig(NumVertices());
        alphaUpdateConfig.Buffer(DX);
        alphaUpdateConfig.Buffer(R);
        alphaUpdateConfig.Buffer(P);
        alphaUpdateConfig.Buffer(AP);

        alphaUpdateConfig.Uniform(NUM_VERTICES, NumVertices());
        alphaUpdateConfig.Uniform("alpha", alpha);

        dispatcher->Dispatch("cg_alpha_update.comp", alphaUpdateConfig);

        double rhoNew = Parallel::Dot(R, R, DOUBLE1_BUFFER, NumVertices(), dispatcher);
        // relative convergence
        if(sqrt(rhoNew) < 1e-4 * sqrt(rho0)){
            //std::cout << "cg converged" << std::endl;
            break;
        }

        double beta = rhoNew / rho;

        DispatchConfig betaUpdateConfig(NumVertices());
        betaUpdateConfig.Buffer(P);
        betaUpdateConfig.Buffer(R);

        betaUpdateConfig.Uniform("beta", beta);
        betaUpdateConfig.Uniform(NUM_VERTICES, NumVertices());

        dispatcher->Dispatch("cg_beta_update.comp", betaUpdateConfig);

        rho = rhoNew;




    }

    *totalCgIterations += i;

    if(i >= maxConjugateGradientiterations){
        std::cerr << "Conjugate gradient not fully converged" << std::endl;
    }
}

void GIPC::springHessians(SimulationSettings& settings)
{
    resetParallelFloat3Buffer(FLOAT3_PARALLEL);

    DispatchConfig springHessianConfig(NumDistances());

    springHessianConfig.Buffer(X);
    springHessianConfig.Buffer(P);
    springHessianConfig.Buffer(FLOAT3_PARALLEL);
    springHessianConfig.Buffer(DISTANCE);

    springHessianConfig.Uniform(
        "numDistances",
        NumDistances()
    );

    springHessianConfig.Uniform(
        "springStiffness",
        springStiffness
    );

    springHessianConfig.Uniform(
        "dt",
        settings.deltaTime
    );

    dispatcher->Dispatch(
        "spring_hessians.comp",
        springHessianConfig
    );

    

    applyParallelBuffer(FLOAT3_PARALLEL, AP);
    
}

void GIPC::inertaHessians(SimulationSettings& settings){
    DispatchConfig inertraHessianConfig(NumVertices());
    inertraHessianConfig.Buffer(MASS);
    inertraHessianConfig.Buffer(P);
    inertraHessianConfig.Buffer(AP);

    inertraHessianConfig.Uniform(NUM_VERTICES, NumVertices());

    dispatcher->Dispatch("inerta_hessians.comp", inertraHessianConfig);
}

void GIPC::gravityHessians(){
    // gravity's first derivative is zero. gravityForce m*g = delta(x*m*g)
}


void GIPC::matchNewestSizes(){
    int numPositions = NumVertices();
    int numGradients = bufferManager->NumElements(GRADIENT);

    if(numPositions > numGradients){
        bufferManager->AppendData(GRADIENT, std::vector<double3>(numPositions - numGradients));
        bufferManager->AppendData(X, std::vector<double3>(numPositions - numGradients));
        bufferManager->AppendData(SUM_DX, std::vector<double3>(numPositions - numGradients));

        bufferManager->AppendData(R, std::vector<double3>(numPositions - numGradients));
        bufferManager->AppendData(P, std::vector<double3>(numPositions - numGradients));
        bufferManager->AppendData(AP, std::vector<double3>(numPositions - numGradients));
        bufferManager->AppendData(DX, std::vector<double3>(numPositions - numGradients));

        bufferManager->AppendData(MASS, std::vector<double>(numPositions - numGradients));
        bufferManager->AppendData(DOUBLE1_BUFFER, std::vector<double>(numPositions - numGradients));

        bufferManager->AppendData(FLOAT3_PARALLEL, std::vector<float3>(numPositions - numGradients));

        bufferManager->AppendData(DOUBLE3_CONCURRENT, std::vector<double3>(numPositions - numGradients));
        bufferManager->AppendData(LOCK_BUFFER, std::vector<unsigned int>(numPositions - numGradients));

    }
}

void GIPC::inertalGradient(SimulationSettings& stepSettings){
    DispatchConfig inertalConfig(NumVertices());
    inertalConfig.Buffer(SUM_DX);
    inertalConfig.Buffer(V0);
    inertalConfig.Buffer(INFO);
    inertalConfig.Buffer(GRADIENT);

    inertalConfig.Uniform(NUM_VERTICES, NumVertices());
    inertalConfig.Uniform("dt", stepSettings.deltaTime);


    dispatcher->Dispatch("inertal_gradient.comp", inertalConfig);
}

void GIPC::gravityGradient(SimulationSettings& stepSettings){
    DispatchConfig gravityConfig(NumVertices());
    gravityConfig.Buffer(GRADIENT);
    gravityConfig.Buffer(INFO);

    gravityConfig.Uniform(NUM_VERTICES, NumVertices());
    gravityConfig.Uniform("gravity", gravity);
    gravityConfig.Uniform("dt", stepSettings.deltaTime);

    dispatcher->Dispatch("gravity_gradient.comp", gravityConfig);

}

void GIPC::springGradient(SimulationSettings& stepSettings)
{
    resetParallelFloat3Buffer(FLOAT3_PARALLEL);
    // printFloat3Buffer(FLOAT3_PARALLEL, 5, 2);
    
    DispatchConfig springGradientConfig(NumDistances());

    springGradientConfig.Buffer(X);
    springGradientConfig.Buffer(INFO);
    springGradientConfig.Buffer(FLOAT3_PARALLEL);
    springGradientConfig.Buffer(DISTANCE);

    springGradientConfig.Uniform(
        "numDistances",
        NumDistances()
    );

    springGradientConfig.Uniform(
        "springStiffness",
        springStiffness
    );

    springGradientConfig.Uniform(
        "dt",
        stepSettings.deltaTime
    );

    dispatcher->Dispatch(
        "spring_gradient.comp",
        springGradientConfig
    );

    /*std::vector<float3> dummyFloat3(NumVertices());
    for(int i = 0; i < dummyFloat3.size(); i++){
        dummyFloat3[i] = float3(1);
    }
    bufferManager->setData(FLOAT3_PARALLEL, dummyFloat3);*/

    //printFloat3Buffer(FLOAT3_PARALLEL, 5, 2);
    //printDouble3Buffer(GRADIENT, 5, 2);


    applyParallelBuffer(FLOAT3_PARALLEL, GRADIENT);
    // printDouble3Buffer(GRADIENT, 5, 2);

    // appears to correctly accumulate into gradient
    
}

void GIPC::barrierGradient(SimulationSettings& stepSettings){

}

void GIPC::finishIteration(SimulationSettings& stepSettings){

}


void GIPC::CheckGlError(const char* caller)
{
    GLenum err;
    while ((err = glGetError()) != GL_NO_ERROR)
    {
        std::cerr << "OpenGL error after "
                  << caller
                  << ": 0x"
                  << std::hex << err
                  << std::dec
                  << std::endl;
    }
}


void GIPC::applyParallelBuffer(const std::string& float3source, const std::string& double3destination){
    DispatchConfig applyParallelConfig(NumVertices());
    applyParallelConfig.Buffer(float3source);
    applyParallelConfig.Buffer(double3destination);
    applyParallelConfig.Uniform(NUM_VERTICES,NumVertices());
    dispatcher->Dispatch("apply_parallel.comp", applyParallelConfig);
}

void GIPC::resetParallelFloat3Buffer(const std::string& float3target){
    DispatchConfig resetFloat3(NumVertices());
    resetFloat3.Buffer(float3target);
    resetFloat3.Uniform(NUM_VERTICES, NumVertices());
    dispatcher->Dispatch("reset_parallel.comp", resetFloat3);
}

#include <iomanip>

void GIPC::printDouble3Buffer(std::string b, int numElements, int stride) {
    std::vector<double3> d;
    bufferManager->getData(b, d);

    std::cout << std::setprecision(15);
    std::cout << b << ": ";

    for (int i = 0; i < numElements; i += stride) {
        std::cout << "[" << d[i].x << ", "
                  << d[i].y << ", "
                  << d[i].z << "] ";
    }

    std::cout << "\n";
}

void GIPC::printFloat3Buffer(std::string b, int numElements, int stride) {
    std::vector<float3> d;
    bufferManager->getData(b, d);

    std::cout << b << ": ";

    for (int i = 0; i < numElements; i += stride) {
        std::cout << "[" << d[i].x << ", "
                  << d[i].y << ", "
                  << d[i].z << "] ";
    }

    std::cout << "\n";
}


void GIPC::testParallelDouble3(){
    // doubles and locks are 0
    std::vector<unsigned int> locks(NumVertices());
    for(int i = 0; i < locks.size(); i++) {locks[i] = 0u;}
    Parallel::SetValue(DOUBLE3_CONCURRENT, double3(), NumVertices(), dispatcher);

    std::cout << "NUM ELEMENTS:" << NumVertices() << std::endl;


    DispatchConfig testConfig(NumVertices());
    testConfig.Buffer(LOCK_BUFFER);
    testConfig.Buffer(DOUBLE3_CONCURRENT);

    testConfig.Uniform("numElements", NumVertices());

    
    double elapsed;
    dispatcher->Dispatch("parallel_double3_test.comp", testConfig, &elapsed);

    std::cout << "took: " << elapsed << " seconds" << std::endl;


    std::vector<double3> result;
    bufferManager->getData(DOUBLE3_CONCURRENT, result);

    std::cout << DOUBLE3_CONCURRENT << ": ";
    for(int i = 0; i < result.size(); i++){
        std::cout << "[" << result[i].x << ", " << result[i].y << ", " << result[i].z << "] ";
    }

    std::cout << std::endl;

    return;
}