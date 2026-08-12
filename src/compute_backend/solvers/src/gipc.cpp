#include "gipc.h"
#include "compute_dispatcher.h"
#include "dispatch_config.h"
#include "parallel_math.h"
#include "simulation_settings.h"
#include "solver_base.h"
#include <memory>
#include <vector>


GIPC::GIPC(OpenglContext* solverContext) : SolverBase(solverContext){

    this->dispatcher = std::make_unique<ComputeDispatcher>(solverContext, bufferManager.get());

    bufferManager->addBuffer(GRADIENT);
    bufferManager->addBuffer(MASS);
    bufferManager->addBuffer(XSTAR);

    bufferManager->addBuffer(R);
    bufferManager->addBuffer(P);
    bufferManager->addBuffer(DX);
    bufferManager->addBuffer(AP);

    bufferManager->addBuffer(NUMERIC_DISPACEMENT);


    bufferManager->addBuffer(FLOAT1_BUFFER);
}

void GIPC::Integrate(SimulationSettings& stepSettings){
    matchNewestSizes();

    DispatchConfig initConfig(NumVertices());
    initConfig.Buffer(POSITION);
    initConfig.Buffer(INFO);

    initConfig.Buffer(MASS); // = info.mass
    initConfig.Buffer(XSTAR); // = positions

    initConfig.Uniform(NUM_VERTICES, NumVertices());

    dispatcher->Dispatch("init.comp", initConfig);


    int maxIterations = 100;
    int i = 0;
    float convergenceEpsilon = 0.001;

    Paralell::SetValue(NUMERIC_DISPACEMENT, float3::Zero, NumVertices(), dispatcher);

    while(i < maxIterations){
        i++;

        Paralell::SetValue(GRADIENT, float3::Zero, NumVertices(), dispatcher);
        inertalGradient(stepSettings);
        gravityGradient(stepSettings);



        // gradient calculated
        float maxGradient = Paralell::MaxLength(GRADIENT, FLOAT1_BUFFER, NumVertices(), dispatcher);
        if(maxGradient <= convergenceEpsilon){
            break;
        }
        

        newtonStep(stepSettings);

        Paralell::Add(DX, NUMERIC_DISPACEMENT, NumVertices(), dispatcher);
        Paralell::Copy(POSITION, XSTAR, NumVertices(), dispatcher);
        Paralell::Add(NUMERIC_DISPACEMENT, XSTAR, NumVertices(), dispatcher);

        /*
        Paralell::Add(
                DX,
                XSTAR,
                NumVertices(),
                dispatcher);
        */
        
    }

    if(i >= maxIterations){
        std::cerr << "Failed to converge" << std::endl;
        return;
    }else{
        std::cout << "Newton iterations: " << i  << std::endl;
    }

    finishIteration(stepSettings);

    CheckGlError("Integrate had GL error");
}

void GIPC::newtonStep(SimulationSettings& stepSettings){
    DispatchConfig initCG(NumVertices());
    initCG.Buffer(R);
    initCG.Buffer(P);
    initCG.Buffer(DX);
    initCG.Buffer(AP);
    initCG.Buffer(GRADIENT);


    initCG.Uniform(NUM_VERTICES, NumVertices());

    dispatcher->Dispatch("init_cg.comp", initCG);

    

    float rho = Paralell::Dot(R, R, FLOAT1_BUFFER, NumVertices(), dispatcher);
    float rho0 = rho;

    if (rho0 <= 0.0f){
        std::cout << "cg immediately converged" << std::endl;
        return;
    }

    int maxConjugateGradientiterations = 50;
    int i = 0;


    while(i < maxConjugateGradientiterations){
        i++;

        CalculateApHessians(stepSettings);

        float pAp = Paralell::Dot(P, AP, FLOAT1_BUFFER, NumVertices(), dispatcher);
        if(pAp <= 0.0f)
        {
            // Hessian isn't positive definite.
            std::cout << "Hessian isn't positive definite" << std::endl;
            break;
        }

        float alpha = rho / pAp;
        DispatchConfig alphaUpdateConfig(NumVertices());
        alphaUpdateConfig.Buffer(DX);
        alphaUpdateConfig.Buffer(R);
        alphaUpdateConfig.Buffer(P);
        alphaUpdateConfig.Buffer(AP);

        alphaUpdateConfig.Uniform("alpha", alpha);
        alphaUpdateConfig.Uniform(NUM_VERTICES, NumVertices());

        dispatcher->Dispatch("cg_alpha_update.comp", alphaUpdateConfig);

        float rhoNew = Paralell::Dot(R, R, FLOAT1_BUFFER, NumVertices(), dispatcher);
        // relative convergence
        if(sqrt(rhoNew) < 1e-4f * sqrt(rho0)){
            break;
        }

        float beta = rhoNew / rho;

        DispatchConfig betaUpdateConfig(NumVertices());
        betaUpdateConfig.Buffer(P);
        betaUpdateConfig.Buffer(R);

        betaUpdateConfig.Uniform("beta", beta);

        dispatcher->Dispatch("cg_beta_update.comp", betaUpdateConfig);

        rho = rhoNew;
    }

    if(i >= maxConjugateGradientiterations){
        std::cerr << "Conjugate gradient not fully converged" << std::endl;
    }
}

void GIPC::CalculateApHessians(SimulationSettings& settings){
    inertaHessians(settings);
    gravityHessians();
}

void GIPC::inertaHessians(SimulationSettings& settings){
    DispatchConfig inertraHessianConfig(NumVertices());
    inertraHessianConfig.Buffer(MASS);
    inertraHessianConfig.Buffer(P);
    inertraHessianConfig.Buffer(AP);

    inertraHessianConfig.Uniform(NUM_VERTICES, NumVertices());
    inertraHessianConfig.Uniform("dt", settings.deltaTime);

    dispatcher->Dispatch("inerta_hessians.comp", inertraHessianConfig);
}

void GIPC::gravityHessians(){
    // gravity's first derivative is zero. gravityForce m*g = delta(x*m*g)
}


void GIPC::matchNewestSizes(){
    int numPositions = NumVertices();
    int numGradients = bufferManager->NumElements(GRADIENT);

    if(numPositions > numGradients){
        bufferManager->AppendData(MASS, std::vector<float>(numPositions - numGradients));
        bufferManager->AppendData(GRADIENT, std::vector<float3>(numPositions - numGradients));
        bufferManager->AppendData(XSTAR, std::vector<float3>(numPositions - numGradients));
        bufferManager->AppendData(R, std::vector<float3>(numPositions - numGradients));
        bufferManager->AppendData(P, std::vector<float3>(numPositions - numGradients));
        bufferManager->AppendData(AP, std::vector<float3>(numPositions - numGradients));
        bufferManager->AppendData(DX, std::vector<float3>(numPositions - numGradients));

        bufferManager->AppendData(NUMERIC_DISPACEMENT, std::vector<float3>(numPositions - numGradients));

        
        bufferManager->AppendData(FLOAT1_BUFFER, std::vector<float>(numPositions - numGradients));
    }
}

void GIPC::inertalGradient(SimulationSettings& stepSettings){
    DispatchConfig inertalConfig(NumVertices());
    inertalConfig.Buffer(POSITION);
    inertalConfig.Buffer(VELOCITY);
    inertalConfig.Buffer(INFO);
    inertalConfig.Buffer(XSTAR);
    inertalConfig.Buffer(GRADIENT);
    inertalConfig.Buffer(NUMERIC_DISPACEMENT);

    inertalConfig.Uniform("dt", stepSettings.deltaTime);
    inertalConfig.Uniform(NUM_VERTICES, NumVertices());


    dispatcher->Dispatch("inertal_gradient.comp", inertalConfig);
}

void GIPC::gravityGradient(SimulationSettings& stepSettings){
    DispatchConfig gravityConfig(NumVertices());
    gravityConfig.Buffer(GRADIENT);
    gravityConfig.Buffer(INFO);

    gravityConfig.Uniform(NUM_VERTICES, NumVertices());
    gravityConfig.Uniform("gravity", gravity);

    dispatcher->Dispatch("gravity_gradient.comp", gravityConfig);

}

void GIPC::springGradient(SimulationSettings& stepSettings){

}

void GIPC::barrierGradient(SimulationSettings& stepSettings){

}

void GIPC::finishIteration(SimulationSettings& stepSettings){
    DispatchConfig finishConfig(NumVertices());
    finishConfig.Buffer(POSITION);
    finishConfig.Buffer(VELOCITY);
    finishConfig.Buffer(XSTAR);

    finishConfig.Uniform(NUM_VERTICES, NumVertices());
    finishConfig.Uniform("dt", stepSettings.deltaTime);

    dispatcher->Dispatch("finish_icp.comp", finishConfig);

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


