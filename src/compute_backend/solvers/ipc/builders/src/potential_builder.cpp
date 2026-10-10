#include "potential_builder.h"
#include "compute_utilities.h"
#include "dispatch_config.h"
#include "ipc_utils.h"
#include "solver_base.h"
#include "solver_module.h"

#include "ipc_solver.h"

PotentialBuilder::PotentialBuilder(IpcSolver* solver) : IpcModule(solver){
    
}



double PotentialBuilder::BuildPotentials(const std::string& X, const SimulationSettings& stepSettings){
    int numNodes = BufferManager()->NumElements(X);

    ResetPotential(numNodes);

    InertalPotential(X, stepSettings.deltaTime);

    GravityPotential(X, stepSettings.deltaTime, stepSettings.gravity);

    SpringPotential(X, stepSettings.deltaTime, stepSettings.springStiffness);

    GroundFieldPotential(X, stepSettings.deltaTime, stepSettings.groundHeight, stepSettings.groundStiffness);


    // todo: barrier potentials

    CombinePotentials(numNodes);

    double Etotal = ComputeUtilities::SumDouble(
        E_COMBINED,
        Dispatcher()
    );
    
    return Etotal;
}

void PotentialBuilder::InertalPotential(const std::string& X, double deltatime){
    const auto& M = ipcSolver->GetIpcUtils()->GetM();

    int numNodes = BufferManager()->NumElements(X);

    int xSize = BufferManager()->NumElements(X);
    int mSize = BufferManager()->NumElements(M);
    int velocitySize = BufferManager()->NumElements(ipcSolver->VELOCITY);

    if (xSize != numNodes ||
        mSize != numNodes ||
        velocitySize != numNodes
    ) {
        std::cerr << "PotentialBuilder::InertaPotential invalid arguments" << std::endl;
    }


    ComputeUtilities::ensureBuffer<double>(E_POTENTIAL, numNodes, BufferManager());
    
    DispatchConfig inertalPotentialConfig(numNodes);
    inertalPotentialConfig.Buffer(ipcSolver->POSITION);
    inertalPotentialConfig.Buffer(X);
    inertalPotentialConfig.Buffer(M);
    inertalPotentialConfig.Buffer(ipcSolver->VELOCITY);
    inertalPotentialConfig.Buffer(E_POTENTIAL);
    inertalPotentialConfig.Uniform("numElements", (unsigned int)numNodes);
    inertalPotentialConfig.Uniform("deltatime", (double)deltatime);
    Dispatcher()->Dispatch("potential_inerta.comp", inertalPotentialConfig);

}

void PotentialBuilder::GravityPotential(const std::string& X, double deltatime, dvec3 gravity){
    const auto& M = ipcSolver->GetIpcUtils()->GetM();

    int numNodes = BufferManager()->NumElements(X);

    int xSize = BufferManager()->NumElements(X);
    int mSize = BufferManager()->NumElements(M);

    if (xSize != numNodes ||
        mSize != numNodes
    ) {
        std::cerr << "PotentialBuilder::GravityPotential invalid arguments" << std::endl;
    }


    ComputeUtilities::ensureBuffer<double>(E_POTENTIAL, numNodes, BufferManager());
    
    DispatchConfig gravityPotentialConfig(numNodes);
    gravityPotentialConfig.Buffer(X);
    gravityPotentialConfig.Buffer(M);
    gravityPotentialConfig.Buffer(E_POTENTIAL);
    gravityPotentialConfig.Uniform("numElements", (unsigned int)numNodes);
    gravityPotentialConfig.Uniform("deltatime", (double)deltatime);
    gravityPotentialConfig.Uniform("gravity", (dvec3)gravity);
    Dispatcher()->Dispatch("potential_gravity.comp", gravityPotentialConfig);

}

void PotentialBuilder::SpringPotential(const std::string& X, double deltatime, double springStiffness){
    int numSprings = ipcSolver->BufferManager()->NumElements(ipcSolver->DISTANCE);
    int numNodes = ipcSolver->BufferManager()->NumElements(X);

    ComputeUtilities::ensureBuffer<double>(E_POTENTIAL, numNodes, BufferManager());
    ComputeUtilities::ensureBuffer<unsigned int>(NODAL_LOCK, numNodes, BufferManager());
    ComputeUtilities::ZeroUint(Dispatcher(), NODAL_LOCK);

    DispatchConfig springPotentialConfig(numSprings);
    springPotentialConfig.Buffer(ipcSolver->DISTANCE); // springs
    springPotentialConfig.Buffer(X); //x
    springPotentialConfig.Buffer(E_POTENTIAL); // potential
    springPotentialConfig.Buffer(NODAL_LOCK); // locks
    springPotentialConfig.Uniform("numSprings", (unsigned int)numSprings);
    springPotentialConfig.Uniform("deltatime", (double)deltatime);
    springPotentialConfig.Uniform("springStiffness", (double)springStiffness);
    Dispatcher()->Dispatch("potential_spring.comp", springPotentialConfig);
}

void PotentialBuilder::GroundFieldPotential(const std::string& X, double deltatime, double groundHeight, double groundStiffness){
    int numNodes = ipcSolver->BufferManager()->NumElements(X);

    ComputeUtilities::ensureBuffer<double>(E_POTENTIAL, numNodes, BufferManager());
    
    DispatchConfig groundFieldPotential(numNodes);
    groundFieldPotential.Buffer(X); //x
    groundFieldPotential.Buffer(E_POTENTIAL); //potential
    groundFieldPotential.Uniform("numElements", (unsigned int)numNodes);
    groundFieldPotential.Uniform("deltatime", (double)deltatime);
    groundFieldPotential.Uniform("groundStiffness", (double)groundStiffness);
    groundFieldPotential.Uniform("groundHeight", (double)groundHeight);
    Dispatcher()->Dispatch("potential_ground_field.comp", groundFieldPotential);
}

void PotentialBuilder::ResetPotential(int numNodes){
    ComputeUtilities::ensureBuffer<double>(E_POTENTIAL, numNodes, BufferManager());
    ComputeUtilities::ensureBuffer<double>(E_BARRIER, numNodes, BufferManager());

    DispatchConfig resetPotentialsConfig(numNodes);
    resetPotentialsConfig.Buffer(E_POTENTIAL);
    resetPotentialsConfig.Buffer(E_BARRIER);
    resetPotentialsConfig.Uniform("numElements", (unsigned int)numNodes);
    Dispatcher()->Dispatch("potential_reset.comp", resetPotentialsConfig);

}

void PotentialBuilder::CombinePotentials(int numNodes){
    ComputeUtilities::ensureBuffer<double>(E_POTENTIAL, numNodes, BufferManager());
    ComputeUtilities::ensureBuffer<double>(E_BARRIER, numNodes, BufferManager());
    ComputeUtilities::ensureBuffer<double>(E_COMBINED, numNodes, BufferManager());

    DispatchConfig combinePotentialConfig(numNodes);
    combinePotentialConfig.Buffer(E_POTENTIAL);
    combinePotentialConfig.Buffer(E_BARRIER);
    combinePotentialConfig.Buffer(E_COMBINED);
    combinePotentialConfig.Uniform("numElements", (unsigned int)numNodes);
    Dispatcher()->Dispatch("potential_combine.comp", combinePotentialConfig);

}