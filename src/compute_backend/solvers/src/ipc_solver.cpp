#include "ipc_solver.h"
#include "compute_operand.h"
#include "compute_operator.h"
#include "scalars_math.h"
#include "simulation_container.h"
#include <vector>

#include <Eigen/Core>

IpcSolver::IpcSolver(SimulationContainer* simContainer) : SolverBase(simContainer){
    this->simContainer = simContainer;
}

void IpcSolver::Integrate(SimulationSettings& stepSettings) {

   
    ComputeOperator* scalarAdd = ComputeOperator::GetOperator("scalar_add.comp", simContainer);

    
    ComputeOperand operand(simContainer->GetNumParticles());

    
    operand.AddBuffer(simContainer->POSITION_BUFFER);

    operand.AddUniform(Uniform("scalarValue", float3::One));
    operand.AddUniform(Uniform("maxElements", simContainer->GetNumParticles()));

    
    scalarAdd->Dispatch(simContainer->GetBufferManager(), operand);
    
  

}



Eigen::VectorXd IpcSolver::gradient(
    const Eigen::VectorXd& x,
    const Eigen::VectorXd& y,
    double dt) const
{



    return inertialGradient(x, y)
        + dt * dt *
        (elasticGradient(x)
        + groundGradient(x));
}

Eigen::VectorXd IpcSolver::inertialGradient(const Eigen::VectorXd& x, const Eigen::VectorXd& y) const
{
    return x - y;
}

Eigen::VectorXd IpcSolver::elasticGradient(const Eigen::VectorXd& x) const
{
    std::vector<distanceconstraint> distanceConstraints = simContainer->GetEdges();
    
    Eigen::VectorXd g =
        Eigen::VectorXd::Zero(x.size());

    for (const distanceconstraint& spring : distanceConstraints)
    {
        addSpringGradient(g, x, spring);
    }

    return g;
}

void IpcSolver::addSpringGradient(
    Eigen::VectorXd& gradient,
    const Eigen::VectorXd& x,
    const distanceconstraint& spring) const
{
    Eigen::Vector3d xa = positionAt(x, spring.indexA);

    Eigen::Vector3d xb = positionAt(x, spring.indexB);

    Eigen::Vector3d d =
        xa - xb;

    double length =
        d.norm();

    if (length < 1e-12)
        return;

    Eigen::Vector3d n =
        d / length;

    Eigen::Vector3d force =
        10000 *
        (length - spring.distance) *
        n;

    gradient.segment<3>(3 * spring.indexA) += force;
    gradient.segment<3>(3 * spring.indexB) -= force;
}

inline Eigen::Vector3d IpcSolver::positionAt(
    const Eigen::VectorXd& x,
    int particle) const
{
    return x.segment<3>(3 * particle);
}

Eigen::VectorXd IpcSolver::groundGradient(const Eigen::VectorXd& x) const
{
    Eigen::VectorXd g =
        Eigen::VectorXd::Zero(x.size());

    for (size_t i = 0; i < simContainer->GetPositions().size(); ++i)
    {
        double y = x(3 * i + 1);

        if (y < 0.0)
        {
            double penetration = 0.0 - y;

            g(3 * i + 1) -=
                10000.0 * penetration;
        }
    }

    return g;
}