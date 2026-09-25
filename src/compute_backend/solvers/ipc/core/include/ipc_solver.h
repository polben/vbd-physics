#pragma once


#include "conjugate_minimizer.h"
#include "gradient_builder.h"
#include "hessian_builder2.h"
#include "ipc_utils.h"
#include "opengl_context.h"
#include "potential_builder.h"
#include "solver_base.h"

#include <memory>

enum SolverStatus{
    SUCCESS,
    FAIL,
};

class IpcSolver : public SolverBase{
public:
    IpcSolver(OpenglContext* ctx);
    ~IpcSolver() = default;

    void Integrate(SimulationSettings& stepSettings, GraphicsData* debugData) override;
    
public:
    int maxNewtonIterations = 100;
    double progressAccuracy = 1e-5;

public:
    IpcUtils* GetIpcUtils(){ return ipcUtils.get(); }
    PotentialBuilder* GetPotentialBuilder(){ return potentialBuilder.get(); }
    GradientBuilder* GetGradientBuilder(){ return gradientBuilder.get(); }
    HessianBuilder2* GetHessianBuilder(){ return hessianBuilder.get(); }

private:
    std::unique_ptr<IpcUtils> ipcUtils;
    std::unique_ptr<PotentialBuilder> potentialBuilder;
    std::unique_ptr<GradientBuilder> gradientBuilder;
    std::unique_ptr<HessianBuilder2> hessianBuilder;
    std::unique_ptr<ConjugateMinimizer> minimizer;

    SolverStatus currentStatus = SolverStatus::SUCCESS;

};