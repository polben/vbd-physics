#include "line_search.h"
#include "compute_utilities.h"
#include "dispatch_config.h"
#include "ipc_solver.h"
#include "simulation_settings.h"
#include "solver_module.h"
#include "potential_builder.h"
#include <limits>
#include <vector>

LineSearch::LineSearch(IpcSolver* solver) : IpcModule(solver){

}

LineSearchEvaluation LineSearch::Search(const std::string& X, const std::string& DX, double alphaFalloff,
                        const SimulationSettings& stepSettings, PotentialBuilder* potentialBuilder, bool doLineSearch)
{
    double Einit = potentialBuilder->BuildPotentials(X, stepSettings);

    int numElements = BufferManager()->NumElements(X);

    ComputeUtilities::ensureBuffer<dvec3>(TRIAL_DX, numElements, BufferManager());
    ComputeUtilities::ensureBuffer<dvec3>(TRIAL_X, numElements, BufferManager());


    double alpha = 1.0;
    double Efinal = std::numeric_limits<double>::max();
    int iteration = 0;
    double currentDxMaxLen = std::numeric_limits<double>::max();
    std::vector<double> Elsit;

    while(true){
        DispatchConfig lineSearchTrialConfig(numElements);
        lineSearchTrialConfig.Buffer(X);
        lineSearchTrialConfig.Buffer(DX);
        lineSearchTrialConfig.Buffer(TRIAL_X);
        lineSearchTrialConfig.Buffer(TRIAL_DX);
        lineSearchTrialConfig.Uniform("numElements", (unsigned int)numElements);
        lineSearchTrialConfig.Uniform("alpha", (double)alpha);
        Dispatcher()->Dispatch("line_search_trial.comp", lineSearchTrialConfig);

        Efinal = potentialBuilder->BuildPotentials(TRIAL_X, stepSettings);

        Elsit.push_back(Efinal);

        if(Efinal < Einit){
            break;
        }

        currentDxMaxLen = ComputeUtilities::MaxLengthDvec3(
            Dispatcher(), numElements, TRIAL_DX);
        
        if(currentDxMaxLen <= kMinimumDxLength || !doLineSearch){
            if(doLineSearch){
                return LineSearchEvaluation(iteration, false, alphaFalloff, alpha, currentDxMaxLen, Einit, Efinal, Elsit);
            }else{
                return LineSearchEvaluation(iteration, true, alphaFalloff, alpha, currentDxMaxLen, Einit, Efinal, Elsit);
            }
        }

        alpha *= alphaFalloff;

        iteration++;
    }


    return LineSearchEvaluation(iteration, true, alphaFalloff, alpha, currentDxMaxLen, Einit, Efinal, Elsit);
}


void LineSearch::ScaleDX(const std::string& DX, double alpha){

    ComputeUtilities::MultiplyDvec3(DX, alpha, Dispatcher());

}
