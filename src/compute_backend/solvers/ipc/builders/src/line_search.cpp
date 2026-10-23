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

LineSearchEvaluation LineSearch::Search(const std::string& X, const std::string& DX, const std::string& GRADIENT, double alphaFalloff,
                        const SimulationSettings& stepSettings, PotentialBuilder* potentialBuilder, bool doLineSearch)
{
    startComputeDuration();

    double Einit = potentialBuilder->GpuPotentials(X, stepSettings);

    int numElements = BufferManager()->NumElements(X);

    ComputeUtilities::ensureBuffer<dvec3>(TRIAL_DX, numElements, BufferManager());
    ComputeUtilities::ensureBuffer<dvec3>(TRIAL_X, numElements, BufferManager());


    double alpha = 1.0;
    double Etrial = std::numeric_limits<double>::max();
    int iteration = 0;
    double trialDxInfNorm = std::numeric_limits<double>::max();
    std::vector<double> Elsit;

    const double directionalDerivative =
        ComputeUtilities::DotDvec3(
            Dispatcher(),
            numElements,
            GRADIENT,
            DX);


    while(true){
        DispatchConfig lineSearchTrialConfig(numElements);
        lineSearchTrialConfig.Buffer(X);
        lineSearchTrialConfig.Buffer(DX);
        lineSearchTrialConfig.Buffer(TRIAL_X);
        lineSearchTrialConfig.Buffer(TRIAL_DX);
        lineSearchTrialConfig.Uniform("numElements", (unsigned int)numElements);
        lineSearchTrialConfig.Uniform("alpha", (double)alpha);
        Dispatcher()->Dispatch("line_search_trial.comp", lineSearchTrialConfig);

        // note: this does not print, so no buffer modified
        /*std::vector<dvec3> trialXs;
        BufferManager()->getData(TRIAL_X, trialXs);*/

        Etrial = potentialBuilder->GpuPotentials(TRIAL_X, stepSettings);

        /*std::vector<dvec3> trialXs2;
        BufferManager()->getData(TRIAL_X, trialXs2);

        for(int i = 0; i < trialXs.size(); i++){
            if(trialXs[i].x != trialXs2[i].x || trialXs[i].y != trialXs2[i].y || trialXs[i].z != trialXs2[i].z){
                LOG_ERROR() << "ERRRRRRRUuR";
            }
        }*/

        Elsit.push_back(Etrial);

        // Armojo line search decrease

        // note: do not sclae TRIAL_DX by alpha again in armojo condition
        double armojoCondition = Einit + kC1 * alpha * directionalDerivative;

        if(Etrial <= armojoCondition){
            break;
        }

        trialDxInfNorm = ComputeUtilities::MaxLengthDvec3(
            Dispatcher(), numElements, TRIAL_DX);
        
        if(trialDxInfNorm <= kMinimumDxLength || !doLineSearch){
            if(doLineSearch){
                endComputeDuration();
                return LineSearchEvaluation(iteration, false, alphaFalloff, alpha, trialDxInfNorm, Einit, Etrial, Elsit);
            }else{
                endComputeDuration();
                return LineSearchEvaluation(iteration, true, alphaFalloff, alpha, trialDxInfNorm, Einit, Etrial, Elsit);
            }
        }

        alpha *= alphaFalloff;

        iteration++;
    }

    endComputeDuration();

    return LineSearchEvaluation(iteration, true, alphaFalloff, alpha, trialDxInfNorm, Einit, Etrial, Elsit);
}


void LineSearch::ScaleDX(const std::string& DX, double alpha){

    ComputeUtilities::MultiplyDvec3(DX, alpha, Dispatcher());

}
