#include "time_of_inversion.h"
#include "compute_utilities.h"
#include "dispatch_config.h"
#include "ipc_solver.h"
#include "logging.h"
#include "solver_module.h"
#include <vector>

TimeOfInversion::TimeOfInversion(IpcSolver* solver) : IpcModule(solver){

}


double TimeOfInversion::EarliestTimeOfInversion(const std::string& X, const std::string& DX, const std::string& TETS){
    
    int numtets = BufferManager()->NumElements(TETS);

    std::string TIME_OF_INVERSIONS = "tetrahedralTimeOfInversionBuffer";
    ComputeUtilities::ensureBuffer<double>(TIME_OF_INVERSIONS, numtets, BufferManager());

    double toi = 1.0;

    DispatchConfig timeOfInversionConfig(numtets);
    timeOfInversionConfig.Buffer(X);
    timeOfInversionConfig.Buffer(DX);
    timeOfInversionConfig.Buffer(TETS);
    timeOfInversionConfig.Buffer(TIME_OF_INVERSIONS);
    timeOfInversionConfig.Uniform("numtets", (unsigned int)numtets);
    Dispatcher()->Dispatch("time_of_inversion.comp", timeOfInversionConfig);

    std::vector<double> tois;
    BufferManager()->getData(TIME_OF_INVERSIONS, tois);

    for(const auto& inv : tois){
        if(inv < toi){
            toi = inv;
        }
    }

    if(toi <= 0){
        LOG_ERROR() << "time of inversion is 0";
    }

    return toi;
}
