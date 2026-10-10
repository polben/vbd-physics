#include "system_configuration.h"
#include "solver_base.h"


SystemConfiguration::SystemConfiguration(const SolverBase* solver){
    this->nodes = solver->GrabNodes();
    this->springs = solver->GrabSprings();

}