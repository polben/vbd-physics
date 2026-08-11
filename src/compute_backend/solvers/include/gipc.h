#include "opengl_context.h"
#include "solver_base.h"

class GIPC : public SolverBase{

public:
    GIPC(OpenglContext* solverContext);
    void Integrate(SimulationSettings& stepSettings) override;

public:
    
};