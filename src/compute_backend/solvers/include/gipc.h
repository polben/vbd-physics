#include "compute_dispatcher.h"
#include "opengl_context.h"
#include "solver_base.h"
#include <string>

class GIPC : public SolverBase{

public:
    GIPC(OpenglContext* solverContext);
    void Integrate(SimulationSettings& stepSettings) override;

private:
    float3 gravity = float3(0, -9.81, 0);
    
private:
    std::string GRADIENT = "gradient";
    std::string MASS = "mass";
    std::string XSTAR = "xStar";

    // Ax = b -> Hx = -grad
    std::string R = "residuals";
    std::string P = "directions";
    std::string DX = "deltaX";
    std::string AP = "directionHessians";

    std::string NUMERIC_DISPACEMENT = "numericDispacement";


    std::string FLOAT1_BUFFER = "float1buffer";

    std::unique_ptr<ComputeDispatcher> dispatcher;

    const std::string NUM_VERTICES = "numVertices";


private:
    void matchNewestSizes();
    
    void init(SimulationSettings& stepSettings);

    void inertalGradient(SimulationSettings& stepSettings);

    void gravityGradient(SimulationSettings& stepSettings);
    void springGradient(SimulationSettings& stepSettings);
    void barrierGradient(SimulationSettings& stepSettings);

    void newtonStep(SimulationSettings& stepSettings);
    void CalculateApHessians(SimulationSettings& settings);

    void inertaHessians(SimulationSettings& settings);
    void gravityHessians();

    void finishIteration(SimulationSettings& stepSettings);

    void CheckGlError(const char* caller);
};