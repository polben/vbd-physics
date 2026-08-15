#include "compute_dispatcher.h"
#include "opengl_context.h"
#include "solver_base.h"
#include <string>

class GIPC : public SolverBase{

public:
    GIPC(OpenglContext* solverContext);
    void Integrate(SimulationSettings& stepSettings) override;

private:
    double3 gravity = double3(float3(0, -9.81, 0));
    //double3 gravity = double3(float3(0, 0, 0));
    double springStiffness = 100000.0;

private:

    std::string GRADIENT = "gradient";
    std::string MASS = "mass";
    std::string X = "newtonPosition";
    std::string SUM_DX = "summedNewtonDeltas"; // more float precision

    // Ax = b -> Hx = -grad
    std::string R = "residuals";
    std::string P = "directions";
    std::string DX = "deltaX";
    std::string AP = "directionHessians";

    std::string DOUBLE1_BUFFER = "double1buffer";

    std::string FLOAT3_PARALLEL = "float3Buffer";


    std::string DOUBLE3_CONCURRENT = "concurrentDouble3s"; // double3
    std::string LOCK_BUFFER = "locks"; // uint


    std::unique_ptr<ComputeDispatcher> dispatcher;

    const std::string NUM_VERTICES = "numVertices";

private:
    std::string X0 = POSITION; // alias
    std::string V0 = VELOCITY; // alias


private:
    int timestep = 0;

    void matchNewestSizes();
    
    void init(SimulationSettings& stepSettings);

    void inertalGradient(SimulationSettings& stepSettings);

    void gravityGradient(SimulationSettings& stepSettings);
    void springGradient(SimulationSettings& stepSettings);
    void barrierGradient(SimulationSettings& stepSettings);

    void newtonStep(SimulationSettings& stepSettings, int* totalCgIterations);

    void inertaHessians(SimulationSettings& settings);
    void gravityHessians();
    void springHessians(SimulationSettings& settings);

    void finishIteration(SimulationSettings& stepSettings);


    void applyParallelBuffer(const std::string& source, const std::string& target);
    void resetParallelFloat3Buffer(const std::string& target);


private:
    void CheckGlError(const char* caller);
    void printDouble3Buffer(std::string b, int numElements, int stride);
    void printFloat3Buffer(std::string b, int numElements, int stride);

    void testParallelDouble3();
};