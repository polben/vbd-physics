#include "bvh_builder.h"
#include "compute_dispatcher.h"
#include "contact_utilities.h"
#include "contact_utilities.h"
#include "hessian_builder.h"
#include "potential_evaluator.h"
#include "toi_calculator.h"
#include "graphics_data.h"
#include "opengl_context.h"
#include "solver_base.h"
#include <memory>
#include <string>


struct dmat3{
    /*
    OpenGL's matrix convention is column-major, and its conventional transformations use column vectors.
    */
    double m00, m10, m20, m30, m01, m11, m21, m31, m02, m12, m22, m32, m03, m13, m23, m33;
};


class GIPC : public SolverBase{

public:
    GIPC(OpenglContext* solverContext);
    void Integrate(SimulationSettings& stepSettings, GraphicsData* debugData) override;

private:
    double3 gravity = double3(float3(0, -9.81, 0));
    //double3 gravity = double3(float3(0, 0, 0));

    double barrierEpsilon = 0.01;
    double springStiffness = 10000.0;
    double characteristicLength = 1.0;

private:

    std::string GRADIENT = "gradient";
    std::string MASS = "mass";
    std::string X = "newtonPosition";
    std::string X_FEASIBLE = "xFeasiblePosition";

    // Ax = b -> Hx = -grad
    std::string R = "residuals";
    std::string P = "directions";
    std::string DX = "deltaX";
    std::string AP = "directionHessians";

    std::string MIN_FEASABLE_STEP_SIZE = "vertexTois";

    std::string LOCK_BUFFER = "locks"; // uint


    std::unique_ptr<ComputeDispatcher> dispatcher;
    std::unique_ptr<BvhBuilder> bvhBuilder;
    std::unique_ptr<ToiCalculator> toiCalculator;
    std::unique_ptr<ContactUtility> contactUtility;
    std::unique_ptr<PotentialEvaluator> potentialEvaluator;
    std::unique_ptr<HessianBuilder> hessianBuilder;

    const std::string NUM_VERTICES = "numVertices";

private:
    std::string X0 = POSITION; // alias
    std::string V0 = VELOCITY; // alias


private:
    int timestep = 0;

    void matchNewestSizes();
    
    void init(SimulationSettings& stepSettings);

    void initialGradient(SimulationSettings& stepSettings);
    void springGradient(SimulationSettings& stepSettings);

    bool newtonStep(SimulationSettings& stepSettings, int* totalCgIterations, double kappa);

    void initialAP(SimulationSettings& settings);
    void springAP(SimulationSettings& settings);

    
    void finishIteration(SimulationSettings& stepSettings);
    double feasibleStepSize(SimulationSettings& stepSetting);
    bool checkConvergence(SimulationSettings& stepSetting, double epsilon);

    bool TestEnergy(SimulationSettings& stepSettings);
private:
    void CheckGlError(const char* caller);
    void printDouble3Buffer(std::string b, int numElements, int stride);
    void printFloat3Buffer(std::string b, int numElements, int stride);
    void printDispatchInformation();
};