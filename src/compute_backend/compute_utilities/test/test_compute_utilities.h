#pragma once

#include "bvh_builder.h"
#include "compute_buffer_manager.h"
#include "compute_dispatcher.h"
#include "compute_utilities.h"
#include "contact_utilities.h"
#include "simulation_settings.h"

#include <memory>
#include <string>
#include <vector>

class ComputeUtilTest
{
public:
    static bool TestComputeUtils(
        const std::unique_ptr<ComputeDispatcher>& dispatcher)
    {
        /*if(!TestBarrierSquaring(dispatcher)){
            return false;
        }*/

        if(!TestDouble3Dot(dispatcher)){
            return false;
        }

        if(!TestMinDistance(dispatcher)){
            return false;
        }

        if(!TestVertexWallGradient(dispatcher)){
            return false;
        }

        if(!TestEdgeBarrier(dispatcher)){
            return false;
        }


        return false;
    }

    static bool TestBarrierSquaring(const std::unique_ptr<ComputeDispatcher>& dispatcher){
        double d = 0.001;
        double e = 0.01;

        double b = barrier_derivative(d, e);
        double b2 = barrier_derivative(d * d, e * e);

        if(!AssertDouble(b, b2)){
            std::cout << "Just so you know, you cant just square the iputs\n";
            return false;
        }

        return true;
    }

    static bool TestEdgeBarrier(const std::unique_ptr<ComputeDispatcher>& dispatcher){

        ComputeBufferManager* bm = dispatcher->GetBufferManager();

        double expectedDistance = 0.00001;
        double barrierEpsilon = 0.01;
        double deltaTime = 0.01;

        SimulationSettings stepSettings;
        stepSettings.bounds.min = float3(-1,-1,-1);
        stepSettings.bounds.max = float3(1,1,1);
        stepSettings.deltaTime = deltaTime;
        

        std::vector<double3> p = {
            double3(-0.5,0,0),
            double3(0.5,0,0),
            double3(0,-0.5,expectedDistance),
            double3(0,0.5,expectedDistance),
        };

        std::vector<edge> e = {
            edge(0,1),
            edge(2,3),
        };

        auto positions = TestBuffer(dispatcher, p);
        auto edges = TestBuffer(dispatcher, e);

        double minD = ContactUtility::MinSceneDistance(
            stepSettings, positions, edges, dispatcher.get());

        if(!AssertDouble(expectedDistance, minD, "Edge min distance error")){
            return false;
        }

        std::vector<double3> g(p.size());
        auto gradients = TestBuffer(dispatcher, g);

        std::unique_ptr<BvhBuilder> bvhBuilder = std::make_unique<BvhBuilder>(dispatcher.get());
        std::unique_ptr<ContactUtility> contactUtils = std::make_unique<ContactUtility>(dispatcher.get(), bvhBuilder.get());


        bvhBuilder->BuildEdgeBvh(positions, edges, barrierEpsilon);

        contactUtils->EdgeBarrierGradient(stepSettings, positions, edges, gradients, nullptr, 
            1.0,
            barrierEpsilon);

        bm->getData(gradients, g);


        double barrier = barrier_derivative(minD, barrierEpsilon);

        // todo: inportant: the edge edge gradient i copied from ipc not only calculates
        // gradient of the edges wrt. to the squared distance, but also already
        // distributes the results between the two edges.
        // this is why i divide by 2 here. - sign is just because thats how the edges move here
        double expectedBarrierStiffness = barrier * deltaTime * deltaTime / -2.0;

        if(!AssertDouble(expectedBarrierStiffness, g[0].z, "Edge gradient assert")){
            PrintD3(g);
            return false;
        }

        std::cout << "Edge barrier pass\n";
        return true;
    }

    static bool TestMinDistance(const std::unique_ptr<ComputeDispatcher>& dispatcher){

        ComputeBufferManager* bm = dispatcher->GetBufferManager();

        SimulationSettings stepSettings;
        stepSettings.bounds.min = float3(-1,-1,-1);
        stepSettings.bounds.max = float3(1,1,1);

        // minimum boundary should be 0.5
        const std::string POSITIONS = "positionstest1";
        const std::string EDGES = "edgesTest1";

        // vertices
        std::vector<double3> positions;
        double3 a = double3(-0.1, 0, 0);
        double3 b = double3(0, 0, 0);
        positions.push_back(a);
        positions.push_back(b);

        std::vector<edge> edges;
        edges.push_back({0, 1});

        ComputeUtilities::ensureBuffer<double3>(POSITIONS, 2, bm);
        ComputeUtilities::ensureBuffer<edge>(EDGES, 1, bm);

        bm->setData(POSITIONS, positions);
        bm->setData(EDGES, edges);

        double minD = ContactUtility::MinSceneDistance(
            stepSettings, POSITIONS, EDGES, dispatcher.get());

        double expectedD = 0.9;

        if(std::abs(minD - expectedD) > 0.00001){
            std::cout << "min distance for wall-vertex failed\n";
            std::cout << "expected=" << 0.9 <<std::endl;
            std::cout << "actual=" << minD <<std::endl;
            return false;
        }else{
            std::cout << "min distance for wall-vertex pass\n";

        }


        // edges
        positions.clear();
        positions.push_back(double3(-0.5, 0, 0));
        positions.push_back(double3(0.5, 0, 0));
        positions.push_back(double3(0, 0.5, 0.123321));
        positions.push_back(double3(0, -0.5, 0.123321));

        edges.clear();
        edges.push_back({0, 1});
        edges.push_back({2, 3});

        ComputeUtilities::ensureBuffer<double3>(POSITIONS, 4, bm);
        ComputeUtilities::ensureBuffer<edge>(EDGES, 2, bm);

        bm->setData(POSITIONS, positions);
        bm->setData(EDGES, edges);

        minD = ContactUtility::MinSceneDistance(
            stepSettings, POSITIONS, EDGES, dispatcher.get());

        expectedD = 0.123321;

        if(std::abs(minD - expectedD) > 0.00001){
            std::cout << "min distance for edge-edge failed\n";
            std::cout << "expected=" << 0.123321 <<std::endl;
            std::cout << "actual=" << minD <<std::endl;
            return false;
        }else{
            std::cout << "min distance for edge edge pass\n";

        }

        // close vertex
        std::vector<double3> append1;
        append1.push_back(double3(0.9,0,0));
        bm->AppendData(POSITIONS, append1);

        minD = ContactUtility::MinSceneDistance(
            stepSettings, POSITIONS, EDGES, dispatcher.get());

        expectedD = 0.1;

        if(std::abs(minD - expectedD) > 0.00001){
            std::cout << "min distance for min vertex\n";
            std::cout << "expected=" << 0.1 <<std::endl;
            std::cout << "actual=" << minD <<std::endl;
            return false;
        }else{
            std::cout << "min distance min vertex pass\n";

        }

        return true;
    }

static bool TestVertexWallGradient(const std::unique_ptr<ComputeDispatcher>& dispatcher)
{
    
    ComputeBufferManager* bm = dispatcher->GetBufferManager();

    double expectedDistance = 0.00001;
    double barrierEpsilon = 0.01;
    double deltaTime = 0.01;

    SimulationSettings stepSettings;
    stepSettings.bounds.min = float3(-1,-1,-1);
    stepSettings.bounds.max = float3(1,1,1);
    stepSettings.deltaTime = deltaTime;

    std::vector<double3> p = {
        double3(-1 + expectedDistance,0,0)
    };

    std::vector<edge> e = {
        edge(0,0)
    };

        
    auto positions = TestBuffer(dispatcher, p);
    auto edges = TestBuffer(dispatcher, e);

    double minD = ContactUtility::MinSceneDistance(
        stepSettings, positions, edges, dispatcher.get());

    if(!AssertDouble(expectedDistance, minD, "Edge min distance error")){
        return false;
    }

    double expectedBarrierDerivativeScale = barrier_derivative(minD, barrierEpsilon);
    expectedBarrierDerivativeScale *= (deltaTime * deltaTime);


    std::vector<double3> g(p.size());
    auto gradients = TestBuffer(dispatcher, g);

    std::unique_ptr<BvhBuilder> bvhBuilder = std::make_unique<BvhBuilder>(dispatcher.get());
    std::unique_ptr<ContactUtility> contactUtils = std::make_unique<ContactUtility>(dispatcher.get(), bvhBuilder.get());

    contactUtils->BoundaryGradient(
        stepSettings,
        positions, 
        gradients, 
        1.0, 
        barrierEpsilon);

    bm->getData(gradients, g);

    //PrintD3(g);

    // the point is close to the -x wall. gradient is expected to point into the wall, and scaled by dt * dt

    
    double expectedGradient = barrier_derivative(minD, barrierEpsilon) * deltaTime * deltaTime;

    if(!AssertDouble(expectedGradient, g[0].x, "Vertex-wall g assert")){
        std::cout << "gpu gradient[0]\n";
        PrintD3(g);
        return false;
    }

    std::cout << "vertex-wall barrier gradient pass\n";

    return true;
}



    static bool TestDouble3Dot(const std::unique_ptr<ComputeDispatcher>& dispatcher){
        
        constexpr int numElements = 65;

        
        std::vector<double3> inputs1(numElements);
        std::vector<double3> inputs2(numElements);

        // Create predictable test data.
        double expected = 0.0;

        for (int i = 0; i < numElements; ++i)
        {
            inputs1[i] = double3{
                static_cast<double>(i),
                static_cast<double>(i + 1),
                static_cast<double>(i + 2)
            };

            inputs2[i] = double3{
                2.0,
                3.0,
                4.0
            };

            expected +=
                inputs1[i].x * inputs2[i].x +
                inputs1[i].y * inputs2[i].y +
                inputs1[i].z * inputs2[i].z;
        }

        
        auto i1 = TestBuffer(dispatcher, inputs1);
        auto i2 = TestBuffer(dispatcher, inputs2);
        
        
        double actual =
            ComputeUtilities::Double3Dot(
                dispatcher.get(),
                numElements,
                i1,
                i2);

        constexpr double epsilon = 1e-10;

        if (std::abs(actual - expected) > epsilon)
        {
            std::cerr
                << "Double3Dot test FAILED\n"
                << "Expected: " << expected << '\n'
                << "Actual:   " << actual << '\n';

            return false;
        }

        std::cout
            << "Double3Dot test PASSED\n"
            << "Result: " << actual << '\n';

        return true;
    }

    template<typename T>
    [[nodiscard]]
    static std::string TestBuffer(const std::unique_ptr<ComputeDispatcher>& dispatcher, std::vector<T> data){
        ComputeBufferManager* bm = dispatcher->GetBufferManager();

        int numData = data.size();
        std::string bufferName = "autoTestBuffer" + std::to_string(testBufferCount);

        ComputeUtilities::ensureBuffer<T>(bufferName, numData, bm);

        bm->setData(bufferName, data);

        testBufferCount++;

        return bufferName;
    }

    static bool AssertDouble(double expected, double actual, std::string errorMessage = ""){
        if(std::abs(expected - actual) > etol){
            std::cerr << "Assertion error: " << errorMessage << std::endl;
            std::cout << "Expected=" << expected << ", Actual=" << actual << std::endl;
            return false;
        }

        return true;
    }

    static void PrintD3(const std::vector<double3>& values){
        for(int i = 0; i < values.size(); i++){
            std::cout << "[" << i << "]: "  << values[i].x << ", " << values[i].y << ", " << values[i].z << " ";
        }
        std::cout << std::endl;
    }

    static double barrier_second_derivative(
        double d,
        double dhat)
    {
        if (d <= 0.0 || d >= dhat) {
            return 0.0;
        }

        double ratio = dhat / d;

        return (ratio + 2.0) * ratio
            - 2.0 * std::log(d / dhat)
            - 3.0;
    }

    static double barrier_derivative(
        double d,
        double dhat)
    {
        if (d <= 0.0 || d >= dhat) {
            return 0.0;
        }

        return (dhat - d)
            * (2.0 * std::log(d / dhat)
            - dhat / d
            + 1.0);
    }

private:
    static inline int testBufferCount = 0;
    static inline double etol = 1e-10;

    static inline std::string X = "testInputPositions";
    static inline std::string EDGE = "testInputEdges";
};