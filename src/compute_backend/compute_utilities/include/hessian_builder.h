#pragma once

#include "bvh_builder.h"
#include "compute_buffer_manager.h"
#include "compute_dispatcher.h"
#include "compute_utilities.h"
#include "dispatch_config.h"
#include <string>
#include <vector>




// opengl should handle these in its own column/row representation
// however, memory should match opengl convention here to avoid manually casting the different
// matrices in the shader code

struct alignas(32) dvec3 {
    double x, y, z, _padding;
};

struct vhessian {
    dvec3 c0;
    dvec3 c1;
    dvec3 c2;


    void print(){
        std::cout << "[" << c0.x << ", " << c0.y << ", " << c0.z << ", " << c0._padding << "]" << std::endl;
        std::cout << "[" << c1.x << ", " << c1.y << ", " << c1.z << ", " << c1._padding << "]" << std::endl;
        std::cout << "[" << c2.x << ", " << c2.y << ", " << c2.z << ", " << c2._padding << "]" << std::endl;
    }
};

struct shessian {
    vhessian Haa;
    vhessian Hab;
    vhessian Hba;
    vhessian Hbb;
};

struct ihessian{
    int src;
    int dst;
};

class HessianBuilder{

public:
    HessianBuilder(ComputeDispatcher* dispatcher, BvhBuilder* bvhBuilder){
        this->dispatcher = dispatcher;
        this->bvhBuilder = bvhBuilder;
    }

    void BuildHessians(
        const std::string& X,
        const std::string& X0,
        const std::string& MASS,
        const std::string DISTANCES,
        const std::string EDGES,
        double springStiffness,
        double barrierEpsilon,
        double deltaTime

    ){
        /*static_assert(sizeof(dvec3)    == 32);
        static_assert(sizeof(vhessian)  == 96);
        static_assert(sizeof(shessian)  == 192);*/


        ComputeBufferManager* bm = dispatcher->GetBufferManager();


        // inerta hessians
        unsigned int numVertices = bm->NumElements(X);
        ComputeUtilities::ensureBuffer<vhessian>(INERTA_HESSIANS, numVertices, bm);

        DispatchConfig initHessiansConfig(numVertices);
        initHessiansConfig.Buffer(INERTA_HESSIANS);
        initHessiansConfig.Buffer(MASS);
        initHessiansConfig.Uniform("numVertices", (unsigned int)numVertices);
        dispatcher->Dispatch("inerta_h.comp", initHessiansConfig);

        //spring hessians
        unsigned int numSprings = bm->NumElements(DISTANCES);
        ComputeUtilities::ensureBuffer<shessian>(SPRING_HESSIANS, numSprings, bm);

        DispatchConfig springHessianConfig(numSprings);
        springHessianConfig.Buffer(SPRING_HESSIANS);
        springHessianConfig.Buffer(X);
        springHessianConfig.Buffer(DISTANCES);
        springHessianConfig.Uniform("numSprings", (unsigned int)numSprings);
        springHessianConfig.Uniform("springStiffness", (double)springStiffness);
        springHessianConfig.Uniform("deltaTime", (double)deltaTime);
        dispatcher->Dispatch("spring_h.comp", springHessianConfig);


        unsigned int numEdges = bm->NumElements(EDGES);
        ComputeUtilities::ensureBuffer<unsigned int>(EDGE_COLLISION_COUNTS, numEdges, bm);
        ComputeUtilities::ensureBuffer<unsigned int>(PREFIXED_EDGE_COLLISION_COUNTS, numEdges, bm);

        DispatchConfig edgeCountResetConfig(numEdges);
        edgeCountResetConfig.Buffer(EDGE_COLLISION_COUNTS);
        edgeCountResetConfig.Uniform("numEdges", (unsigned int)numEdges);
        dispatcher->Dispatch("reset_edge_counts.comp", edgeCountResetConfig);

        DispatchConfig countEdgeBarrierInfluencesConfig(numEdges);
        countEdgeBarrierInfluencesConfig.Buffer(X);
        countEdgeBarrierInfluencesConfig.Buffer(EDGES);
        countEdgeBarrierInfluencesConfig.Buffer(bvhBuilder->GetEdgeTreeNodes());
        countEdgeBarrierInfluencesConfig.Buffer(bvhBuilder->GetEdgeTreeDABs());
        countEdgeBarrierInfluencesConfig.Buffer(EDGE_COLLISION_COUNTS);
        countEdgeBarrierInfluencesConfig.Uniform("numEdges", (unsigned int)numEdges);
        countEdgeBarrierInfluencesConfig.Uniform("barrierEpsilon", (double)barrierEpsilon);
        dispatcher->Dispatch("count_edge_barrier_influences.comp", countEdgeBarrierInfluencesConfig);
    
        std::vector<unsigned int> data;
        for(int i = 0; i < 36; i++){
            data.push_back(1);
        }
        bm->setData(EDGE_COLLISION_COUNTS, data);

        ComputeUtilities::PrefixScan(
            EDGE_COLLISION_COUNTS, 
            PREFIXED_EDGE_COLLISION_COUNTS, 
            (int)36, 
            (int)1, 
            dispatcher);

        std::vector<unsigned int> edgeCollisions;
        bm->getData(EDGE_COLLISION_COUNTS, edgeCollisions);
        

        for(int i = 0;i < 36; i++){
            std::cout << edgeCollisions[i] << " ";
        }
        std::cout << std::endl;
    
    }

    void HVP(
        const std::string& P,
        const std::string& HP,
        const std::string& DISTANCES
    ){
        ComputeBufferManager* bm = dispatcher->GetBufferManager();

        // inerta hvp
        unsigned int numP = bm->NumElements(P);

        DispatchConfig inertaHessiansConfig(numP);
        inertaHessiansConfig.Buffer(INERTA_HESSIANS);
        inertaHessiansConfig.Buffer(P);
        inertaHessiansConfig.Buffer(HP);
        inertaHessiansConfig.Uniform("numDirections", (unsigned int)numP);
        dispatcher->Dispatch("inerta_hp.comp", inertaHessiansConfig);
        
        
        // spring hvp
        std::string HVP_LOCKS = "hvpLocksHessianBuilder";
        ComputeUtilities::ensureBuffer<unsigned int>(HVP_LOCKS, numP, bm);
        
        DispatchConfig lockConfig(numP);
        lockConfig.Buffer(HVP_LOCKS);
        lockConfig.Uniform("numElements", (int)numP);
        dispatcher->Dispatch("lock_reset.comp", lockConfig);


        unsigned int numSprings = bm->NumElements(SPRING_HESSIANS);
        DispatchConfig springHVPConfig(numSprings);
        springHVPConfig.Buffer(SPRING_HESSIANS);
        springHVPConfig.Buffer(DISTANCES);
        springHVPConfig.Buffer(P);
        springHVPConfig.Buffer(HP);
        springHVPConfig.Buffer(HVP_LOCKS);
        springHVPConfig.Uniform("numSprings", (unsigned int)numSprings);
        dispatcher->Dispatch("spring_hp.comp", springHVPConfig);
        

        
    }

private:
    const std::string HLOCKS = "hessianLocksHessianBuilder";
    const std::string INERTA_HESSIANS = "inertaHessiansHessianBuilder";
    const std::string SPRING_HESSIANS = "springHessiansHessianBuilder";
    const std::string EDGE_HESSIANS = "edgeHessiansHessianBuilder";

    const std::string VERTEX_HESSIANS = "vertexHessiansHessianBilder";
    const std::string EDGE_COLLISION_COUNTS = "edgeCollisionCountsHB";
    const std::string PREFIXED_EDGE_COLLISION_COUNTS = "edgeCollisionCountsHB";


private:
    ComputeDispatcher* dispatcher;
    BvhBuilder* bvhBuilder;

};