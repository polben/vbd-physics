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


struct d3mat{
    dvec3 c0;
    dvec3 c1;
    dvec3 c2;
};

struct ihessian{
    d3mat m;
    unsigned int src;
    unsigned int dst;
    unsigned int _pad1;
    unsigned int _pad2;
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
        double barrierStiffness,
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


        // edge collision hessians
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
    
        
        ComputeUtilities::PrefixScan(
            EDGE_COLLISION_COUNTS, 
            PREFIXED_EDGE_COLLISION_COUNTS, 
            (int)numEdges, 
            (int)1, 
            dispatcher);

        GLuint edgeCollisionBufferId = 0;
        GLuint prefixEdgeCollisionBufferId = 0;

        if (!bm->getBufferId(
                EDGE_COLLISION_COUNTS,
                edgeCollisionBufferId))
        {
            std::cerr << EDGE_COLLISION_COUNTS
                      << " does not exist."
                      << std::endl;

            return;
        }

        if (!bm->getBufferId(
                PREFIXED_EDGE_COLLISION_COUNTS,
                prefixEdgeCollisionBufferId))
        {
            std::cerr << PREFIXED_EDGE_COLLISION_COUNTS
                      << " does not exist."
                      << std::endl;

            return;
        }
        
        if(numEdges <= 0){
            std::cout << "Hessian builder: not enough edges" << std::endl;
            return;
        }

        unsigned int lastEdgeCC = 0;
        unsigned int lastEdgePR = 0;

        glBindBuffer(
            GL_SHADER_STORAGE_BUFFER,
            edgeCollisionBufferId);

        glGetBufferSubData(
            GL_SHADER_STORAGE_BUFFER,
            sizeof(unsigned int) * (numEdges - 1),
            sizeof(unsigned int),
            &lastEdgeCC);

        glBindBuffer(
            GL_SHADER_STORAGE_BUFFER,
            prefixEdgeCollisionBufferId);

        glGetBufferSubData(
            GL_SHADER_STORAGE_BUFFER,
            sizeof(unsigned int) * (numEdges - 1),
            sizeof(unsigned int),
            &lastEdgePR);

        glBindBuffer(GL_SHADER_STORAGE_BUFFER, 0);

        unsigned int totalCollisions = lastEdgeCC + lastEdgePR;
        unsigned int totalHessians = totalCollisions * 16;

        ComputeUtilities::ensureBuffer<ihessian>(INDEX_HESSIANS, 
            totalHessians, bm);
        
        DispatchConfig writeEdgeHessiansConfig(numEdges);
        writeEdgeHessiansConfig.Buffer(X);
        writeEdgeHessiansConfig.Buffer(EDGES);
        writeEdgeHessiansConfig.Buffer(bvhBuilder->GetEdgeTreeNodes());
        writeEdgeHessiansConfig.Buffer(bvhBuilder->GetEdgeTreeDABs());
        writeEdgeHessiansConfig.Buffer(INDEX_HESSIANS);
        writeEdgeHessiansConfig.Buffer(PREFIXED_EDGE_COLLISION_COUNTS);
        writeEdgeHessiansConfig.Uniform("numEdges", (unsigned int)numEdges);
        writeEdgeHessiansConfig.Uniform("barrierEpsilon", (double)barrierEpsilon);
        writeEdgeHessiansConfig.Uniform("barrierStiffness", (double)barrierStiffness);
        writeEdgeHessiansConfig.Uniform("deltaTime", (double)deltaTime);
        dispatcher->Dispatch("edge_h.comp", writeEdgeHessiansConfig);
    
        lastTotalCollisions = totalCollisions;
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
        

        // edge-edge collision hvp
        DispatchConfig edgeEdgeHvpConfig(lastTotalCollisions * 16);
        edgeEdgeHvpConfig.Buffer(INDEX_HESSIANS);
        edgeEdgeHvpConfig.Buffer(P);
        edgeEdgeHvpConfig.Buffer(HP);
        edgeEdgeHvpConfig.Buffer(HVP_LOCKS);
        edgeEdgeHvpConfig.Uniform("numIHessians", (unsigned int)(lastTotalCollisions * 16));
        dispatcher->Dispatch("ihvp.comp", edgeEdgeHvpConfig);
        
        
    }

private:
    const std::string HLOCKS = "hessianLocksHessianBuilder";
    const std::string INERTA_HESSIANS = "inertaHessiansHessianBuilder";
    const std::string SPRING_HESSIANS = "springHessiansHessianBuilder";
    const std::string EDGE_HESSIANS = "edgeHessiansHessianBuilder";

    const std::string INDEX_HESSIANS = "vertexHessiansHessianBilder";
    const std::string EDGE_COLLISION_COUNTS = "edgeCollisionCountsHB";
    const std::string PREFIXED_EDGE_COLLISION_COUNTS = "prefixedEdgeCollisionCountsHB";

    unsigned int lastTotalCollisions = 0;

private:
    ComputeDispatcher* dispatcher;
    BvhBuilder* bvhBuilder;

};