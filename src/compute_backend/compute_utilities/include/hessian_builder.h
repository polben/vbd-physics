#pragma once

#include "bvh_builder.h"
#include "compute_buffer_manager.h"
#include "compute_dispatcher.h"
#include "compute_utilities.h"
#include "dispatch_config.h"
#include "scalars_math.h"
#include "simulation_settings.h"
#include <string>
#include <vector>




// opengl should handle these in its own column/row representation
// however, memory should match opengl convention here to avoid manually casting the different
// matrices in the shader code

struct alignas(32) dvec3 {
    double x, y, z, _padding;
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

    unsigned int NumInertaHessians(
        const std::string& X
    ){
        return dispatcher->GetBufferManager()->NumElements(X);
    };

    unsigned int NumBoundaryHessians(
        const std::string& X,
        double barrierStiffness
    ){
        // might need more? i think its possible to accuumulate wall hessians into one before the hvp, see shader
        return dispatcher->GetBufferManager()->NumElements(X);
    };

    unsigned int NumSpringHessians(
        const std::string DISTANCES
    ){
        return dispatcher->GetBufferManager()->NumElements(DISTANCES) * 4;
    };
    

    unsigned int NumEdgeCollisionHessians(
        const std::string& X,
        const std::string EDGES,
        double barrierEpsilon
    ){

        ComputeBufferManager* bm = dispatcher->GetBufferManager();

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

            return 0;
        }

        if (!bm->getBufferId(
                PREFIXED_EDGE_COLLISION_COUNTS,
                prefixEdgeCollisionBufferId))
        {
            std::cerr << PREFIXED_EDGE_COLLISION_COUNTS
                      << " does not exist."
                      << std::endl;

            return 0;
        }
        
        if(numEdges <= 0){
            std::cout << "Hessian builder: not enough edges" << std::endl;
            return 0;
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

        return totalHessians;
    };
    
    void BuildHessians(
        const std::string& X,
        const std::string& X0,
        const std::string& MASS,
        const std::string DISTANCES,
        const std::string EDGES,
        double springStiffness,
        double barrierEpsilon,
        double barrierStiffness,
        double deltaTime,
        const SimulationSettings& settings

    ){


        ComputeBufferManager* bm = dispatcher->GetBufferManager();

        unsigned int inertaHessians = NumInertaHessians(X);
        unsigned int springHessians = NumSpringHessians(DISTANCES);
        unsigned int edgeCollisionHessians = NumEdgeCollisionHessians(X, EDGES, barrierEpsilon);
        unsigned int boundaryHessians = NumBoundaryHessians(X, barrierEpsilon);

        ComputeUtilities::ensureBuffer<ihessian>(INDEX_HESSIANS, 
            0 
            + inertaHessians 
            + springHessians
            + edgeCollisionHessians * 2 // * 2 so we dont have to allocate every collision
            + boundaryHessians, bm);


        // inerta hessians
        unsigned int numVertices = bm->NumElements(X);

        DispatchConfig initHessiansConfig(numVertices);
        initHessiansConfig.Buffer(INDEX_HESSIANS);
        initHessiansConfig.Buffer(MASS);
        initHessiansConfig.Uniform("numVertices", (unsigned int)numVertices);
        dispatcher->Dispatch("inerta_h.comp", initHessiansConfig);

        //spring hessians
        unsigned int numSprings = bm->NumElements(DISTANCES);

        DispatchConfig springHessianConfig(numSprings);
        springHessianConfig.Buffer(INDEX_HESSIANS);
        springHessianConfig.Buffer(X);
        springHessianConfig.Buffer(DISTANCES);
        springHessianConfig.Uniform("numSprings", (unsigned int)numSprings);
        springHessianConfig.Uniform("springStiffness", (double)springStiffness);
        springHessianConfig.Uniform("deltaTime", (double)deltaTime);
        springHessianConfig.Uniform("hStart", (unsigned int)inertaHessians);
        dispatcher->Dispatch("spring_h.comp", springHessianConfig);

        // e2e collision hessians
        unsigned int numEdges = bm->NumElements(EDGES);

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
        writeEdgeHessiansConfig.Uniform("hStart", (unsigned int)
            (inertaHessians + springHessians)
        );
        dispatcher->Dispatch("edge_h.comp", writeEdgeHessiansConfig);
    
        // wall boundary hessians
        unsigned int numVerticesBoundary = bm->NumElements(X);

        DispatchConfig boundaryHessiansConfig(numVerticesBoundary);
        boundaryHessiansConfig.Buffer(INDEX_HESSIANS);
        boundaryHessiansConfig.Buffer(X);
        boundaryHessiansConfig.Uniform("numVertices", (unsigned int)numVertices);
        boundaryHessiansConfig.Uniform("barrierEpsilon", (double)barrierEpsilon);
        boundaryHessiansConfig.Uniform("deltaTime", (double)deltaTime);
        boundaryHessiansConfig.Uniform("barrierStiffness", (double)barrierStiffness);
        boundaryHessiansConfig.Uniform("minBounds", (double3)settings.bounds.min);
        boundaryHessiansConfig.Uniform("maxBounds", (double3)settings.bounds.max);
        boundaryHessiansConfig.Uniform("hStart", (unsigned int)
            (inertaHessians + springHessians + edgeCollisionHessians)
        );
        dispatcher->Dispatch("boundary_h.comp", boundaryHessiansConfig);

        totalIHessians = inertaHessians + springHessians + edgeCollisionHessians + boundaryHessians;

        //std::cout << "Total hessian entries=" << totalIHessians << std::endl;
    }

    void HVP(
        const std::string& P,
        const std::string& HP,
        const std::string& DISTANCES
    ){
        ComputeBufferManager* bm = dispatcher->GetBufferManager();


        unsigned int numP = bm->NumElements(P);

        std::string HVP_LOCKS = "hvpLocksHessianBuilder";
        ComputeUtilities::ensureBuffer<unsigned int>(HVP_LOCKS,
            numP, bm);
        
        DispatchConfig resetHPconfig(numP);
        resetHPconfig.Buffer(HVP_LOCKS);
        resetHPconfig.Buffer(HP);
        resetHPconfig.Uniform("numElements", (unsigned int)numP);
        dispatcher->Dispatch("hvp_reset.comp", resetHPconfig);


        // edge-edge collision hvp
        DispatchConfig edgeEdgeHvpConfig(totalIHessians);
        edgeEdgeHvpConfig.Buffer(INDEX_HESSIANS);
        edgeEdgeHvpConfig.Buffer(P);
        edgeEdgeHvpConfig.Buffer(HP);
        edgeEdgeHvpConfig.Buffer(HVP_LOCKS);
        edgeEdgeHvpConfig.Uniform("numIHessians", (unsigned int)totalIHessians);
        dispatcher->Dispatch("ihvp.comp", edgeEdgeHvpConfig);
        
        
    }

private:
    const std::string INDEX_HESSIANS = "vertexHessiansHessianBilder";
    const std::string EDGE_COLLISION_COUNTS = "edgeCollisionCountsHB";
    const std::string PREFIXED_EDGE_COLLISION_COUNTS = "prefixedEdgeCollisionCountsHB";

    unsigned int totalIHessians = 0;

private:
    ComputeDispatcher* dispatcher;
    BvhBuilder* bvhBuilder;

};