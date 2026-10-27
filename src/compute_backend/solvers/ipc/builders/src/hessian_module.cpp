#include "hessian_module.h"
#include "compute_buffer_manager.h"
#include "compute_utilities.h"
#include "dispatch_config.h"
#include "double_math.h"
#include "ipc_second_derivatives.h"
#include "ipc_solver.h"
#include "ipc_utils.h"
#include "logging.h"
#include "simulation_settings.h"
#include "solver_module.h"
#include <unordered_set>
#include <vector>

HessianModule::HessianModule(IpcSolver* ipcSolver) : IpcModule(ipcSolver){
}

int HessianModule::GpuHessians(const SimulationSettings& stepSettings){

    startComputeDuration();

    unsigned int numnodes = BufferManager()->NumElements(Utils()->GetX());
    unsigned int numsprings = BufferManager()->NumElements(ipcSolver->DISTANCE);
    unsigned int numtets = BufferManager()->NumElements(ipcSolver->TETRAS);
    unsigned int numgrabs = BufferManager()->NumElements(ipcSolver->GRAB_CONSTRAINTS);

    struct hessiantype
    {
        unsigned int offset;
        unsigned int count;
    };

    hessiantype hessianTypes[] = {
        {0, numnodes * 1},        // 0: Nodal hessians (dmat3x1x1)
        {0, numgrabs * 1},        // 0: Grab hessians (dmat3x1x1)
        {0, SimulationSettings::doSprings ? numsprings * 4 : 0},      // 1: Spring elements (dmat3x2x2)
        {0, SimulationSettings::doVolume ? numtets * 16 : 0},         // 2: Volume elements  (dmat3x4x4)
    };

    // Calculate exclusive prefix sums and total buffer size
    unsigned int total = 0;

    for (auto& p : hessianTypes)
    {
        p.offset = total;
        total += p.count;
    }

    ComputeUtilities::ensureBuffer<idmat3>(GrabTmpHessian(), total, BufferManager());

    std::string kHESSIAN_HASHES = "hessianIndexHash";
    ComputeUtilities::ensureBuffer<unsigned int>(kHESSIAN_HASHES, total, BufferManager());


    // nodal hessians, constraints influencing 1 vertex
    if(numnodes > 0){
        DispatchConfig nodalHessianConfig(numnodes);
        nodalHessianConfig.Buffer(ipcSolver->POSITION);
        nodalHessianConfig.Buffer(Utils()->GetX());
        nodalHessianConfig.Buffer(ipcSolver->GetIpcUtils()->GetM());
        nodalHessianConfig.Buffer(ipcSolver->VELOCITY);
        nodalHessianConfig.Buffer(GrabTmpHessian());
        nodalHessianConfig.Buffer(kHESSIAN_HASHES);
        nodalHessianConfig.Uniform("numnodes", numnodes);
        nodalHessianConfig.Uniform("deltatime", (double)stepSettings.deltaTime);
        nodalHessianConfig.Uniform("groundheight", (double)stepSettings.groundHeight);
        nodalHessianConfig.Uniform("groundstf", (double)stepSettings.groundStiffness);
        nodalHessianConfig.Uniform("idxstart", (unsigned int)hessianTypes[0].offset);
        nodalHessianConfig.Uniform("doinerta", (unsigned int)(SimulationSettings::doInerta ? 1 : 0));
        nodalHessianConfig.Uniform("dogroundfield", (unsigned int)(SimulationSettings::doGroundField ? 1 : 0));
        Dispatcher()->Dispatch("hessian_nodal.comp", nodalHessianConfig);
    }

    
    if(numgrabs > 0){
        DispatchConfig grabHessianConfig(numgrabs);
        grabHessianConfig.Buffer(Utils()->GetX());
        grabHessianConfig.Buffer(ipcSolver->GrabConstraintsBuffer());
        grabHessianConfig.Buffer(GrabTmpHessian());
        grabHessianConfig.Buffer(kHESSIAN_HASHES);
        grabHessianConfig.Uniform("numgrabs", numgrabs);
        grabHessianConfig.Uniform("deltatime", stepSettings.deltaTime);
        grabHessianConfig.Uniform("grabstiffness", stepSettings.grabstiffness);
        grabHessianConfig.Uniform("idxstart", hessianTypes[1].offset);
        Dispatcher()->Dispatch("hessian_grab.comp", grabHessianConfig);
    }

    if(SimulationSettings::doSprings && numsprings > 0){
        DispatchConfig springHessianConfig(numsprings);
        springHessianConfig.Buffer(Utils()->GetX()); //x
        springHessianConfig.Buffer(ipcSolver->DISTANCE); // springs
        springHessianConfig.Buffer(GrabTmpHessian());
        springHessianConfig.Buffer(kHESSIAN_HASHES);
        springHessianConfig.Uniform("numsprings", (unsigned int)numsprings);
        springHessianConfig.Uniform("deltatime", (double)stepSettings.deltaTime);
        springHessianConfig.Uniform("springstiffness", (double)stepSettings.springStiffness);
        springHessianConfig.Uniform("idxstart", (unsigned int)hessianTypes[2].offset);
        Dispatcher()->Dispatch("hessian_spring.comp", springHessianConfig);
    }
    
    if(SimulationSettings::doVolume && numtets > 0){
        DispatchConfig tetrahedralGradientConfig(numtets);
        tetrahedralGradientConfig.Buffer(Utils()->GetX()); //x
        tetrahedralGradientConfig.Buffer(ipcSolver->TETRAS); // tetrahedra
        tetrahedralGradientConfig.Buffer(GrabTmpHessian());
        tetrahedralGradientConfig.Buffer(kHESSIAN_HASHES);
        tetrahedralGradientConfig.Uniform("numtets", (unsigned int)numtets);
        tetrahedralGradientConfig.Uniform("deltatime", (double)stepSettings.deltaTime);
        tetrahedralGradientConfig.Uniform("volumestiffness", (double)stepSettings.volumeStiffness);
        tetrahedralGradientConfig.Uniform("volumebarrierepsilon", (double)stepSettings.volumebarrierepsilon);
        tetrahedralGradientConfig.Uniform("volumebarrierstiffness", (double)stepSettings.volumebarriersiffness);
        tetrahedralGradientConfig.Uniform("idxstart", (unsigned int)hessianTypes[3].offset);
        Dispatcher()->Dispatch("hessian_tetrahedral.comp", tetrahedralGradientConfig);
    }

    
    ContractHessians(kTMP_HESSIAN, kHESSIAN_HASHES, kCOMPACT_HESSIANS);

    /*std::vector<idmat3> compHess;
    BufferManager()->getData(kCOMPACT_HESSIANS, compHess);

    for(const auto& imat : compHess){
        if(imat.r != imat.c){ // non-diagonal contribution
            if(
                imat.m.c0.x != 0.0 ||
                imat.m.c0.y != 0.0 ||
                imat.m.c0.z != 0.0 ||
            
                imat.m.c1.x != 0.0 ||
                imat.m.c1.y != 0.0 ||
                imat.m.c1.z != 0.0 ||

                imat.m.c2.x != 0.0 ||
                imat.m.c2.y != 0.0 ||
                imat.m.c2.z != 0.0

            ){
                LOG_WARN() << "Nonzero nondiagonal hessian entry";
            }
        }
    }*/

    LOG_DEBUG_THROTTLE(5000) << "[HessianBuilder::BuildHessians] constructionHessians=" << total;
    LOG_DEBUG_THROTTLE(5000) << "[HessianBuilder::BuildHessians] compactHessians=" << BufferManager()->NumElements(kCOMPACT_HESSIANS);

    endComputeDuration();

    return total;

}

void HessianModule::ContractHessians(std::string& SRC_HESSIANS, std::string& SRC_HESSIAN_HASHES, const std::string& DST_HESSIANS){
    
    std::string RANGES;
    std::string PERMUTATION;
    int numRanges;
    ComputeUtilities::RangeContraction(SRC_HESSIAN_HASHES, &RANGES, &numRanges, Dispatcher(), &PERMUTATION);

    ComputeUtilities::ensureBuffer<idmat3>(kCOMPACT_HESSIANS, numRanges, BufferManager());
    
    
    int numHessiansSrc = BufferManager()->NumElements(SRC_HESSIANS);
    int numOrdering = BufferManager()->NumElements(PERMUTATION);
    int numHessiansDst = BufferManager()->NumElements(DST_HESSIANS);
    
    if(numHessiansSrc != numOrdering){
        LOG_ERROR() << "Contract hessians: numOrdering=" << numOrdering << ", numHessiansSrc=" << numHessiansSrc;
        return;
    }

    if(numRanges > numHessiansSrc){
        LOG_ERROR() << "Contract hessians invalid parameters: Ranges";
        return;
    }


    DispatchConfig hessianContractionConfig(numRanges);
    hessianContractionConfig.Buffer(SRC_HESSIANS);
    hessianContractionConfig.Buffer(PERMUTATION);
    hessianContractionConfig.Buffer(RANGES);
    hessianContractionConfig.Buffer(DST_HESSIANS);
    hessianContractionConfig.Uniform("numRanges", (unsigned int)numRanges);
    hessianContractionConfig.Uniform("maxSrcHessians", (unsigned int)numHessiansSrc);
    Dispatcher()->Dispatch("hessian_contract.comp", hessianContractionConfig);
}




int HessianModule::CpuHessians(const SimulationSettings& stepSettings){
    
    startComputeDuration();
    
    int numElements = BufferManager()->NumElements(Utils()->GetX());

    std::vector<dvec3> currentPositions;
    std::vector<dvec3> initialPositions;
    std::vector<dvec3> currentVelocities;
    std::vector<double> masses;
    std::vector<spring> springs;
    std::vector<tetrahedron> tetras;
    std::vector<grabconstraint> grabs;

    BufferManager()->getData(ipcSolver->GetIpcUtils()->GetX(), currentPositions);
    BufferManager()->getData(ipcSolver->GetIpcUtils()->GetM(), masses);
    BufferManager()->getData(ipcSolver->POSITION, initialPositions);
    BufferManager()->getData(ipcSolver->VELOCITY, currentVelocities);
    BufferManager()->getData(ipcSolver->DISTANCE, springs);
    BufferManager()->getData(ipcSolver->TETRAS, tetras);
    BufferManager()->getData(ipcSolver->GRAB_CONSTRAINTS, grabs);


    unsigned int numnodes = BufferManager()->NumElements(Utils()->GetX());
    unsigned int numsprings = BufferManager()->NumElements(ipcSolver->DISTANCE);
    unsigned int numtets = BufferManager()->NumElements(ipcSolver->TETRAS);
    unsigned int numgrabs = BufferManager()->NumElements(ipcSolver->GRAB_CONSTRAINTS);

    struct hessiantype
    {
        unsigned int offset;
        unsigned int count;
    };

    hessiantype hessianTypes[] = {
        {0, numnodes * 1},        // 0: Nodal hessians (dmat3x1x1)
        {0, numgrabs * 1},        // 0: Grab hessians (dmat3x1x1)
        {0, SimulationSettings::doSprings ? numsprings * 4 : 0},      // 1: Spring elements (dmat3x2x2)
        {0, SimulationSettings::doVolume ? numtets * 16 : 0},         // 2: Volume elements  (dmat3x4x4)
    };

    // Calculate exclusive prefix sums and total buffer size
    unsigned int total = 0;

    for (auto& p : hessianTypes)
    {
        p.offset = total;
        total += p.count;
    }

    std::vector<idmat3> hessians(total, idmat3());

    dmat3 zero = dmat3(dvec3::zero, dvec3::zero, dvec3::zero);

    // nodal hessians, constraints influencing 1 vertex
    for(int i = 0; i < numnodes; i++){
        dvec3 x = currentPositions[i];
        dvec3 x0 = initialPositions[i];
        dvec3 v0 = currentVelocities[i];
        double mass = masses[i];

        dmat3 inertaHessian = zero;
        if(SimulationSettings::doInerta){
            inertaHessian = SharedMath::inerta_hessian(mass)
                * 1.0;
        }

        dmat3 groundHessian = zero;
        if(SimulationSettings::doGroundField){
            groundHessian = SharedMath::ground_field_hessian(x, stepSettings.groundHeight, stepSettings.groundStiffness)
                * stepSettings.deltaTime * stepSettings.deltaTime;
        }

        idmat3 Hnode;
        Hnode.m = inertaHessian + groundHessian;
        Hnode.r = i;
        Hnode.c = i;

        hessians[hessianTypes[0].offset + i * 1 + 0] = Hnode;

    }

    for(int i = 0; i < numgrabs; i++){
        const auto& grab = grabs[i];

        dvec3 currentPos = currentPositions[grab.targetIndex];

        dmat3 grabHessian = SharedMath::grab_potential_second_derivative(stepSettings.grabstiffness)
            * stepSettings.deltaTime * stepSettings.deltaTime;


        idmat3 Hgrab;
        Hgrab.m = grabHessian;
        Hgrab.r = grab.targetIndex;
        Hgrab.c = grab.targetIndex;
        hessians[hessianTypes[1].offset + i * 1 + 0] = Hgrab;

    }


    if(SimulationSettings::doSprings){
        for(int i = 0; i < numsprings; i++){
            const auto& spring = springs[i];
            dvec3 s0 = currentPositions[spring.a];
            dvec3 s1 = currentPositions[spring.b];

            dmat3x2x2 springHessian = SharedMath::spring_hessian(s0, s1, spring.dist, stepSettings.springStiffness);

            idmat3 Hs00;
            Hs00.m = springHessian.m00 * stepSettings.deltaTime * stepSettings.deltaTime;
            Hs00.r = spring.a;
            Hs00.c = spring.a;

            idmat3 Hs01;
            Hs01.m = springHessian.m01 * stepSettings.deltaTime * stepSettings.deltaTime;
            Hs01.r = spring.a;
            Hs01.c = spring.b;

            idmat3 Hs10;
            Hs10.m = springHessian.m10 * stepSettings.deltaTime * stepSettings.deltaTime;
            Hs10.r = spring.b;
            Hs10.c = spring.a;

            idmat3 Hs11;
            Hs11.m = springHessian.m11 * stepSettings.deltaTime * stepSettings.deltaTime;
            Hs11.r = spring.b;
            Hs11.c = spring.b;


            hessians[hessianTypes[2].offset + i * 4 + 0] = Hs00;
            hessians[hessianTypes[2].offset + i * 4 + 1] = Hs01;
            hessians[hessianTypes[2].offset + i * 4 + 2] = Hs10;
            hessians[hessianTypes[2].offset + i * 4 + 3] = Hs11;
        }
    }
    
    if(SimulationSettings::doVolume){
        for(int i = 0; i < numtets; i++){
            const auto& tet = tetras[i];

            dvec3 v0 = currentPositions[tet.v0];
            dvec3 v1 = currentPositions[tet.v1];
            dvec3 v2 = currentPositions[tet.v2];
            dvec3 v3 = currentPositions[tet.v3];
            double Vrest = tet.restVolume;

            dmat3x4x4 volumeHessian = SharedMath::volume_potential_second_derivative(v0, v1, v2, v3, Vrest, stepSettings.volumeStiffness);
            dmat3x4x4 volumeBarrierHessian = SharedMath::volume_barrier_potential_second_derivative(v0, v1, v2, v3, stepSettings.volumebarrierepsilon, stepSettings.volumebarriersiffness);

            // row 1
            idmat3 iHvol00, iHvol01, iHvol02, iHvol03;

            iHvol00.m = (volumeBarrierHessian.m00 + volumeHessian.m00) * stepSettings.deltaTime * stepSettings.deltaTime;
            iHvol00.r = tet.v0;
            iHvol00.c = tet.v0;

            iHvol01.m = (volumeBarrierHessian.m01 + volumeHessian.m01) * stepSettings.deltaTime * stepSettings.deltaTime;
            iHvol01.r = tet.v0;
            iHvol01.c = tet.v1;

            iHvol02.m = (volumeBarrierHessian.m02 + volumeHessian.m02) * stepSettings.deltaTime * stepSettings.deltaTime;
            iHvol02.r = tet.v0;
            iHvol02.c = tet.v2;

            iHvol03.m = (volumeBarrierHessian.m03 + volumeHessian.m03) * stepSettings.deltaTime * stepSettings.deltaTime;
            iHvol03.r = tet.v0;
            iHvol03.c = tet.v3;

            // row 2

            idmat3 iHvol10, iHvol11, iHvol12, iHvol13;

            iHvol10.m = (volumeBarrierHessian.m10 + volumeHessian.m10) * stepSettings.deltaTime * stepSettings.deltaTime;
            iHvol10.r = tet.v1;
            iHvol10.c = tet.v0;

            iHvol11.m = (volumeBarrierHessian.m11 + volumeHessian.m11) * stepSettings.deltaTime * stepSettings.deltaTime;
            iHvol11.r = tet.v1;
            iHvol11.c = tet.v1;

            iHvol12.m = (volumeBarrierHessian.m12 + volumeHessian.m12) * stepSettings.deltaTime * stepSettings.deltaTime;
            iHvol12.r = tet.v1;
            iHvol12.c = tet.v2;

            iHvol13.m = (volumeBarrierHessian.m13 + volumeHessian.m13) * stepSettings.deltaTime * stepSettings.deltaTime;
            iHvol13.r = tet.v1;
            iHvol13.c = tet.v3;

            // row 3

            idmat3 iHvol20, iHvol21, iHvol22, iHvol23;

            iHvol20.m = (volumeBarrierHessian.m20 + volumeHessian.m20) * stepSettings.deltaTime * stepSettings.deltaTime;
            iHvol20.r = tet.v2;
            iHvol20.c = tet.v0;

            iHvol21.m = (volumeBarrierHessian.m21 + volumeHessian.m21) * stepSettings.deltaTime * stepSettings.deltaTime;
            iHvol21.r = tet.v2;
            iHvol21.c = tet.v1;

            iHvol22.m = (volumeBarrierHessian.m22 + volumeHessian.m22) * stepSettings.deltaTime * stepSettings.deltaTime;
            iHvol22.r = tet.v2;
            iHvol22.c = tet.v2;

            iHvol23.m = (volumeBarrierHessian.m23 + volumeHessian.m23) * stepSettings.deltaTime * stepSettings.deltaTime;
            iHvol23.r = tet.v2;
            iHvol23.c = tet.v3;

            // row 4
            
            idmat3 iHvol30, iHvol31, iHvol32, iHvol33;

            iHvol30.m = (volumeBarrierHessian.m30 + volumeHessian.m30) * stepSettings.deltaTime * stepSettings.deltaTime;
            iHvol30.r = tet.v3;
            iHvol30.c = tet.v0;

            iHvol31.m = (volumeBarrierHessian.m31 + volumeHessian.m31) * stepSettings.deltaTime * stepSettings.deltaTime;
            iHvol31.r = tet.v3;
            iHvol31.c = tet.v1;

            iHvol32.m = (volumeBarrierHessian.m32 + volumeHessian.m32) * stepSettings.deltaTime * stepSettings.deltaTime;
            iHvol32.r = tet.v3;
            iHvol32.c = tet.v2;

            iHvol33.m = (volumeBarrierHessian.m33 + volumeHessian.m33) * stepSettings.deltaTime * stepSettings.deltaTime;
            iHvol33.r = tet.v3;
            iHvol33.c = tet.v3;



            hessians[hessianTypes[3].offset + i * 16 + 0] = iHvol00;
            hessians[hessianTypes[3].offset + i * 16 + 1] = iHvol01;
            hessians[hessianTypes[3].offset + i * 16 + 2] = iHvol02;
            hessians[hessianTypes[3].offset + i * 16 + 3] = iHvol03;

            hessians[hessianTypes[3].offset + i * 16 + 4] = iHvol10;
            hessians[hessianTypes[3].offset + i * 16 + 5] = iHvol11;
            hessians[hessianTypes[3].offset + i * 16 + 6] = iHvol12;
            hessians[hessianTypes[3].offset + i * 16 + 7] = iHvol13;

            hessians[hessianTypes[3].offset + i * 16 + 8] =  iHvol20;
            hessians[hessianTypes[3].offset + i * 16 + 9] =  iHvol21;
            hessians[hessianTypes[3].offset + i * 16 + 10] = iHvol22;
            hessians[hessianTypes[3].offset + i * 16 + 11] = iHvol23;

            hessians[hessianTypes[3].offset + i * 16 + 12] = iHvol30;
            hessians[hessianTypes[3].offset + i * 16 + 13] = iHvol31;
            hessians[hessianTypes[3].offset + i * 16 + 14] = iHvol32;
            hessians[hessianTypes[3].offset + i * 16 + 15] = iHvol33;
            
        }
    }

    ComputeUtilities::ensureBuffer<idmat3>(GrabTmpHessian(), total, BufferManager());
    BufferManager()->setData(GrabTmpHessian(), hessians);
    ComputeUtilities::ensureBuffer<idmat3>(GrabCompactHessian(), total, BufferManager());
    BufferManager()->setData(GrabCompactHessian(), hessians);
    
    endComputeDuration();

    return total;
}


void HessianModule::GpuInverseDiagonal(int numNodes, std::string COMPACT_HESSIANS){

    int numCompactHessians = BufferManager()->NumElements(COMPACT_HESSIANS);
    ComputeUtilities::ensureBuffer<dmat3>(kINVERSE_DIAGONAL, numNodes, BufferManager());

    DispatchConfig invDiagConfig(numCompactHessians);
    invDiagConfig.Buffer(COMPACT_HESSIANS);
    invDiagConfig.Buffer(kINVERSE_DIAGONAL);
    invDiagConfig.Uniform("numcompacthessians", (unsigned int)numCompactHessians);
    Dispatcher()->Dispatch("hessian_inverse_diagonal.comp", invDiagConfig);
}


void HessianModule::CpuInverseDiagonal(int numNodes, std::string COMPACT_HESSIANS){

    int numHessians = BufferManager()->NumElements(COMPACT_HESSIANS);

    std::vector<idmat3> hessians;
    BufferManager()->getData(COMPACT_HESSIANS, hessians);

    std::vector<dmat3> inverseDiagonal(numNodes, dmat3::identity);
    std::vector<bool> writtenMatrices(numNodes, false);

    std::unordered_set<std::uint64_t> matrixKeys;


    for(int i = 0; i < numHessians; i++){
        const auto& ihessian = hessians[i];

        const std::uint64_t key =
            (static_cast<std::uint64_t>(ihessian.r) << 32) |
            static_cast<std::uint64_t>(ihessian.c);

        if (!matrixKeys.insert(key).second) {
            LOG_ERROR()
                << "[HessianModule::CpuInverseDiagonal] "
                << "Duplicate matrix entry (" << ihessian.r << ", " << ihessian.c << ")";
            return;
        }



        if(ihessian.r == ihessian.c){
            dmat3 diagonal = ihessian.m;

            double det = dmat3::determinant(diagonal);

            if(!std::isfinite(det) || std::abs(det) <= 1e-12 || !dmat3::isPD(diagonal)){
                LOG_ERROR() << "[HessianModule::CpuInverseDiagonal] non invertable diagonal";
                inverseDiagonal[ihessian.r] = dmat3::identity;
            }else{

                dmat3 invDiagonal = dmat3::dmat3inverse(diagonal);

                if(!dmat3::isFinite(invDiagonal)){
                    LOG_ERROR() << "[HessianModule::CpuInverseDiagonal] inverse is not finite";
                    inverseDiagonal[ihessian.r] = dmat3::identity;

                }else{
                    inverseDiagonal[ihessian.r] = invDiagonal;
                }

            }

            writtenMatrices[ihessian.r] = true;
        }
    }

    for(int i = 0; i < writtenMatrices.size(); i++){
        const bool written = writtenMatrices[i];

        if(!written){
            LOG_ERROR() << "[HessianModule::CpuInverseDiagonal] no diagonal hessian written at " << i;
        }
    }
    

    ComputeUtilities::ensureBuffer<dmat3>(kINVERSE_DIAGONAL, numNodes, BufferManager());
    BufferManager()->setData(kINVERSE_DIAGONAL, inverseDiagonal);

}