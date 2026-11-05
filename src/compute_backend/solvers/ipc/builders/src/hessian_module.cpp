#include "hessian_module.h"
#include "compute_buffer_manager.h"
#include "compute_utilities.h"
#include "dispatch_config.h"
#include "double_math.h"
#include "ipc_second_derivatives.h"
#include "ipc_solver.h"
#include "ipc_utils.h"
#include "logging.h"
#include "shread_math.h"
#include "simulation_settings.h"
#include "solver_module.h"
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <vector>
#include <Eigen/Dense>
#include <fstream>
#include <set>

HessianModule::HessianModule(IpcSolver* ipcSolver) : IpcModule(ipcSolver){
}

int HessianModule::GpuHessians(const SimulationSettings& stepSettings, const std::string& EXPANDED_HESSIAN){

    startComputeDuration();

    unsigned int numnodes = BufferManager()->NumElements(Utils()->GetX());
    unsigned int numsprings = BufferManager()->NumElements(ipcSolver->DISTANCE);
    unsigned int numtets = BufferManager()->NumElements(ipcSolver->TETRAS);
    unsigned int numgrabs = BufferManager()->NumElements(ipcSolver->GRAB_CONSTRAINTS);

    struct hessiantype
    {
        unsigned int offset;
        unsigned int count;
        unsigned int size;
    };

    hessiantype hessianTypes[] = {
        {0, numnodes, 1},        // 0: Nodal hessians (dmat3x1x1)
        {0, numgrabs, 1},        // 0: Grab hessians (dmat3x1x1)
        {0, SimulationSettings::doSprings ? numsprings : 0, 4},      // 1: Spring elements (dmat3x2x2)
        {0, SimulationSettings::doVolume ? numtets : 0, 16},         // 2: Volume elements  (dmat3x4x4)
    };

    // Calculate exclusive prefix sums and total buffer size
    unsigned int total = 0;

    for (auto& p : hessianTypes)
    {
        p.offset = total;
        total += p.count * p.size;
    }

    ComputeUtilities::ensureBuffer<idmat3>(EXPANDED_HESSIAN, total, BufferManager());

    

    // nodal hessians, constraints influencing 1 vertex
    if(numnodes > 0){
        DispatchConfig nodalHessianConfig(numnodes);
        nodalHessianConfig.Buffer(ipcSolver->POSITION);
        nodalHessianConfig.Buffer(Utils()->GetX());
        nodalHessianConfig.Buffer(ipcSolver->GetIpcUtils()->GetM());
        nodalHessianConfig.Buffer(ipcSolver->VELOCITY);
        nodalHessianConfig.Buffer(EXPANDED_HESSIAN);
        nodalHessianConfig.Uniform("numnodes", numnodes);
        nodalHessianConfig.Uniform("deltatime", (double)stepSettings.deltaTime);
        nodalHessianConfig.Uniform("groundheight", (double)stepSettings.groundHeight);
        nodalHessianConfig.Uniform("groundstf", (double)stepSettings.groundStiffness);
        nodalHessianConfig.Uniform("idxstart", (unsigned int)hessianTypes[0].offset);
        nodalHessianConfig.Uniform("doinerta", (unsigned int)(stepSettings.doInerta ? 1 : 0));
        nodalHessianConfig.Uniform("dogroundfield", (unsigned int)(stepSettings.doGroundField ? 1 : 0));
        Dispatcher()->Dispatch("hessian_nodal.comp", nodalHessianConfig);
    }

    
    if(numgrabs > 0){
        DispatchConfig grabHessianConfig(numgrabs);
        grabHessianConfig.Buffer(Utils()->GetX());
        grabHessianConfig.Buffer(ipcSolver->GrabConstraintsBuffer());
        grabHessianConfig.Buffer(EXPANDED_HESSIAN);
        grabHessianConfig.Uniform("numgrabs", numgrabs);
        grabHessianConfig.Uniform("deltatime", stepSettings.deltaTime);
        grabHessianConfig.Uniform("grabstiffness", stepSettings.grabstiffness);
        grabHessianConfig.Uniform("idxstart", hessianTypes[1].offset);
        Dispatcher()->Dispatch("hessian_grab.comp", grabHessianConfig);
    }

    if(stepSettings.doSprings && numsprings > 0){
        DispatchConfig springHessianConfig(numsprings);
        springHessianConfig.Buffer(Utils()->GetX()); //x
        springHessianConfig.Buffer(ipcSolver->DISTANCE); // springs
        springHessianConfig.Buffer(EXPANDED_HESSIAN);
        springHessianConfig.Uniform("numsprings", (unsigned int)numsprings);
        springHessianConfig.Uniform("deltatime", (double)stepSettings.deltaTime);
        springHessianConfig.Uniform("springstiffness", (double)stepSettings.springStiffness);
        springHessianConfig.Uniform("idxstart", (unsigned int)hessianTypes[2].offset);
        Dispatcher()->Dispatch("hessian_spring.comp", springHessianConfig);
    }
    
    if(stepSettings.doVolume && numtets > 0){
        DispatchConfig tetrahedralGradientConfig(numtets);
        tetrahedralGradientConfig.Buffer(Utils()->GetX()); //x
        tetrahedralGradientConfig.Buffer(ipcSolver->TETRAS); // tetrahedra
        tetrahedralGradientConfig.Buffer(EXPANDED_HESSIAN);
        tetrahedralGradientConfig.Uniform("numtets", (unsigned int)numtets);
        tetrahedralGradientConfig.Uniform("deltatime", (double)stepSettings.deltaTime);
        tetrahedralGradientConfig.Uniform("volumestiffness", (double)stepSettings.volumeStiffness);
        tetrahedralGradientConfig.Uniform("volumebarrierepsilon", (double)stepSettings.volumebarrierepsilon);
        tetrahedralGradientConfig.Uniform("volumebarrierstiffness", (double)stepSettings.volumebarriersiffness);
        tetrahedralGradientConfig.Uniform("idxstart", (unsigned int)hessianTypes[3].offset);
        Dispatcher()->Dispatch("hessian_tetrahedral.comp", tetrahedralGradientConfig);
    }

    

    LOG_DEBUG_THROTTLE(5000) << "[HessianBuilder::BuildHessians] constructionHessians=" << total;

    endComputeDuration();

    return total;

}

void HessianModule::ContractHessians(const std::string& EXPANDED_HESSIAN, const std::string& COMPACT_HESSIANS){
    
    startComputeDuration();
    
    int numExpandedHessians = BufferManager()->NumElements(EXPANDED_HESSIAN);


    const std::string kTMP_HESSIAN_HASH = "hessianIndexHashesContractionHessianModule";
    ComputeUtilities::ensureBuffer<unsigned int>(kTMP_HESSIAN_HASH, numExpandedHessians, BufferManager());

    DispatchConfig hashHessiansConfig(numExpandedHessians);
    hashHessiansConfig.Buffer(EXPANDED_HESSIAN);
    hashHessiansConfig.Buffer(kTMP_HESSIAN_HASH);
    hashHessiansConfig.Uniform("numElements", (unsigned int)numExpandedHessians);
    Dispatcher()->Dispatch("hessian_hash.comp", hashHessiansConfig);


    const std::string kTMP_RANGES = "contractHessiansRangeBufferTmp";
    const std::string kTMP_PERMUTATION = "contractHessiansTmpPermutation";

    int numRanges = -1;
    ComputeUtilities::RangeContraction(
        kTMP_HESSIAN_HASH, 
        kTMP_RANGES, 
        kTMP_PERMUTATION, 
        &numRanges, 
        Dispatcher());

    ComputeUtilities::ensureBuffer<idmat3>(COMPACT_HESSIANS, numRanges, BufferManager());


    DispatchConfig hessianContractionConfig(numRanges);
    hessianContractionConfig.Buffer(EXPANDED_HESSIAN);
    hessianContractionConfig.Buffer(kTMP_PERMUTATION);
    hessianContractionConfig.Buffer(kTMP_RANGES);
    hessianContractionConfig.Buffer(COMPACT_HESSIANS);
    hessianContractionConfig.Uniform("numRanges", (unsigned int)numRanges);
    hessianContractionConfig.Uniform("maxSrcHessians", (unsigned int)numExpandedHessians);
    Dispatcher()->Dispatch("hessian_contract.comp", hessianContractionConfig);

    endComputeDuration();

}

std::vector<idmat3> HessianModule::ContractHessiansCpu(
    const std::vector<idmat3>& EXPANDED_HESSIAN,
    bool average)
{

    startComputeDuration();

    std::vector<unsigned int> hashes(EXPANDED_HESSIAN.size());
    std::vector<unsigned int> permutation(EXPANDED_HESSIAN.size());

    for(int i = 0; i < EXPANDED_HESSIAN.size(); i++){
        const auto& entry = EXPANDED_HESSIAN[i];
        unsigned int h = idmat3::hash(entry.r, entry.c);
        hashes[i] = h;
        permutation[i] = i;
    }

    // Sort by hash
    std::sort(permutation.begin(), permutation.end(),
        [&hashes](const auto& a, const auto& b) {
            return hashes[a] < hashes[b];
        });

    std::vector<idmat3> sorted_hessian(EXPANDED_HESSIAN.size());
    for(int i = 0; i < permutation.size(); i++){
        sorted_hessian[i] = EXPANDED_HESSIAN[permutation[i]];
    }
    

    std::vector<idmat3> cpuCompactHessian;

    if (sorted_hessian.empty())
        return cpuCompactHessian;

    unsigned int currentH = idmat3::hash(
        sorted_hessian[0].r, sorted_hessian[0].c
    );

    idmat3 currentEntry = sorted_hessian[0];

    int maxContribution = 1;
    int contribution = 1;
    for (std::size_t i = 1; i < sorted_hessian.size(); ++i) {

        auto& ent = sorted_hessian[i];
        unsigned int h = idmat3::hash(ent.r, ent.c);

        if (h == currentH) {
            currentEntry.m = ent.m + currentEntry.m;
            contribution++;
        }
        else {
            cpuCompactHessian.push_back(currentEntry);
            maxContribution = std::max(maxContribution, contribution);
            contribution = 1;

            currentEntry = ent;
            currentH = h;
        }
    }

    // Push final accumulated entry
    cpuCompactHessian.push_back(currentEntry);


    if(average && maxContribution > 1){
        LOG_ERROR() << "max element contribution " << maxContribution;
        for(auto& ent : cpuCompactHessian){
            ent.m = ent.m * (1.0 / (double)maxContribution);
        }
    }
    

    endComputeDuration();

    return cpuCompactHessian;
}



void HessianModule::CreateHessianImage(
    const std::vector<idmat3>& elementHessians)
{
    unsigned int maxRow = 0;
    unsigned int maxCol = 0;

    std::set<unsigned int> hashes;

    // Find dimensions and check uniqueness
    for (const auto& hessian : elementHessians)
    {
        if (hessian.r > 65534 || hessian.c > 65534)
            throw std::runtime_error("Invalid Hessian index.");

        const unsigned int hash = idmat3::hash(hessian.r, hessian.c);

        //if (!hashes.insert(hash).second)
            //throw std::runtime_error("Duplicate Hessian entry detected.");

        maxRow = std::max(maxRow, hessian.r);
        maxCol = std::max(maxCol, hessian.c);
    }

    const unsigned int width = maxCol + 1;
    const unsigned int height = maxRow + 1;

    // Black background
    std::vector<uint8_t> image(
        static_cast<size_t>(width) * height, 0);

    // Mark nonzero entries
    for (const auto& hessian : elementHessians)
    {
        image[static_cast<size_t>(hessian.r) * width + hessian.c] = 255;
    }

    // Write PGM image
    std::ofstream file("/home/ben/hessian_tmp.pgm", std::ios::binary);

    if (!file.is_open())
        throw std::runtime_error("Could not create Hessian image.");

    file << "P5\n";
    file << width << " " << height << "\n";
    file << "255\n";

    file.write(
        reinterpret_cast<const char*>(image.data()),
        static_cast<std::streamsize>(image.size()));

    if (!file)
        throw std::runtime_error("Failed to write Hessian image.");
}



void HessianModule::ProjectToPsdGpu(const std::string& ELEMENT_HESSIANS){

    startComputeDuration();

    int numHessians = BufferManager()->NumElements(ELEMENT_HESSIANS);

    const std::string kTMP_ELEMENT_IDS = "psdProjectionElementIds";
    ComputeUtilities::ensureBuffer<unsigned int>(kTMP_ELEMENT_IDS, numHessians, BufferManager());
    
    DispatchConfig copyElementIdConfig(numHessians);
    copyElementIdConfig.Buffer(ELEMENT_HESSIANS);
    copyElementIdConfig.Buffer(kTMP_ELEMENT_IDS);
    copyElementIdConfig.Uniform("numHessians", (unsigned int)numHessians);
    Dispatcher()->Dispatch("hessian_copy_element_id.comp", copyElementIdConfig);

    const std::string kTMP_ELEMENT_RANGES = "psdProjectionElementRanges";
    const std::string kTMP_ELEMENT_PERMUTATION = "psdProjectionElementPermuation";
    int numElements = -1;

    ComputeUtilities::RangeContraction(
        kTMP_ELEMENT_IDS, 
        kTMP_ELEMENT_RANGES,
        kTMP_ELEMENT_PERMUTATION,
        &numElements,
        Dispatcher()
    );

    std::vector<unsigned int> permutation;
    BufferManager()->getData(kTMP_ELEMENT_PERMUTATION, permutation);
    for(int i = 0; i < permutation.size(); i++){
        if(permutation[i] != i){
            throw std::runtime_error("this should be already in order");
        }
    }

    DispatchConfig psdProjectConfig(numElements);
    psdProjectConfig.Buffer(ELEMENT_HESSIANS);
    psdProjectConfig.Buffer(kTMP_ELEMENT_RANGES);
    // note: bind permutation if not sorted
    psdProjectConfig.Uniform("numElements", (unsigned int)numElements);
    Dispatcher()->Dispatch("hessian_psd_project.comp", psdProjectConfig);
    
    endComputeDuration();
}

void HessianModule::ProjectToPSDCpuEigen(
    std::vector<idmat3>& elementHessians
) {

    if (elementHessians.empty()){
        LOG_ERROR() << "project matrices cpu invalid input";
        return;
    }

    // Generate element ranges.
    std::vector<unsigned int> elementIds(elementHessians.size());

    for (size_t i = 0; i < elementHessians.size(); ++i) {
        elementIds[i] = elementHessians[i].elementId;
    }

    std::vector<range> elementRanges;
    std::vector<unsigned int> permutation;

    ComputeUtilities::RangeContractionCPU(
        elementIds,
        elementRanges,
        permutation
    );

    // Bounded dynamic Eigen types.
    // Maximum supported block matrix: 4x4 blocks of 3x3 matrices.
    using Matrix = Eigen::Matrix<
        double,
        Eigen::Dynamic,
        Eigen::Dynamic,
        Eigen::ColMajor,
        12,
        12
    >;

    using Vector = Eigen::Matrix<
        double,
        Eigen::Dynamic,
        1,
        Eigen::ColMajor,
        12,
        1
    >;

    Matrix H;
    Vector eigenvalues;

    Eigen::SelfAdjointEigenSolver<Matrix> solver;

    std::vector<idmat3> projectedHessians(elementHessians.size());

    for (const auto& r : elementRanges)
    {
        const unsigned int elementSize = r.end - r.start;

        const int blockSize = static_cast<int>(
            std::sqrt(static_cast<double>(elementSize))
        );

        if (blockSize * blockSize != elementSize || blockSize > 4) {
            throw std::runtime_error(
                "Invalid element Hessian dimensions"
            );
        }

        const int n = blockSize * 3;

        H.resize(n, n);
        eigenvalues.resize(n);

        // Gather blocks and reconstruct the scalar Hessian.
        for (int br = 0; br < blockSize; ++br)
        {
            for (int bc = 0; bc < blockSize; ++bc)
            {
                const unsigned int sortedIndex =
                    r.start + br * blockSize + bc;

                const unsigned int originalIndex =
                    permutation[sortedIndex];

                const auto& block = elementHessians[originalIndex].m;

                for (int i = 0; i < 3; ++i) {
                    for (int j = 0; j < 3; ++j) {
                        H(br * 3 + i, bc * 3 + j) = block(i, j);
                    }
                }

            }
        }

        // Enforce symmetry.
        H = 0.5 * (H + H.transpose().eval());

        // Symmetric eigendecomposition.
        solver.compute(H);

        if (solver.info() != Eigen::Success) {
            throw std::runtime_error(
                "Hessian eigendecomposition failed"
            );
        }

        bool useEigenvalueProjection = true;
        if (useEigenvalueProjection)
        {
            // Full eigenvalue projection.
            eigenvalues = solver.eigenvalues().cwiseMax(0.0);

            H.noalias() =
                solver.eigenvectors() *
                eigenvalues.asDiagonal() *
                solver.eigenvectors().transpose();
        }
        else
        {
            // Diagonal shifting.
            const double minEigenvalue = solver.eigenvalues().minCoeff();

            if (minEigenvalue < 0.0) {
                const double shift = -minEigenvalue;

                H.diagonal().array() += shift;
            }
        }


        // Scatter reconstructed blocks.
        for (int br = 0; br < blockSize; ++br)
        {
            for (int bc = 0; bc < blockSize; ++bc)
            {
                const unsigned int sortedIndex =
                    r.start + br * blockSize + bc;

                const unsigned int originalIndex =
                    permutation[sortedIndex];

                auto& out = elementHessians[sortedIndex];

                // Preserve metadata.
                out.r = elementHessians[originalIndex].r;
                out.c = elementHessians[originalIndex].c;

                // Extract projected 3x3 block.
                for (int i = 0; i < 3; ++i) {
                    for (int j = 0; j < 3; ++j) {
                        out.m(i, j) = H(br * 3 + i, bc * 3 + j);
                    }
                }

            }
        }
    }

}

void HessianModule::ProjectToPSDCpuShared(
    std::vector<idmat3>& elementHessians
) {
    if (elementHessians.empty()) {
        LOG_ERROR() << "project matrices cpu invalid input";
        return;
    }

    // Generate element ranges.
    std::vector<unsigned int> elementIds(elementHessians.size());

    for (size_t i = 0; i < elementHessians.size(); ++i) {
        elementIds[i] = elementHessians[i].elementId;
    }

    std::vector<range> elementRanges;
    std::vector<unsigned int> permutation;

    ComputeUtilities::RangeContractionCPU(
        elementIds,
        elementRanges,
        permutation
    );

    std::vector<idmat3> projectedHessians(elementHessians.size());

    for (const auto& r : elementRanges)
    {
        const unsigned int elementSize = r.end - r.start;

        const int blockSize = static_cast<int>(
            std::sqrt(static_cast<double>(elementSize))
        );

        if (blockSize * blockSize != elementSize || blockSize > 4) {
            throw std::runtime_error(
                "Invalid element Hessian dimensions"
            );
        }

        // ---------------------------------------------------------
        // 1x1 block matrix (3x3 scalar matrix).
        // ---------------------------------------------------------

        if (blockSize == 1)
        {
            const unsigned int originalIndex = permutation[r.start];

            std::array<double, 9> flatM;

            SharedMath::flatten_dmat3(
                elementHessians[originalIndex].m,
                flatM
            );

            

            SharedMath::project_to_psd_3x3(flatM);

            projectedHessians[r.start] =
                elementHessians[originalIndex];

            projectedHessians[r.start].m =
                SharedMath::unflatten_dmat3(flatM);
        }

        

        // ---------------------------------------------------------
        // 2x2 block matrix (6x6 scalar matrix).
        // ---------------------------------------------------------

        
        else if (blockSize == 2)
        {
            dmat3x2x2 blockMat;

            blockMat.m00 =
                elementHessians[permutation[r.start + 0]].m;

            blockMat.m01 =
                elementHessians[permutation[r.start + 1]].m;

            blockMat.m10 =
                elementHessians[permutation[r.start + 2]].m;

            blockMat.m11 =
                elementHessians[permutation[r.start + 3]].m;

            std::array<double, 36> flatM;

            SharedMath::flatten_dmat3x2x2(blockMat, flatM);

            SharedMath::project_to_psd_3x3x2x2(flatM);

            blockMat = SharedMath::unflatten_dmat3x2x2(flatM);

            // Scatter projected blocks.
            const unsigned int sortedIndex[4] = {
                r.start + 0,
                r.start + 1,
                r.start + 2,
                r.start + 3
            };

            const unsigned int originalIndex[4] = {
                permutation[sortedIndex[0]],
                permutation[sortedIndex[1]],
                permutation[sortedIndex[2]],
                permutation[sortedIndex[3]]
            };

            projectedHessians[sortedIndex[0]] =
                elementHessians[originalIndex[0]];

            projectedHessians[sortedIndex[1]] =
                elementHessians[originalIndex[1]];

            projectedHessians[sortedIndex[2]] =
                elementHessians[originalIndex[2]];

            projectedHessians[sortedIndex[3]] =
                elementHessians[originalIndex[3]];

            projectedHessians[sortedIndex[0]].m = blockMat.m00;
            projectedHessians[sortedIndex[1]].m = blockMat.m01;
            projectedHessians[sortedIndex[2]].m = blockMat.m10;
            projectedHessians[sortedIndex[3]].m = blockMat.m11;
        }

        
        // ---------------------------------------------------------
        // 4x4 block matrix (12x12 scalar matrix).
        // ---------------------------------------------------------

        else if (blockSize == 4)
        {
            dmat3x4x4 blockMat;

            blockMat.m00 = elementHessians[permutation[r.start +  0]].m;
            blockMat.m01 = elementHessians[permutation[r.start +  1]].m;
            blockMat.m02 = elementHessians[permutation[r.start +  2]].m;
            blockMat.m03 = elementHessians[permutation[r.start +  3]].m;

            blockMat.m10 = elementHessians[permutation[r.start +  4]].m;
            blockMat.m11 = elementHessians[permutation[r.start +  5]].m;
            blockMat.m12 = elementHessians[permutation[r.start +  6]].m;
            blockMat.m13 = elementHessians[permutation[r.start +  7]].m;

            blockMat.m20 = elementHessians[permutation[r.start +  8]].m;
            blockMat.m21 = elementHessians[permutation[r.start +  9]].m;
            blockMat.m22 = elementHessians[permutation[r.start + 10]].m;
            blockMat.m23 = elementHessians[permutation[r.start + 11]].m;

            blockMat.m30 = elementHessians[permutation[r.start + 12]].m;
            blockMat.m31 = elementHessians[permutation[r.start + 13]].m;
            blockMat.m32 = elementHessians[permutation[r.start + 14]].m;
            blockMat.m33 = elementHessians[permutation[r.start + 15]].m;

            std::array<double, 144> flatM;

            SharedMath::flatten_dmat3x4x4(blockMat, flatM);

            SharedMath::project_to_psd_3x3x4x4(flatM);

            blockMat = SharedMath::unflatten_dmat3x4x4(flatM);

            // Scatter projected blocks.
            const unsigned int sortedIndex[16] = {
                r.start +  0, r.start +  1, r.start +  2, r.start +  3,
                r.start +  4, r.start +  5, r.start +  6, r.start +  7,
                r.start +  8, r.start +  9, r.start + 10, r.start + 11,
                r.start + 12, r.start + 13, r.start + 14, r.start + 15
            };

            for (int i = 0; i < 16; ++i)
            {
                const unsigned int originalIndex =
                    permutation[sortedIndex[i]];

                projectedHessians[sortedIndex[i]] =
                    elementHessians[originalIndex];
            }

            projectedHessians[sortedIndex[ 0]].m = blockMat.m00;
            projectedHessians[sortedIndex[ 1]].m = blockMat.m01;
            projectedHessians[sortedIndex[ 2]].m = blockMat.m02;
            projectedHessians[sortedIndex[ 3]].m = blockMat.m03;

            projectedHessians[sortedIndex[ 4]].m = blockMat.m10;
            projectedHessians[sortedIndex[ 5]].m = blockMat.m11;
            projectedHessians[sortedIndex[ 6]].m = blockMat.m12;
            projectedHessians[sortedIndex[ 7]].m = blockMat.m13;

            projectedHessians[sortedIndex[ 8]].m = blockMat.m20;
            projectedHessians[sortedIndex[ 9]].m = blockMat.m21;
            projectedHessians[sortedIndex[10]].m = blockMat.m22;
            projectedHessians[sortedIndex[11]].m = blockMat.m23;

            projectedHessians[sortedIndex[12]].m = blockMat.m30;
            projectedHessians[sortedIndex[13]].m = blockMat.m31;
            projectedHessians[sortedIndex[14]].m = blockMat.m32;
            projectedHessians[sortedIndex[15]].m = blockMat.m33;
        }
        
    }
    

    // Replace original data.
    elementHessians.swap(projectedHessians);
}



void HessianModule::InvertCpu(
    std::vector<idmat3>& elementHessians
) {

    if (elementHessians.empty()) {
        LOG_ERROR() << "invert matrices cpu invalid input";
        return;
    }

    // Generate element ranges.
    std::vector<unsigned int> elementIds(elementHessians.size());

    for (size_t i = 0; i < elementHessians.size(); ++i) {
        elementIds[i] = elementHessians[i].elementId;
    }

    std::vector<range> elementRanges;
    std::vector<unsigned int> permutation;

    ComputeUtilities::RangeContractionCPU(
        elementIds,
        elementRanges,
        permutation
    );

    // Bounded dynamic Eigen types.
    // Maximum supported block matrix: 4x4 blocks of 3x3 matrices.
    using Matrix = Eigen::Matrix<
        double,
        Eigen::Dynamic,
        Eigen::Dynamic,
        Eigen::ColMajor,
        12,
        12
    >;

    for (const auto& r : elementRanges)
    {
        const unsigned int elementSize = r.end - r.start;

        const int blockSize = static_cast<int>(
            std::sqrt(static_cast<double>(elementSize))
        );

        if (blockSize * blockSize != elementSize || blockSize > 4) {
            throw std::runtime_error(
                "Invalid element Hessian dimensions"
            );
        }

        const int n = blockSize * 3;

        Matrix H(n, n);

        // Gather blocks and reconstruct the scalar Hessian.
        for (int br = 0; br < blockSize; ++br)
        {
            for (int bc = 0; bc < blockSize; ++bc)
            {
                const unsigned int sortedIndex =
                    r.start + br * blockSize + bc;

                const unsigned int originalIndex =
                    permutation[sortedIndex];

                const auto& block = elementHessians[originalIndex].m;

                for (int i = 0; i < 3; ++i) {
                    for (int j = 0; j < 3; ++j) {
                        H(br * 3 + i, bc * 3 + j) = block(i, j);
                    }
                }
            }
        }

        // Enforce symmetry.
        H = 0.5 * (H + H.transpose().eval());

        // Diagonal regularization.
        constexpr double epsilon = 1e-8;
        H.diagonal().array() += epsilon;

        // LDLT decomposition.
        Eigen::LDLT<Matrix> ldlt;

        ldlt.compute(H);

        if (ldlt.info() != Eigen::Success) {
            throw std::runtime_error(
                "Hessian LDLT decomposition failed"
            );
        }

        // Compute inverse using linear solves.
        H = ldlt.solve(Matrix::Identity(n, n));

        if (ldlt.info() != Eigen::Success) {
            throw std::runtime_error(
                "Hessian LDLT inversion failed"
            );
        }

        // Enforce symmetry against numerical errors.
        H = 0.5 * (H + H.transpose().eval());

        // Scatter reconstructed blocks.
        for (int br = 0; br < blockSize; ++br)
        {
            for (int bc = 0; bc < blockSize; ++bc)
            {
                const unsigned int sortedIndex =
                    r.start + br * blockSize + bc;

                const unsigned int originalIndex =
                    permutation[sortedIndex];

                auto& out = elementHessians[sortedIndex];

                // Preserve metadata.
                out.r = elementHessians[originalIndex].r;
                out.c = elementHessians[originalIndex].c;
                out.elementId = elementHessians[originalIndex].elementId;

                // Extract inverse 3x3 block.
                for (int i = 0; i < 3; ++i) {
                    for (int j = 0; j < 3; ++j) {
                        out.m(i, j) = H(br * 3 + i, bc * 3 + j);
                    }
                }
            }
        }
    }


}

std::vector<idmat3> HessianModule::CpuHessians(const SimulationSettings& stepSettings){
    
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
        unsigned int size;
    };

    hessiantype hessianTypes[] = {
        {0, numnodes, 1},        // 0: Nodal hessians (dmat3x1x1)
        {0, numgrabs, 1},        // 0: Grab hessians (dmat3x1x1)
        {0, SimulationSettings::doSprings ? numsprings : 0, 4},      // 1: Spring elements (dmat3x2x2)
        {0, SimulationSettings::doVolume ? numtets : 0, 16},         // 2: Volume elements  (dmat3x4x4)
    };

    // Calculate exclusive prefix sums and total buffer size
    unsigned int total = 0;

    for (auto& p : hessianTypes)
    {
        p.offset = total;
        total += p.count * p.size;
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
        if(stepSettings.doInerta){
            inertaHessian = SharedMath::inerta_hessian(mass)
                * 1.0;
        }

        dmat3 groundHessian = zero;
        if(stepSettings.doGroundField){
            groundHessian = SharedMath::ground_field_hessian(x, stepSettings.groundHeight, stepSettings.groundStiffness)
                * stepSettings.deltaTime * stepSettings.deltaTime;
        }

        idmat3 Hnode;
        Hnode.m = inertaHessian + groundHessian;
        Hnode.r = i;
        Hnode.c = i;
        Hnode.elementId = hessianTypes[0].offset + i;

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

        Hgrab.elementId = hessianTypes[1].offset + i;
        
        hessians[hessianTypes[1].offset + i * 1 + 0] = Hgrab;

    }


    if(stepSettings.doSprings){
        for(int i = 0; i < numsprings; i++){
            const auto& spring = springs[i];
            dvec3 s0 = currentPositions[spring.a];
            dvec3 s1 = currentPositions[spring.b];

            dmat3x2x2 springHessian = SharedMath::spring_hessian(s0, s1, spring.dist, stepSettings.springStiffness);

            idmat3 Hs00;
            Hs00.m = springHessian.m00 * stepSettings.deltaTime * stepSettings.deltaTime;
            Hs00.r = spring.a;
            Hs00.c = spring.a;
            Hs00.elementId = hessianTypes[2].offset + i;

            idmat3 Hs01;
            Hs01.m = springHessian.m01 * stepSettings.deltaTime * stepSettings.deltaTime;
            Hs01.r = spring.a;
            Hs01.c = spring.b;
            Hs01.elementId = hessianTypes[2].offset + i;

            idmat3 Hs10;
            Hs10.m = springHessian.m10 * stepSettings.deltaTime * stepSettings.deltaTime;
            Hs10.r = spring.b;
            Hs10.c = spring.a;
            Hs10.elementId = hessianTypes[2].offset + i;

            idmat3 Hs11;
            Hs11.m = springHessian.m11 * stepSettings.deltaTime * stepSettings.deltaTime;
            Hs11.r = spring.b;
            Hs11.c = spring.b;
            Hs11.elementId = hessianTypes[2].offset + i;


            hessians[hessianTypes[2].offset + i * 4 + 0] = Hs00;
            hessians[hessianTypes[2].offset + i * 4 + 1] = Hs01;
            hessians[hessianTypes[2].offset + i * 4 + 2] = Hs10;
            hessians[hessianTypes[2].offset + i * 4 + 3] = Hs11;
        }
    }
    
    if(stepSettings.doVolume){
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
            iHvol00.elementId = hessianTypes[3].offset + i;

            iHvol01.m = (volumeBarrierHessian.m01 + volumeHessian.m01) * stepSettings.deltaTime * stepSettings.deltaTime;
            iHvol01.r = tet.v0;
            iHvol01.c = tet.v1;
            iHvol01.elementId = hessianTypes[3].offset + i;

            iHvol02.m = (volumeBarrierHessian.m02 + volumeHessian.m02) * stepSettings.deltaTime * stepSettings.deltaTime;
            iHvol02.r = tet.v0;
            iHvol02.c = tet.v2;
            iHvol02.elementId = hessianTypes[3].offset + i;

            iHvol03.m = (volumeBarrierHessian.m03 + volumeHessian.m03) * stepSettings.deltaTime * stepSettings.deltaTime;
            iHvol03.r = tet.v0;
            iHvol03.c = tet.v3;
            iHvol03.elementId = hessianTypes[3].offset + i;

            // row 2

            idmat3 iHvol10, iHvol11, iHvol12, iHvol13;

            iHvol10.m = (volumeBarrierHessian.m10 + volumeHessian.m10) * stepSettings.deltaTime * stepSettings.deltaTime;
            iHvol10.r = tet.v1;
            iHvol10.c = tet.v0;
            iHvol10.elementId = hessianTypes[3].offset + i;

            iHvol11.m = (volumeBarrierHessian.m11 + volumeHessian.m11) * stepSettings.deltaTime * stepSettings.deltaTime;
            iHvol11.r = tet.v1;
            iHvol11.c = tet.v1;
            iHvol11.elementId = hessianTypes[3].offset + i;

            iHvol12.m = (volumeBarrierHessian.m12 + volumeHessian.m12) * stepSettings.deltaTime * stepSettings.deltaTime;
            iHvol12.r = tet.v1;
            iHvol12.c = tet.v2;
            iHvol12.elementId = hessianTypes[3].offset + i;

            iHvol13.m = (volumeBarrierHessian.m13 + volumeHessian.m13) * stepSettings.deltaTime * stepSettings.deltaTime;
            iHvol13.r = tet.v1;
            iHvol13.c = tet.v3;
            iHvol13.elementId = hessianTypes[3].offset + i;

            // row 3

            idmat3 iHvol20, iHvol21, iHvol22, iHvol23;

            iHvol20.m = (volumeBarrierHessian.m20 + volumeHessian.m20) * stepSettings.deltaTime * stepSettings.deltaTime;
            iHvol20.r = tet.v2;
            iHvol20.c = tet.v0;
            iHvol20.elementId = hessianTypes[3].offset + i;

            iHvol21.m = (volumeBarrierHessian.m21 + volumeHessian.m21) * stepSettings.deltaTime * stepSettings.deltaTime;
            iHvol21.r = tet.v2;
            iHvol21.c = tet.v1;
            iHvol21.elementId = hessianTypes[3].offset + i;

            iHvol22.m = (volumeBarrierHessian.m22 + volumeHessian.m22) * stepSettings.deltaTime * stepSettings.deltaTime;
            iHvol22.r = tet.v2;
            iHvol22.c = tet.v2;
            iHvol22.elementId = hessianTypes[3].offset + i;

            iHvol23.m = (volumeBarrierHessian.m23 + volumeHessian.m23) * stepSettings.deltaTime * stepSettings.deltaTime;
            iHvol23.r = tet.v2;
            iHvol23.c = tet.v3;
            iHvol23.elementId = hessianTypes[3].offset + i;

            // row 4
            
            idmat3 iHvol30, iHvol31, iHvol32, iHvol33;

            iHvol30.m = (volumeBarrierHessian.m30 + volumeHessian.m30) * stepSettings.deltaTime * stepSettings.deltaTime;
            iHvol30.r = tet.v3;
            iHvol30.c = tet.v0;
            iHvol30.elementId = hessianTypes[3].offset + i;

            iHvol31.m = (volumeBarrierHessian.m31 + volumeHessian.m31) * stepSettings.deltaTime * stepSettings.deltaTime;
            iHvol31.r = tet.v3;
            iHvol31.c = tet.v1;
            iHvol31.elementId = hessianTypes[3].offset + i;

            iHvol32.m = (volumeBarrierHessian.m32 + volumeHessian.m32) * stepSettings.deltaTime * stepSettings.deltaTime;
            iHvol32.r = tet.v3;
            iHvol32.c = tet.v2;
            iHvol32.elementId = hessianTypes[3].offset + i;

            iHvol33.m = (volumeBarrierHessian.m33 + volumeHessian.m33) * stepSettings.deltaTime * stepSettings.deltaTime;
            iHvol33.r = tet.v3;
            iHvol33.c = tet.v3;
            iHvol33.elementId = hessianTypes[3].offset + i;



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

    
    
    
    endComputeDuration();

    return hessians;
}


void HessianModule::GpuInverseDiagonal(int numNodes, std::string COMPACT_HESSIANS, std::string INV_DIAG_OUT){

    startComputeDuration();

    int numCompactHessians = BufferManager()->NumElements(COMPACT_HESSIANS);
    ComputeUtilities::ensureBuffer<idmat3>(INV_DIAG_OUT, numNodes, BufferManager());

    DispatchConfig invDiagConfig(numCompactHessians);
    invDiagConfig.Buffer(COMPACT_HESSIANS);
    invDiagConfig.Buffer(INV_DIAG_OUT);
    invDiagConfig.Uniform("numcompacthessians", (unsigned int)numCompactHessians);
    Dispatcher()->Dispatch("hessian_inverse_diagonal.comp", invDiagConfig);

    endComputeDuration();
}


std::vector<idmat3> HessianModule::CpuInverseDiagonal(const std::vector<idmat3>& matrix){

    startComputeDuration();
    
    int numHessians = matrix.size();

    std::vector<idmat3> inverseDiagonal;

    std::unordered_set<std::uint64_t> matrixKeys;

    int nonInvertible = 0;

    for(int i = 0; i < numHessians; i++){
        const auto& ihessian = matrix[i];

        const std::uint64_t key =
            (static_cast<std::uint64_t>(ihessian.r) << 32) |
            static_cast<std::uint64_t>(ihessian.c);

        if (!matrixKeys.insert(key).second) {
            LOG_ERROR()
                << "[HessianModule::CpuInverseDiagonal] "
                << "Duplicate matrix entry (" << ihessian.r << ", " << ihessian.c << ")";
            return {};
        }



        if(ihessian.r == ihessian.c){
            dmat3 diagonal = ihessian.m;

            double det = dmat3::determinant(diagonal);
            dmat3 inverse = dmat3::dmat3inverse(diagonal);

            idmat3 inverseIDMat;
            inverseIDMat.r = ihessian.r;
            inverseIDMat.c = ihessian.c;
            inverseIDMat.m = inverse;

            if(!std::isfinite(det) || std::abs(det) <= 1e-12 || !dmat3::isPD(diagonal)){
                LOG_ERROR_THROTTLE(1000) << "[HessianModule::CpuInverseDiagonal] non invertable diagonal";
                inverseDiagonal.push_back(inverseIDMat);
                nonInvertible++;

                /*if(nonInvertible == 1){
                    LOG_ERROR() << "deteminant:" << det;
                    LOG_ERROR() << ihessian.m.c0.x << ", " << ihessian.m.c0.y << ", " << ihessian.m.c0.z;
                    LOG_ERROR() << ihessian.m.c1.x << ", " << ihessian.m.c1.y << ", " << ihessian.m.c1.z;
                    LOG_ERROR() << ihessian.m.c2.x << ", " << ihessian.m.c2.y << ", " << ihessian.m.c2.z;

                    LOG_ERROR() << "attempted inverse:";
                    LOG_ERROR() << inverse.c0.x << ", " << inverse.c0.y << ", " << inverse.c0.z;
                    LOG_ERROR() << inverse.c1.x << ", " << inverse.c1.y << ", " << inverse.c1.z;
                    LOG_ERROR() << inverse.c2.x << ", " << inverse.c2.y << ", " << inverse.c2.z;

                }*/
            }else{

                if(!dmat3::isFinite(inverseIDMat.m)){
                    LOG_ERROR_THROTTLE(1000) << "[HessianModule::CpuInverseDiagonal] inverse is not finite";
                    inverseDiagonal.push_back(inverseIDMat);
                    nonInvertible++;

                }else{
                    inverseDiagonal.push_back(inverseIDMat);
                }

            }

        }
    }

    for(int i = 0; i < inverseDiagonal.size(); i++){
        if(inverseDiagonal[i].r != i){
            LOG_ERROR() << "Invalid inverse diagonal entry at: " << i << ", its: " << inverseDiagonal[i].r;
            return {};
        }
    }

    if(nonInvertible > 0){
        LOG_ERROR() << nonInvertible << " not invertible diagonals";
    }
    
    endComputeDuration();
    
    return inverseDiagonal;

}

void HessianModule::GpuLUFactorize(std::string COMPACT_HESSIANS, std::string LU_OUT){

    startComputeDuration();

    int numElements = BufferManager()->NumElements(COMPACT_HESSIANS);

    const std::string kIS_OFF_DIAG_FLAG = "hessianModuleOffDiagFlag";
    ComputeUtilities::ensureBuffer<unsigned int>(kIS_OFF_DIAG_FLAG, numElements, BufferManager());

    DispatchConfig flagIsOffDiagonalConfig(numElements);
    flagIsOffDiagonalConfig.Buffer(COMPACT_HESSIANS);
    flagIsOffDiagonalConfig.Buffer(kIS_OFF_DIAG_FLAG);
    flagIsOffDiagonalConfig.Uniform("numElements", (unsigned int)numElements);
    Dispatcher()->Dispatch("hessian_flag_offdiag.comp", flagIsOffDiagonalConfig);

    const std::string kPREFIX_OFF_DIAG = "hessianModuleOffDiagPrefix";
    ComputeUtilities::ensureBuffer<unsigned int>(kPREFIX_OFF_DIAG, numElements, BufferManager());

    ComputeUtilities::PrefixScan(kIS_OFF_DIAG_FLAG, kPREFIX_OFF_DIAG, numElements, 1, Dispatcher());

    unsigned int lastFlag = ComputeUtilities::ReadValueAt<unsigned int>(numElements - 1, kIS_OFF_DIAG_FLAG, BufferManager());
    unsigned int lastPrefix = ComputeUtilities::ReadValueAt<unsigned int>(numElements - 1, kPREFIX_OFF_DIAG, BufferManager());

    unsigned int numOffDiag = lastPrefix + lastFlag;


    ComputeUtilities::ensureBuffer<idmat3>(LU_OUT, numOffDiag, BufferManager());

    DispatchConfig constructLuConfig(numElements);
    constructLuConfig.Buffer(COMPACT_HESSIANS);
    constructLuConfig.Buffer(kPREFIX_OFF_DIAG);
    constructLuConfig.Buffer(LU_OUT);
    constructLuConfig.Uniform("numElements", (unsigned int)numElements);
    Dispatcher()->Dispatch("hessian_lu.comp", constructLuConfig);

    endComputeDuration();

}

std::vector<idmat3> HessianModule::CpuLUFactorize(const std::vector<idmat3>& matrix){
    
    startComputeDuration();

    std::unordered_set<std::uint64_t> matrixKeys;

    std::vector<idmat3> luMatrix;


    for(const auto& h : matrix){
        const std::uint64_t key =
            (static_cast<std::uint64_t>(h.r) << 32) |
            static_cast<std::uint64_t>(h.c);

        if (!matrixKeys.insert(key).second) {
            LOG_ERROR()
                << "[HessianModule::CpuLU] "
                << "Duplicate matrix entry (" << h.r << ", " << h.c << ")";
            return {};
        }

        if(h.r != h.c){
            luMatrix.push_back(h);
        }
    }

    endComputeDuration();

    return luMatrix;

}
