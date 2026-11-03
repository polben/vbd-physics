#include "solver_base.h"
#include "compute_buffer_manager.h"
#include "compute_dispatcher.h"
#include "double_math.h"
#include "logging.h"
#include "opengl_context.h"
#include "scalars_math.h"
#include "simulation_container.h"
#include "simulation_settings.h"
#include <memory>
#include <vector>
#include <gmsh.h>

SolverBase::SolverBase(OpenglContext* computeContext){
    this->computeContext = computeContext;

    bufferManager = std::make_unique<ComputeBufferManager>(computeContext);
    dispatcher = std::make_unique<ComputeDispatcher>(computeContext, bufferManager.get());
    
    bufferManager->addBuffer(POSITION);
    bufferManager->addBuffer(VELOCITY);
    bufferManager->addBuffer(DISTANCE);
    bufferManager->addBuffer(TETRAS);
    bufferManager->addBuffer(TRIANGLES);
    bufferManager->addBuffer(EDGES);
    bufferManager->addBuffer(INFO);
    bufferManager->addBuffer(GRAB_CONSTRAINTS);

}


bodyid SolverBase::AddBody(
    const std::vector<float3> positions,
    const std::vector<float3> velocities, const std::vector<distanceconstraint>& distances, 
    const std::vector<tetrahedron>& tetras, const std::vector<triangle>& triangles, 
    const std::vector<edge>& edges, const std::vector<particleinfo>& positionInfos)
{
    if(positions.empty()){
        LOG_ERROR() << "Cannot upload body with no positions" << std::endl;
        return bodyid::nullbody;
    }

    if(velocities.size() != positions.size()){
        std::cerr << "Position velocity mismatch" << std::endl;
        return bodyid::nullbody;
    }

    std::vector<dvec3> positionDouble(positions.size());
    std::vector<dvec3> velocityDouble(positions.size());
    
    for(int i = 0; i < positions.size(); i++){
        positionDouble[i] = dvec3(positions[i].x, positions[i].y, positions[i].z);
        velocityDouble[i] = dvec3(velocities[i].x, velocities[i].y, velocities[i].z);
    }

    int numPositions = bufferManager->NumElements(POSITION);
    int numDistances = bufferManager->NumElements(DISTANCE);
    int numEdges = bufferManager->NumElements(EDGES);
    int numTetras = bufferManager->NumElements(TETRAS);

    std::vector<triangle> trianglesTransformed(triangles.size());
    std::vector<tetrahedron> transformedTetrahedrons(tetras.size());
    std::vector<edge> transformedEdges(edges.size());
    std::vector<distanceconstraint> transformedSprings(distances.size());
    

    for (int i = 0; i < triangles.size(); i++)
    {
        triangle t = triangles[i];
        t.a += numPositions;
        t.b += numPositions;
        t.c += numPositions;
        trianglesTransformed[i] = t;
    }

    for(int i = 0; i < edges.size(); i++){
        edge e = edges[i];
        e.a += numPositions;
        e.b += numPositions;
        transformedEdges[i] = e;
    }


    for(int i = 0; i < distances.size(); i++){
        distanceconstraint d = distances[i];
        d.indexA += numPositions;
        d.indexB += numPositions;
        transformedSprings[i] = d;
    }

    for(int i = 0; i < tetras.size(); i++){
        tetrahedron t = tetras[i];
        t.v0 += numPositions;
        t.v1 += numPositions;
        t.v2 += numPositions;
        t.v3 += numPositions;
        transformedTetrahedrons[i] = t;
    }

    bodyid result;

    result.particleRange = int2(
        numPositions,
        numPositions + positions.size()
    );

    result.distanceRange = int2(
        numDistances,
        numDistances + distances.size()
    );

    result.volumeRange = int2(
        numTetras,
        numTetras + tetras.size()
    );

    result.edgeRange = int2(
        numEdges,
        numEdges + edges.size()
    );

    result.bodyNumber = loadedBodies.size();

    bufferManager->AppendData(POSITION, positionDouble);
    bufferManager->AppendData(VELOCITY, velocityDouble);
    bufferManager->AppendData(INFO, positionInfos);

    bufferManager->AppendData(DISTANCE, transformedSprings);
    bufferManager->AppendData(TRIANGLES, trianglesTransformed);
    bufferManager->AppendData(EDGES, transformedEdges);

    LOG_INFO() << "FOUND: " << transformedTetrahedrons.size() << " TETRAHEDRONS";
    bufferManager->AppendData(TETRAS, transformedTetrahedrons);

    bool error = false;
    for(const edge& e : edges){
        if(e.a < 0 || e.a >= NumVertices() || e.b < 0 || e.b >= NumVertices()){
            std::cerr << "edge indexing is invalid solver!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!" << std::endl;
            error = true;
        }
    }

    if(error){
        std::cerr << "edge indexing is invalid solver!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!" << std::endl;
        return bodyid::nullbody;
    }else{
        std::cout << "edges valdiated\n";
    }

    

    loadedBodies.push_back(result);
    // tetras, edges, triangles are unused for now

    std::cout << "Distances: " << NumDistances() << std::endl;
        
    return result;
}

void SolverBase::GetPositions(std::vector<float3>& outPositions){
    std::vector<dvec3> positionDouble;
    bufferManager->getData(POSITION, positionDouble);
    outPositions.resize(positionDouble.size());
    for(int i = 0; i < positionDouble.size(); i++){
        outPositions[i] = float3(positionDouble[i].x, positionDouble[i].y, positionDouble[i].z);
    }
}

void SolverBase::GrabTetrahedron(std::vector<tetrahedron>& outTetras){
    bufferManager->getData(TETRAS, outTetras);
}

void SolverBase::GetPositions(std::vector<dvec3>& outPositions){
    bufferManager->getData(POSITION, outPositions);
}

void SolverBase::GetInfos(std::vector<particleinfo>& outInfos){
    bufferManager->getData(INFO, outInfos);
}


const std::vector<bodyid>& SolverBase::GetLoadedBodies() const{
    return loadedBodies;
};

int SolverBase::NumVertices() const{
    return bufferManager->NumElements(POSITION);
};
int SolverBase::NumDistances() const{
    return bufferManager->NumElements(DISTANCE);
};
int SolverBase::NumTetras() const{ // 0
    return bufferManager->NumElements(TETRAS);
};
int SolverBase::NumTriangles() const{ // 0
    return bufferManager->NumElements(TRIANGLES);
};
int SolverBase::NumEdges() const{
    return bufferManager->NumElements(EDGES);
};

void SolverBase::SetPositions(const std::vector<int>& positionIndices, const std::vector<dvec3>& positions){
    
}

std::vector<spring> SolverBase::GrabSprings() const {
    std::vector<spring> springs;
    BufferManager()->getData(DISTANCE, springs);
    return springs;
}

void SolverBase::loadTetMesh(
    const std::string& meshName,
    const bodyid& bodyId,
    float3 position,
    quaternion rotation
)
{
    namespace fs = std::filesystem;

    // --------------------------------------------------------
    // 1. Resolve and validate the mesh path
    // --------------------------------------------------------

    const fs::path meshPath(meshName);

    if (!fs::exists(meshPath) || !fs::is_regular_file(meshPath)) {
        LOG_ERROR() << "Mesh file not found: "
                    << meshPath.string() << std::endl;
        return;
    }

    // --------------------------------------------------------
    // 2. Load the mesh with Gmsh
    // --------------------------------------------------------

    bool initialized = false;

    try {
        gmsh::initialize();
        initialized = true;

        gmsh::open(meshPath.string());

        // ----------------------------------------------------
        // 3. Extract node positions
        // ----------------------------------------------------

        std::vector<std::size_t> nodeTags;
        std::vector<double> coordinates;
        std::vector<double> parametricCoordinates;

        gmsh::model::mesh::getNodes(
            nodeTags,
            coordinates,
            parametricCoordinates
        );

        if (nodeTags.empty()) {
            throw std::runtime_error("Mesh contains no nodes.");
        }

        // Map original Gmsh tags to zero-based vertex indices.
        std::unordered_map<std::size_t, int> nodeToIndex;
        nodeToIndex.reserve(nodeTags.size());

        std::vector<float3> positions;
        positions.reserve(nodeTags.size());

        // Keep double-precision coordinates for geometric calculations.
        std::vector<std::array<double, 3>> xyz;
        xyz.reserve(nodeTags.size());

        float3 sumPos = float3::Zero;


        for (std::size_t i = 0; i < nodeTags.size(); ++i) {
            const double x = coordinates[3 * i];
            const double y = coordinates[3 * i + 1];
            const double z = coordinates[3 * i + 2];

            nodeToIndex.emplace(nodeTags[i], static_cast<int>(i));

            positions.emplace_back(
                static_cast<float>(x),
                static_cast<float>(y),
                static_cast<float>(z)
            );

            sumPos += positions[i];


            xyz.push_back({x, y, z});
        }

        float3 centMass = sumPos / positions.size();

        for(int i = 0; i < positions.size(); i++){
            float3 pos = positions[i];
            pos -= centMass;

            pos = rotation * pos;

            pos += position;


            positions[i] = pos;
        }

        // ----------------------------------------------------
        // 4. Initialize velocities and particle information
        // ----------------------------------------------------

        const std::size_t numVertices = positions.size();

        std::vector<float3> velocities(
            numVertices,
            float3(0.0f, 0.0f, 0.0f)
        );

        std::vector<particleinfo> positionInfos(numVertices);

        for (particleinfo& info : positionInfos) {
            info.SetDynamic(true);
            info.SetVisible(true);
            info.SetRadius(0.0f);
        }

        // ----------------------------------------------------
        // 5. Extract linear tetrahedra
        // ----------------------------------------------------

        std::vector<std::size_t> elementTags;
        std::vector<std::size_t> connectivity;

        // Gmsh element type 4 = linear tetrahedron (4 nodes).
        gmsh::model::mesh::getElementsByType(
            4,
            elementTags,
            connectivity
        );

        if (elementTags.empty()) {
            throw std::runtime_error(
                "Mesh contains no linear tetrahedra (element type 4)."
            );
        }

        if (connectivity.size() != elementTags.size() * 4) {
            throw std::runtime_error(
                "Unexpected tetrahedral connectivity size."
            );
        }

        // ----------------------------------------------------
        // 6. Geometric helpers
        // ----------------------------------------------------

        auto subtract = [](
            const std::array<double, 3>& a,
            const std::array<double, 3>& b)
        {
            return std::array<double, 3>{
                a[0] - b[0],
                a[1] - b[1],
                a[2] - b[2]
            };
        };

        auto cross = [](
            const std::array<double, 3>& a,
            const std::array<double, 3>& b)
        {
            return std::array<double, 3>{
                a[1] * b[2] - a[2] * b[1],
                a[2] * b[0] - a[0] * b[2],
                a[0] * b[1] - a[1] * b[0]
            };
        };

        auto dot = [](
            const std::array<double, 3>& a,
            const std::array<double, 3>& b)
        {
            return a[0] * b[0]
                 + a[1] * b[1]
                 + a[2] * b[2];
        };

        auto length = [&](const std::array<double, 3>& a,
                          const std::array<double, 3>& b)
        {
            const auto d = subtract(a, b);
            return std::sqrt(dot(d, d));
        };

        auto volume = [&](int a, int b, int c, int d)
        {
            const auto ab = subtract(xyz[b], xyz[a]);
            const auto ac = subtract(xyz[c], xyz[a]);
            const auto ad = subtract(xyz[d], xyz[a]);

            return std::abs(dot(ab, cross(ac, ad))) / 6.0;
        };

        // ----------------------------------------------------
        // 7. Build tetrahedra, edges and exterior faces
        // ----------------------------------------------------

        std::vector<tetrahedron> tetras;
        tetras.reserve(elementTags.size());

        // Canonicalized edges: each pair appears only once.
        std::map<std::pair<int, int>, double> uniqueEdges;

        // A face is identified by its sorted vertex indices.
        // Store its occurrence count and an oriented version.
        struct FaceRecord {
            int count = 0;
            std::array<int, 3> oriented{};
        };

        std::map<std::array<int, 3>, FaceRecord> faces;

        // Four triangular faces per tetrahedron.
        // Each face is listed with its opposite vertex.
        const int localFaces[4][4] = {
            {1, 2, 3, 0},
            {0, 3, 2, 1},
            {0, 1, 3, 2},
            {0, 2, 1, 3}
        };

        const int localEdges[6][2] = {
            {0, 1}, {0, 2}, {0, 3},
            {1, 2}, {1, 3}, {2, 3}
        };

        // Lumped volume per vertex, used to estimate particle mass.
        std::vector<double> lumpedMass(numVertices, 0.0);

        for (std::size_t i = 0; i < elementTags.size(); ++i) {
            const std::size_t offset = 4 * i;

            std::array<int, 4> v{};

            for (int j = 0; j < 4; ++j) {
                const std::size_t gmshTag = connectivity[offset + j];

                auto it = nodeToIndex.find(gmshTag);

                if (it == nodeToIndex.end()) {
                    throw std::runtime_error(
                        "Tetrahedron references an unknown node."
                    );
                }

                v[j] = it->second;
            }

            const double tetVolume =
                volume(v[0], v[1], v[2], v[3]);

            if (tetVolume <= 0.0) {
                LOG_ERROR() << "Degenerate tetrahedron: "
                            << elementTags[i] << std::endl;
                throw std::runtime_error(
                    "Encountered a zero-volume tetrahedron."
                );
            }

            tetrahedron tet{};
            tet.v0 = v[0];
            tet.v1 = v[1];
            tet.v2 = v[2];
            tet.v3 = v[3];
            tet.restVolume = tetVolume;

            // note: keep tetrahedrons that are large enoguh for the barrier
            if(tetVolume > SimulationSettings::volumebarrierepsilon * 10.0){
                tetras.push_back(tet);
            }

            // Assume unit material density:
            // mass contribution = density * volume / 4.
            const double vertexMass = tetVolume / 4.0;

            for (int vertex : v) {
                lumpedMass[vertex] += vertexMass;
            }

            // Extract the six unique edges.
            for (const auto& e : localEdges) {
                int a = v[e[0]];
                int b = v[e[1]];

                if (a > b) {
                    std::swap(a, b);
                }

                uniqueEdges.emplace(
                    std::make_pair(a, b),
                    length(xyz[a], xyz[b])
                );
            }

            // Count tetrahedral faces.
            for (const auto& f : localFaces) {
                int a = v[f[0]];
                int b = v[f[1]];
                int c = v[f[2]];
                const int opposite = v[f[3]];

                // Orient the face outward.
                const auto ab = subtract(xyz[b], xyz[a]);
                const auto ac = subtract(xyz[c], xyz[a]);
                const auto normal = cross(ab, ac);
                const auto toOpposite = subtract(
                    xyz[opposite], xyz[a]
                );

                if (dot(normal, toOpposite) > 0.0) {
                    std::swap(b, c);
                }

                std::array<int, 3> key{a, b, c};
                std::sort(key.begin(), key.end());

                FaceRecord& record = faces[key];

                if (record.count == 0) {
                    record.oriented = {a, b, c};
                }

                ++record.count;
            }
        }

        
        // ----------------------------------------------------
        // 8. Build edge and distance-constraint arrays
        // ----------------------------------------------------

        std::vector<edge> edges;
        std::vector<distanceconstraint> distances;

        edges.reserve(uniqueEdges.size());
        distances.reserve(uniqueEdges.size());

        for (const auto& [vertices, restLength] : uniqueEdges) {
            const int a = vertices.first;
            const int b = vertices.second;

            edges.emplace_back(a, b);

            distances.emplace_back(
                a,
                b,
                static_cast<float>(restLength)
            );
        }

        // ----------------------------------------------------
        // 9. Extract exterior triangles and surface vertices
        // ----------------------------------------------------

        std::vector<triangle> triangles;
        std::vector<bool> isSurface(numVertices, false);

        for (const auto& [key, face] : faces) {
            if (face.count == 1) {
                const int a = face.oriented[0];
                const int b = face.oriented[1];
                const int c = face.oriented[2];

                triangles.emplace_back(a, b, c);

                isSurface[a] = true;
                isSurface[b] = true;
                isSurface[c] = true;
            }
            else if (face.count > 2) {
                LOG_ERROR() << "Non-manifold face detected."
                            << std::endl;
            }
        }

        // ----------------------------------------------------
        // 10. Set particle information
        // ----------------------------------------------------

        // Density = 1 in mesh-coordinate units.
        // Change this if your simulation uses a different density.
        for (std::size_t i = 0; i < numVertices; ++i) {
            positionInfos[i].SetMass(
                static_cast<float>(lumpedMass[i])
            );

            positionInfos[i].SetSurface(isSurface[i]);
        }

        // ----------------------------------------------------
        // 11. Upload the mesh into the solver
        // ----------------------------------------------------

        std::cout << "Loaded mesh: " << meshPath.string() << '\n';
        std::cout << "Vertices: " << positions.size() << '\n';
        std::cout << "Tetrahedra: " << tetras.size() << '\n';
        std::cout << "Unique edges: " << edges.size() << '\n';
        std::cout << "Exterior triangles: "
                  << triangles.size() << '\n';

        bodyid bid = AddBody(
            positions,
            velocities,
            distances,
            tetras,
            triangles,
            edges,
            positionInfos
        );

        gmsh::finalize();
        initialized = false;
    }
    catch (const std::exception& e) {
        LOG_ERROR() << "Failed to load tetrahedral mesh: "
                    << e.what() << std::endl;

        if (initialized) {
            gmsh::finalize();
        }
    }
}

