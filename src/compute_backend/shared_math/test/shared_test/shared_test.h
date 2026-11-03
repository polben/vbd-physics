#pragma once

#include "compute_utilities.h"
#include "double_math.h"
#include "ipc_solver.h"
#include <gtest/gtest.h>


namespace SharedMath{

    static inline void ASSERT_DVEC3(dvec3 a, dvec3 b, double etol = 1e-10, std::string* msg = nullptr){
        ASSERT_NEAR(a.x, b.x, etol) << (msg == nullptr ? "" : *msg);
        ASSERT_NEAR(a.y, b.y, etol) << (msg == nullptr ? "" : *msg);
        ASSERT_NEAR(a.z, b.z, etol) << (msg == nullptr ? "" : *msg);

    }

    static inline void ASSERT_DMAT3(dmat3 a, dmat3 b, double etol = 1e-10){
        ASSERT_DVEC3(a.c0, b.c0, etol);
        ASSERT_DVEC3(a.c1, b.c1, etol);
        ASSERT_DVEC3(a.c2, b.c2, etol);
    }

    struct SystemData
    {
        std::vector<dvec3> currentPositions;
        std::vector<dvec3> initPositions;
        std::vector<dvec3> initVelocities;
        std::vector<double> masses;
        std::vector<grabconstraint> grabs;
        std::vector<tetrahedron> tets;
        std::vector<spring> springs;
    };

    static inline void SetSystemData(IpcSolver* solver, const SystemData& data){
        const auto& bm = solver->BufferManager();

        ComputeUtilities::ensureBuffer<dvec3>(solver->GetIpcUtils()->GetX(), data.currentPositions.size(), bm);
        ComputeUtilities::ensureBuffer<double>(solver->GetIpcUtils()->GetM(), data.currentPositions.size(), bm);

        bm->setData(solver->POSITION, data.initPositions);
        bm->setData(solver->GetIpcUtils()->GetX(), data.currentPositions);
        bm->setData(solver->VELOCITY, data.initVelocities);
        bm->setData(solver->GetIpcUtils()->GetM(), data.masses);
        bm->setData(solver->GRAB_CONSTRAINTS, data.grabs);
        bm->setData(solver->TETRAS, data.tets);
        bm->setData(solver->DISTANCE, data.springs);
    }

    static inline SystemData CreateUniformGrid(int gridSize, double scale = 1.0)
    {
        if (gridSize < 2)
            throw std::invalid_argument("gridSize must be >= 2");

        if (scale <= 0.0)
            throw std::invalid_argument("scale must be > 0");

        SystemData data;

        const int n = gridSize;
        const double spacing = scale;
        const int numParticles = n * n * n;

        data.initPositions.reserve(numParticles);
        data.currentPositions.reserve(numParticles);
        data.initVelocities.reserve(numParticles);
        data.masses.reserve(numParticles);

        auto idx = [n](int x, int y, int z) -> int
        {
            return x + n * (y + n * z);
        };

        // --------------------------------------------------
        // 1. Generate particles
        // --------------------------------------------------

        for (int z = 0; z < n; ++z)
        {
            for (int y = 0; y < n; ++y)
            {
                for (int x = 0; x < n; ++x)
                {
                    dvec3 pos(
                        x * spacing,
                        y * spacing + 2.0 * spacing,
                        z * spacing
                    );

                    data.initPositions.push_back(pos);

                    // Perturb current positions deterministically.
                    data.currentPositions.push_back(
                        pos + dvec3(
                            0.03 * spacing * (y + 1),
                            0.02 * spacing * (x + 1),
                        -0.01 * spacing * (z + 1)
                        )
                    );

                    data.initVelocities.push_back(
                        dvec3(
                            0.1 * (x + 1),
                        -0.05 * (y + 1),
                            0.08 * (z + 1)
                        )
                    );

                    data.masses.push_back(
                        1.0 + 0.25 * (x + y + z)
                    );
                }
            }
        }

        // --------------------------------------------------
        // 2. Generate springs
        // --------------------------------------------------

        auto addSpring = [&](int a, int b)
        {
            const double restLength =
                length(data.initPositions[a] - data.initPositions[b]);

            data.springs.push_back({
                a,
                b,
                static_cast<float>(restLength / 2.0),
                0.0f
            });
        };

        for (int z = 0; z < n; ++z)
        {
            for (int y = 0; y < n; ++y)
            {
                for (int x = 0; x < n; ++x)
                {
                    const int a = idx(x, y, z);

                    // Axis-aligned springs.
                    if (x + 1 < n)
                        addSpring(a, idx(x + 1, y, z));

                    if (y + 1 < n)
                        addSpring(a, idx(x, y + 1, z));

                    if (z + 1 < n)
                        addSpring(a, idx(x, y, z + 1));

                    // Face diagonals.
                    if (x + 1 < n && y + 1 < n)
                        addSpring(a, idx(x + 1, y + 1, z));

                    if (x + 1 < n && z + 1 < n)
                        addSpring(a, idx(x + 1, y, z + 1));

                    if (y + 1 < n && z + 1 < n)
                        addSpring(a, idx(x, y + 1, z + 1));
                }
            }
        }

        // --------------------------------------------------
        // 3. Generate tetrahedra
        // --------------------------------------------------

        auto addTet = [&](int a, int b, int c, int d)
        {
            const dvec3& p0 = data.initPositions[a];
            const dvec3& p1 = data.initPositions[b];
            const dvec3& p2 = data.initPositions[c];
            const dvec3& p3 = data.initPositions[d];

            const double restVolume = std::abs(
                dot(
                    p1 - p0,
                    cross(p2 - p0, p3 - p0)
                )
            ) / 6.0;

            data.tets.push_back({
                a, b, c, d, restVolume / 2.0
            });
        };

        for (int z = 0; z + 1 < n; ++z)
        {
            for (int y = 0; y + 1 < n; ++y)
            {
                for (int x = 0; x + 1 < n; ++x)
                {
                    const int a = idx(x,     y,     z);
                    const int b = idx(x + 1, y,     z);
                    const int c = idx(x + 1, y + 1, z);
                    const int d = idx(x,     y + 1, z);

                    const int A = idx(x,     y,     z + 1);
                    const int B = idx(x + 1, y,     z + 1);
                    const int C = idx(x + 1, y + 1, z + 1);
                    const int D = idx(x,     y + 1, z + 1);

                    // Five tetrahedra per cube.
                    addTet(a, b, d, A);
                    addTet(b, c, d, C);
                    addTet(b, d, A, C);
                    addTet(b, A, B, C);
                    addTet(d, A, C, D);
                }
            }
        }

        // --------------------------------------------------
        // 4. Generate grab constraints
        // --------------------------------------------------

        auto addGrab = [&](unsigned int targetIndex, const dvec3& offset)
        {
            grabconstraint gc{};
            gc.targetIndex = targetIndex;
            gc.targetPos = data.initPositions[targetIndex] + offset;
            data.grabs.push_back(gc);
        };

        addGrab(
            idx(0, 0, 0),
            dvec3(0.2 * spacing, 0.1 * spacing, 0.0)
        );

        addGrab(
            idx(n - 1, n - 1, n - 1),
            dvec3(-0.1 * spacing, 0.0, 0.2 * spacing)
        );

        return data;
    }
}