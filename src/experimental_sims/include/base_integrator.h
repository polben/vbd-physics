#pragma once

#include "user_input.h"
#include "graphics_data.h"
#include "scalars_math.h"
#include "dual_numbers.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iostream>
#include <map>
#include <string>
#include <vector>

struct Spring {
    int particleA;
    int particleB;
    float restLength;
};

class IntegrationSettings {
public:
    IntegrationSettings(
        float deltaTime,
        float stiffness
    )
        : deltaTime(deltaTime),
          springStiffness(stiffness),
          groundStiffness(stiffness),
          groundHeight(0.0f),
          gravity(0.0f, -9.81f, 0.0f)
    {
    }

    float deltaTime;
    float springStiffness;
    float groundStiffness;
    float groundHeight;
    float3 gravity;
};

class BaseIntegrator {
public:
    float graphicalParticleSize = 0.1f;
    std::vector<std::vector<float3>> positionHistory;
    bool addGroundForce = true;
    float smoothingWidth = 0.001f;
    bool drawPastTrajectories = false;
    bool drawFutureTrajectories = false;
    bool manualStepping = false;

    explicit BaseIntegrator(
        IntegrationSettings& integrationSettings
    )
        : settings(integrationSettings)
    {

        //init_freefall();
        //init(int3(7, 2, 2),0.5f,float3(0.0f, 4, 0.0f));
        initCubeWithChain(int3(4, 4, 4),0.5f,float3(0, 14, 0.0f), 10, 0.5, true, true, false);

    }

    virtual ~BaseIntegrator() = default;

    void step(float frameDeltaTime, UserInput* input)
    {
        if(positionHistory.empty() && drawPastTrajectories){
            positionHistory.push_back(positions);
        }

        realTime += frameDeltaTime;

        if (realTime < 1.0f) {
            return;
        }

        if (realTime > 2.0f) {
            realTime -= 1.0f;

            std::cout
                << "-------- ["
                << energy()
                << ","
                << getName()
                << "] total velocity (mass = 1)"
                << std::endl;
        }

        if(manualStepping){
            if(input->middleMouseReleased){
                integratePositions(settings.deltaTime);

            }
        }else{
            constexpr float maximumFrameTime = 0.1f;

            frameDeltaTime =
                std::min(
                    frameDeltaTime,
                    maximumFrameTime
                );

            simulationAccumulator += frameDeltaTime;


            while (
                simulationAccumulator >= settings.deltaTime
            ) {
                integratePositions(settings.deltaTime);
                
                if(drawPastTrajectories){
                    positionHistory.push_back(positions);
                }



                simulationAccumulator -=
                    settings.deltaTime;
            }
        }
    }

    virtual float3 getColor() = 0;

    std::vector<float3>& getPositions()
    {
        return positions;
    }

    const std::vector<float3>& getPositions() const
    {
        return positions;
    }

    std::vector<Spring>& getSprings()
    {
        return springs;
    }

    const std::vector<Spring>& getSprings() const
    {
        return springs;
    }

    float positionSize() const
    {
        return graphicalParticleSize;
    }

    virtual GraphicsData drawIntegrationTrajectories() {return GraphicsData(); };

protected:
    virtual void integratePositions(float dt) = 0;
    virtual std::string getName() = 0;

    // ========================================================
    // Ordinary force evaluation
    // ========================================================

    std::vector<float3> forceAtPositions(
        const std::vector<float3>& particlePositions
    ) const
    {
        const std::size_t count =
            particlePositions.size();

        std::vector<float3> result(
            count,
            settings.gravity
        );

        const std::vector<float3> groundForces =
            groundForcesAtPositions(
                particlePositions
            );

        const std::vector<float3> springForces =
            springForcesAtPositions(
                particlePositions
            );

        for (std::size_t i = 0; i < count; ++i) {
            if(addGroundForce){
                result[i] += groundForces[i];
            }
            result[i] += springForces[i];
        }

        return result;
    }

    // ========================================================
    // Arbitrary-order dual force evaluation
    // ========================================================

    template<std::size_t Order>
    std::vector<DualN3<Order>> forceAtPositionsDual(
        const std::vector<DualN3<Order>>& particlePositions
    ) const
    {
        using DualScalar = DualN<Order>;
        using DualVector = DualN3<Order>;

        const std::size_t count =
            particlePositions.size();

        const DualVector gravity{
            DualScalar{settings.gravity.x},
            DualScalar{settings.gravity.y},
            DualScalar{settings.gravity.z}
        };

        std::vector<DualVector> result(
            count,
            gravity
        );

        const std::vector<DualVector> groundForces =
            groundForcesAtPositionsDual<Order>(
                particlePositions
            );

        const std::vector<DualVector> springForces =
            springForcesAtPositionsDual<Order>(
                particlePositions
            );

        for (std::size_t i = 0; i < count; ++i) {
            if(addGroundForce){

                result[i] += groundForces[i];
            }
            result[i] += springForces[i];
        }

        return result;
    }

    float energy() const
    {
        float sumMagnitude = 0.0f;

        for (const float3& velocity : velocities) {
            sumMagnitude +=
                float3::length(velocity);
        }

        return sumMagnitude;
    }

protected:
    std::vector<Spring> springs;
    std::vector<float3> positions;
    std::vector<float3> velocities;

    IntegrationSettings settings;

private:
    float realTime = 0.0f;
    float simulationAccumulator = 0.0f;

    // ========================================================
    // Ordinary scalar helpers
    // ========================================================

    float smoothPositivePart(
        float value,
        float smoothingWidth
    ) const
    {
        if (smoothingWidth <= 0.0f) {
            return value > 0.0f
                ? value
                : 0.0f;
        }

        return 0.5f * (
            value
            + std::sqrt(
                value * value
                + smoothingWidth * smoothingWidth
            )
        );
    }

    // ========================================================
    // Dual scalar helpers
    // ========================================================

    template<std::size_t Order>
    DualN<Order> smoothPositivePartDual(
        const DualN<Order>& value,
        float smoothingWidth
    ) const
    {
        using DualScalar = DualN<Order>;

        if (smoothingWidth <= 0.0f) {
            return value.derivative(0) > 0.0f
                ? value
                : DualScalar{0.0f};
        }

        return 0.5f * (
            value
            + sqrt(
                value * value
                + smoothingWidth * smoothingWidth
            )
        );
    }

    // ========================================================
    // Ordinary ground forces
    // ========================================================

    std::vector<float3> groundForcesAtPositions(
        const std::vector<float3>& particlePositions
    ) const
    {
        const std::size_t count =
            particlePositions.size();

        std::vector<float3> result(
            count,
            float3::Zero
        );

        

        for (std::size_t i = 0; i < count; ++i) {
            const float particleBottom =
                particlePositions[i].y;

            const float penetration =
                settings.groundHeight
                - particleBottom;

            const float smoothPenetration =
                smoothPositivePart(
                    penetration,
                    smoothingWidth
                );

            result[i].y =
                settings.groundStiffness
                * smoothPenetration;
        }

        return result;
    }

    // ========================================================
    // Arbitrary-order dual ground forces
    // ========================================================

    template<std::size_t Order>
    std::vector<DualN3<Order>>
    groundForcesAtPositionsDual(
        const std::vector<DualN3<Order>>& particlePositions
    ) const
    {
        using DualScalar = DualN<Order>;
        using DualVector = DualN3<Order>;

        const std::size_t count =
            particlePositions.size();

        std::vector<DualVector> result(
            count,
            DualVector{}
        );


        for (std::size_t i = 0; i < count; ++i) {
            const DualScalar penetration =
                settings.groundHeight
                - particlePositions[i].y;

            result[i].y =
                settings.groundStiffness
                * smoothPositivePartDual<Order>(
                    penetration,
                    smoothingWidth
                );
        }

        return result;
    }

    // ========================================================
    // Ordinary spring forces
    // ========================================================

    std::vector<float3> springForcesAtPositions(
        const std::vector<float3>& particlePositions
    ) const
    {
        const std::size_t count =
            particlePositions.size();

        std::vector<float3> result(
            count,
            float3::Zero
        );

        constexpr float minimumLength =
            0.000001f;

        for (const Spring& spring : springs) {
            const std::size_t particleA =
                static_cast<std::size_t>(
                    spring.particleA
                );

            const std::size_t particleB =
                static_cast<std::size_t>(
                    spring.particleB
                );

            if (
                particleA >= count ||
                particleB >= count
            ) {
                continue;
            }

            const float3 displacement =
                particlePositions[particleB]
                - particlePositions[particleA];

            const float springLength =
                displacement.length();

            if (
                !std::isfinite(springLength) ||
                springLength <= minimumLength
            ) {
                continue;
            }

            const float3 direction =
                displacement / springLength;

            const float extension =
                springLength
                - spring.restLength;

            const float forceMagnitude =
                settings.springStiffness
                * extension;

            const float3 springForce =
                direction
                * forceMagnitude;

            result[particleA] += springForce;
            result[particleB] -= springForce;
        }

        return result;
    }

    // ========================================================
    // Arbitrary-order dual spring forces
    // ========================================================

    template<std::size_t Order>
    std::vector<DualN3<Order>>
    springForcesAtPositionsDual(
        const std::vector<DualN3<Order>>& particlePositions
    ) const
    {
        using DualScalar = DualN<Order>;
        using DualVector = DualN3<Order>;

        const std::size_t count =
            particlePositions.size();

        std::vector<DualVector> result(
            count,
            DualVector{}
        );

        constexpr float minimumLength =
            0.000001f;

        constexpr float minimumLengthSquared =
            minimumLength * minimumLength;

        for (const Spring& spring : springs) {
            const std::size_t particleA =
                static_cast<std::size_t>(
                    spring.particleA
                );

            const std::size_t particleB =
                static_cast<std::size_t>(
                    spring.particleB
                );

            if (
                particleA >= count ||
                particleB >= count
            ) {
                continue;
            }

            const DualVector displacement =
                particlePositions[particleB]
                - particlePositions[particleA];

            const DualScalar squaredLength =
                lengthSquared(displacement);

            const float primalSquaredLength =
                squaredLength.derivative(0);

            /*
             * Test the primal squared length before sqrt.
             *
             * This prevents:
             * - sqrt(0)
             * - division by zero during normalization
             * - assertions caused by coincident particles
             */
            if (
                !std::isfinite(primalSquaredLength) ||
                primalSquaredLength <= minimumLengthSquared
            ) {
                continue;
            }

            const DualScalar springLength =
                sqrt(squaredLength);

            const DualVector direction =
                displacement / springLength;

            const DualScalar extension =
                springLength
                - spring.restLength;

            const DualScalar forceMagnitude =
                settings.springStiffness
                * extension;

            const DualVector springForce =
                direction
                * forceMagnitude;

            result[particleA] += springForce;
            result[particleB] -= springForce;
        }

        return result;
    }

    // ========================================================
    // Simulation initialization
    // ========================================================

    void init_freefall(){
        positions.clear();
        velocities.clear();
        springs.clear();




        positions.push_back(float3(0, 1, 0));
        velocities.push_back(float3(0.1, 1, 0) * 10);


    }


    void initCubeWithChain(
        const int3& dimensions,
        float cubeSpacing,
        const float3& center,
        int chainLength,
        float chainSpacing,
        bool axisEdges = true,
        bool faceDiagonals = true,
        bool bodyDiagonals = false
    )
    {
        // Build the cube exactly as before
        init(
            dimensions,
            cubeSpacing,
            center,
            axisEdges,
            faceDiagonals,
            bodyDiagonals);

        if (chainLength <= 0)
            return;

        // Attach to the corner (Nx-1, Ny-1, Nz-1)
        const int corner =
            (dimensions.x - 1)
            + dimensions.x * (
                (dimensions.y - 1)
                + dimensions.y * (dimensions.z - 1));

        const float3 direction(0.0f, -1.0f, 0.0f);

        int previous = corner;

        for (int i = 0; i < chainLength; ++i)
        {
            float3 position =
                positions[corner]
                + direction * ((i + 1) * chainSpacing);

            positions.push_back(position);
            velocities.push_back(float3::Zero);

            int current =
                static_cast<int>(positions.size()) - 1;

            springs.push_back({
                previous,
                current,
                chainSpacing
            });

            previous = current;
        }
    }
    


    void init(
        const int3& dimensions,
        float spacing,
        const float3& center,
        bool axisEdges = true,
        bool faceDiagonals = true,
        bool bodyDiagonals = false
    )
    {
        std::map<std::pair<int,int>, Spring> springMap;


        auto addSpring = [&](const Spring& spring, int particleA, int particleB)
        {
            int a = std::min(particleA, particleB);
            int b = std::max(particleA, particleB);

            std::pair<int, int> edge{a, b};

            auto it = springMap.find(edge);
            if(it == springMap.end()){
                springMap[edge] = spring;
            }
        };


        positions.clear();
        velocities.clear();
        springs.clear();

        if (
            dimensions.x <= 0 ||
            dimensions.y <= 0 ||
            dimensions.z <= 0 ||
            spacing <= 0.0f
        ) {
            return;
        }

        const int particleCount =
            dimensions.x
            * dimensions.y
            * dimensions.z;

        positions.reserve(
            static_cast<std::size_t>(particleCount)
        );

        velocities.reserve(
            static_cast<std::size_t>(particleCount)
        );

        const float3 gridSize(
            static_cast<float>(
                dimensions.x - 1
            ) * spacing,
            static_cast<float>(
                dimensions.y - 1
            ) * spacing,
            static_cast<float>(
                dimensions.z - 1
            ) * spacing
        );

        const float3 gridMinimum =
            center
            - gridSize * 0.5f;

        const auto particleIndex =
            [&dimensions](
                int x,
                int y,
                int z
            ) {
                return
                    x
                    + dimensions.x * (
                        y
                        + dimensions.y * z
                    );
            };

        for (
            int z = 0;
            z < dimensions.z;
            ++z
        ) {
            for (
                int y = 0;
                y < dimensions.y;
                ++y
            ) {
                for (
                    int x = 0;
                    x < dimensions.x;
                    ++x
                ) {
                    positions.emplace_back(
                        gridMinimum.x
                            + static_cast<float>(x)
                                * spacing,

                        gridMinimum.y
                            + static_cast<float>(y)
                                * spacing,

                        gridMinimum.z
                            + static_cast<float>(z)
                                * spacing
                    );

                    velocities.emplace_back(
                        float3::Zero
                    );
                }
            }
        }

        constexpr float sqrt2 = 1.41421356237f;
        constexpr float sqrt3 = 1.73205080757f;

        for (int z = 0; z < dimensions.z; ++z)
        {
            for (int y = 0; y < dimensions.y; ++y)
            {
                for (int x = 0; x < dimensions.x; ++x)
                {
                    const int p = particleIndex(x, y, z);

                    //
                    // Axis edges
                    //
                    if (axisEdges)
                    {
                        if (x + 1 < dimensions.x)
                        {
                            Spring s({
                                p,
                                particleIndex(x + 1, y, z),
                                spacing
                            });
                            addSpring(s, p, particleIndex(x + 1, y, z));
                        }

                        if (y + 1 < dimensions.y)
                        {
                            Spring s({
                                p,
                                particleIndex(x, y + 1, z),
                                spacing
                            });
                            addSpring(s, p, particleIndex(x, y + 1, z));
                        }

                        if (z + 1 < dimensions.z)
                        {
                            Spring s({
                                p,
                                particleIndex(x, y, z + 1),
                                spacing
                            });
                            addSpring(s, p, particleIndex(x, y, z + 1));
                        }
                    }

                    //
                    // Face diagonals
                    //
                    if (faceDiagonals)
                    {
                        // XY
                        if (x + 1 < dimensions.x &&
                            y + 1 < dimensions.y)
                        {
                            Spring s({
                                particleIndex(x, y, z),
                                particleIndex(x + 1, y + 1, z),
                                spacing * sqrt2
                            });
                            addSpring(s,
                                particleIndex(x, y, z),
                                particleIndex(x + 1, y + 1, z));

                            Spring s2({
                                particleIndex(x + 1, y, z),
                                particleIndex(x, y + 1, z),
                                spacing * sqrt2
                            });
                            addSpring(s2,
                                particleIndex(x + 1, y, z),
                                particleIndex(x, y + 1, z));
                        }

                        // XZ
                        if (x + 1 < dimensions.x &&
                            z + 1 < dimensions.z)
                        {
                            Spring s({
                                particleIndex(x, y, z),
                                particleIndex(x + 1, y, z + 1),
                                spacing * sqrt2
                            });
                            addSpring(s,
                                particleIndex(x, y, z),
                                particleIndex(x + 1, y, z + 1));

                            Spring s2({
                                particleIndex(x + 1, y, z),
                                particleIndex(x, y, z + 1),
                                spacing * sqrt2
                            });
                            addSpring(s2,
                                particleIndex(x + 1, y, z),
                                particleIndex(x, y, z + 1));
                        }

                        // YZ
                        if (y + 1 < dimensions.y &&
                            z + 1 < dimensions.z)
                        {
                            Spring s({
                                particleIndex(x, y, z),
                                particleIndex(x, y + 1, z + 1),
                                spacing * sqrt2
                            });
                            addSpring(s,
                                particleIndex(x, y, z),
                                particleIndex(x, y + 1, z + 1));

                            Spring s2({
                                particleIndex(x, y + 1, z),
                                particleIndex(x, y, z + 1),
                                spacing * sqrt2
                            });
                            addSpring(s2,
                                particleIndex(x, y + 1, z),
                                particleIndex(x, y, z + 1));
                        }
                    }

                    //
                    // Body diagonals
                    //
                    if (bodyDiagonals)
                    {
                        if (x + 1 < dimensions.x &&
                            y + 1 < dimensions.y &&
                            z + 1 < dimensions.z)
                        {
                            Spring s({
                                particleIndex(x, y, z),
                                particleIndex(x + 1, y + 1, z + 1),
                                spacing * sqrt3
                            });
                            addSpring(s,
                                particleIndex(x, y, z),
                                particleIndex(x + 1, y + 1, z + 1));

                            Spring s2({
                                particleIndex(x + 1, y, z),
                                particleIndex(x, y + 1, z + 1),
                                spacing * sqrt3
                            });
                            addSpring(s2,
                                particleIndex(x + 1, y, z),
                                particleIndex(x, y + 1, z + 1));

                            Spring s3({
                                particleIndex(x, y + 1, z),
                                particleIndex(x + 1, y, z + 1),
                                spacing * sqrt3
                            });
                            addSpring(s3,
                                particleIndex(x, y + 1, z),
                                particleIndex(x + 1, y, z + 1));

                            Spring s4({
                                particleIndex(x + 1, y + 1, z),
                                particleIndex(x, y, z + 1),
                                spacing * sqrt3
                            });
                            addSpring(s4,
                                particleIndex(x + 1, y + 1, z),
                                particleIndex(x, y, z + 1));
                        }
                    }
                }
            }
        }


        springs.clear();

        for (const auto& [edgeKey, spring] : springMap)
        {
            springs.push_back(spring);
        }

    }
};