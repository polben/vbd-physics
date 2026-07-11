#pragma once

#include "circle_renderer.h"
#include "color_utils.h"
#include "grid_renderer.h"
#include "interface_renderer.h"
#include "line_renderer.h"
#include "camera.h"

#include "scalars_math.h"
#include "window.h"

#include <vector>

class Taylor : public Window {

public:
    Taylor(
        int width = 1200,
        int height = 980,
        const std::string& title = "Particle Simulation"
    )
        : Window(width, height, title),
          gridRenderer(this),
          lineRenderer(this),
          circleRenderer(this)
    {
        camera.resize(width, height);
        camera.setPosition(float3(0, 1, 5));

        /*initCloth(
            int2(20, 20),
            0.45f,
            float3(0.0f, 3.0f, 0.0f)
        );*/

        init(
            int3(20, 5, 5),
            0.45f,
            float3(0.0f, 5.0f, 0.0f)
        );
    }

private:
    struct Spring {
        int particleA;
        int particleB;
        float restLength;
    };

    std::vector<float3> positions;
    std::vector<float3> velocities;
    std::vector<float3> forces;
    std::vector<float3> jerks;
    std::vector<float3> snaps;
    std::vector<Spring> springs;
    std::vector<bool> fixedParticles;

    static constexpr float groundHeight = 0.0f;

    static constexpr float particleRadius = 0.055f;
    static constexpr float gravity = -9.81f;
    static constexpr float groundStiffness = 100000.0f;

    static constexpr float springStiffness = 420000.0f;
    static constexpr float linearDrag = 0;

    static constexpr float fixedDeltaTime = 0.01f;
    int substeps = 10;
    float simulationAccumulator = 0.0f;

protected:
    

    int onUpdate(float deltaTime) override
    {
        lineRenderer.clear();
        circleRenderer.clear();

        simulationAccumulator += deltaTime;

        if (simulationAccumulator >= fixedDeltaTime) {
            const int safeSubsteps =
                substeps > 0 ? substeps : 1;

            const float substepDeltaTime =
                fixedDeltaTime /
                static_cast<float>(safeSubsteps);

            for (int i = 0; i < safeSubsteps; ++i) {
                //stepSim_velocity_verlet(substepDeltaTime);
                stepSim(substepDeltaTime);
            }

            simulationAccumulator -= fixedDeltaTime;

            // Never build up more than one pending simulation frame.
            if (simulationAccumulator > fixedDeltaTime) {
                simulationAccumulator = fixedDeltaTime;
            }
        }

        GraphicsData graphics;

        for (const float3& position : positions) {
            graphics.addCircle(
                position,
                particleRadius,
                Colors::Orange
            );
        }

        for (const Spring& spring : springs) {
            graphics.addLine(
                positions[spring.particleA],
                positions[spring.particleB],
                Colors::Purple
            );
        }

        lineRenderer.loadGraphicsData(graphics);
        circleRenderer.loadGraphicsData(graphics);

        std::cout << "taylor springs: " << springs.size() << std::endl;
        return 0;
    }

    void stepSim(float deltaTime)
    {
        if (deltaTime <= 0.0f) {
            return;
        }

        forces = calculateForces(
            positions,
            velocities
        );

        constexpr float derivativeEpsilon = 0.00001f;

        jerks = calculateJerk(
            positions,
            velocities,
            forces,
            derivativeEpsilon
        );

        snaps = calculateSnap(
            positions,
            velocities,
            forces,
            jerks,
            derivativeEpsilon
        );

        const float dt = deltaTime;
        const float dt2 = dt * dt;
        const float dt3 = dt2 * dt;
        const float dt4 = dt3 * dt;

        for (std::size_t i = 0; i < positions.size(); ++i) {
            if (i < fixedParticles.size() &&
                fixedParticles[i]) {
                velocities[i] = float3::Zero;
                continue;
            }

            float3 acceleration = forces[i];
            float3 jerk = jerks[i];
            float3 snap = snaps[i];

            

            positions[i] = positions[i]
                + velocities[i] * dt
                + acceleration * (0.5f * dt2)
                + jerk * (dt3 / 6.0f)
                + snap * (dt4 / 24.0f)
                ;

            velocities[i] = velocities[i]
                + acceleration * dt
                + jerk * (0.5f * dt2)
                + snap * (dt3 / 6.0f)
                ;
        }
    }

    //For a stiff spring lattice, the biggest improvement is to remove finite-difference jerk and snap and use velocity Verlet / kick–drift–kick.
    void stepSim_velocity_verlet(float deltaTime)
    {
        if (deltaTime <= 0.0f || positions.empty()) {
            return;
        }

        const float halfDt = 0.5f * deltaTime;

        // Acceleration at the beginning of the step.
        const std::vector<float3> acceleration0 =
            calculateForces(positions, velocities);

        // First half velocity update, then position update.
        for (std::size_t i = 0; i < positions.size(); ++i) {
            const bool fixed =
                i < fixedParticles.size() && fixedParticles[i];

            if (fixed) {
                velocities[i] = float3::Zero;
                continue;
            }

            velocities[i] += acceleration0[i] * halfDt;
            positions[i] += velocities[i] * deltaTime;
        }

        // Acceleration using the new particle positions.
        const std::vector<float3> acceleration1 =
            calculateForces(positions, velocities);

        // Complete the velocity update.
        for (std::size_t i = 0; i < velocities.size(); ++i) {
            const bool fixed =
                i < fixedParticles.size() && fixedParticles[i];

            if (fixed) {
                velocities[i] = float3::Zero;
                continue;
            }

            velocities[i] += acceleration1[i] * halfDt;
        }

        forces = acceleration1;
    }

    std::vector<float3> calculateForces(
        const std::vector<float3>& particlePositions,
        const std::vector<float3>& particleVelocities
    ) const
    {
        const std::size_t count = particlePositions.size();

        if (particleVelocities.size() != count) {
            return std::vector<float3>(
                count,
                float3::Zero
            );
        }

        std::vector<float3> result(
            count,
            float3(0.0f, gravity, 0.0f)
        );

        // Global air drag.
        for (std::size_t i = 0; i < count; ++i) {
            result[i] -= particleVelocities[i] * linearDrag;
        }

        // Ground contact.

        for (std::size_t i = 0; i < count; ++i) {
            const float particleBottom =
                particlePositions[i].y - particleRadius;

            if (particleBottom < groundHeight) {
                const float penetration =
                    groundHeight - particleBottom;

                result[i].y +=
                    groundStiffness * penetration;

            }
        }

        for (const Spring& spring : springs) {
            const std::size_t particleA =
                static_cast<std::size_t>(spring.particleA);

            const std::size_t particleB =
                static_cast<std::size_t>(spring.particleB);

            if (particleA >= count ||
                particleB >= count) {
                continue;
            }

            const float3 displacement =
                particlePositions[particleB]
                - particlePositions[particleA];

            const float length = displacement.length();

            constexpr float minimumLength = 0.000001f;

            if (length <= minimumLength) {
                continue;
            }

            const float3 direction =
                displacement / length;

            const float extension =
                length - spring.restLength;

            const float3 relativeVelocity =
                particleVelocities[particleB]
                - particleVelocities[particleA];

            const float velocityAlongSpring =
                float3::dot(relativeVelocity, direction);

            constexpr float springDamping = 0.0f;

            const float forceMagnitude =
                springStiffness * extension
                + springDamping * velocityAlongSpring;

            const float3 springForce =
                direction * forceMagnitude;

            result[particleA] += springForce;
            result[particleB] -= springForce;
        }

        return result;
    }

    std::vector<float3> calculateJerk(
        const std::vector<float3>& particlePositions,
        const std::vector<float3>& particleVelocities,
        const std::vector<float3>& particleAccelerations,
        float epsilon
    ) const
    {
        const std::size_t count =
            particlePositions.size();

        if (particleVelocities.size() != count ||
            particleAccelerations.size() != count ||
            epsilon <= 0.0f) {
            return std::vector<float3>(
                count,
                float3::Zero
            );
        }

        std::vector<float3> positionsForward =
            particlePositions;

        std::vector<float3> positionsBackward =
            particlePositions;

        std::vector<float3> velocitiesForward =
            particleVelocities;

        std::vector<float3> velocitiesBackward =
            particleVelocities;

        for (std::size_t i = 0; i < count; ++i) {
            positionsForward[i] +=
                particleVelocities[i] * epsilon;

            positionsBackward[i] -=
                particleVelocities[i] * epsilon;

            velocitiesForward[i] +=
                particleAccelerations[i] * epsilon;

            velocitiesBackward[i] -=
                particleAccelerations[i] * epsilon;
        }

        const std::vector<float3> accelerationForward =
            calculateForces(
                positionsForward,
                velocitiesForward
            );

        const std::vector<float3> accelerationBackward =
            calculateForces(
                positionsBackward,
                velocitiesBackward
            );

        std::vector<float3> result(
            count,
            float3::Zero
        );

        const float inverseDifference =
            1.0f / (2.0f * epsilon);

        for (std::size_t i = 0; i < count; ++i) {
            result[i] =
                (accelerationForward[i]
                - accelerationBackward[i])
                * inverseDifference;
        }

        return result;
    }

    std::vector<float3> calculateSnap(
        const std::vector<float3>& particlePositions,
        const std::vector<float3>& particleVelocities,
        const std::vector<float3>& particleAccelerations,
        const std::vector<float3>& particleJerks,
        float epsilon
    ) const
    {
        const std::size_t count =
            particlePositions.size();

        if (particleVelocities.size() != count ||
            particleAccelerations.size() != count ||
            particleJerks.size() != count ||
            epsilon <= 0.0f) {
            return std::vector<float3>(
                count,
                float3::Zero
            );
        }

        std::vector<float3> positionsForward =
            particlePositions;

        std::vector<float3> positionsBackward =
            particlePositions;

        std::vector<float3> velocitiesForward =
            particleVelocities;

        std::vector<float3> velocitiesBackward =
            particleVelocities;

        const float epsilonSquared =
            epsilon * epsilon;

        const float halfEpsilonSquared =
            0.5f * epsilonSquared;

        for (std::size_t i = 0; i < count; ++i) {
            positionsForward[i] =
                particlePositions[i]
                + particleVelocities[i] * epsilon
                + particleAccelerations[i]
                    * halfEpsilonSquared;

            positionsBackward[i] =
                particlePositions[i]
                - particleVelocities[i] * epsilon
                + particleAccelerations[i]
                    * halfEpsilonSquared;

            velocitiesForward[i] =
                particleVelocities[i]
                + particleAccelerations[i] * epsilon
                + particleJerks[i]
                    * halfEpsilonSquared;

            velocitiesBackward[i] =
                particleVelocities[i]
                - particleAccelerations[i] * epsilon
                + particleJerks[i]
                    * halfEpsilonSquared;
        }

        const std::vector<float3> accelerationForward =
            calculateForces(
                positionsForward,
                velocitiesForward
            );

        const std::vector<float3> accelerationBackward =
            calculateForces(
                positionsBackward,
                velocitiesBackward
            );

        const std::vector<float3> jerkForward =
            calculateJerk(
                positionsForward,
                velocitiesForward,
                accelerationForward,
                epsilon
            );

        const std::vector<float3> jerkBackward =
            calculateJerk(
                positionsBackward,
                velocitiesBackward,
                accelerationBackward,
                epsilon
            );

        std::vector<float3> result(
            count,
            float3::Zero
        );

        const float inverseDifference =
            1.0f / (2.0f * epsilon);

        for (std::size_t i = 0; i < count; ++i) {
            result[i] =
                (jerkForward[i] - jerkBackward[i])
                * inverseDifference;
        }

        return result;
    }

public:
    

    void init(
        const int3& dimensions = int3(3, 3, 3),
        float spacing = 0.5f,
        const float3& center = float3(0.0f, 2.0f, 0.0f)
    )
    {
        positions.clear();
        velocities.clear();
        forces.clear();
        jerks.clear();
        springs.clear();
        fixedParticles.clear();

        if (dimensions.x <= 0 ||
            dimensions.y <= 0 ||
            dimensions.z <= 0 ||
            spacing <= 0.0f) {
            return;
        }

        const int particleCount =
            dimensions.x * dimensions.y * dimensions.z;

        positions.reserve(particleCount);
        velocities.reserve(particleCount);
        forces.reserve(particleCount);
        jerks.reserve(particleCount);
        fixedParticles.reserve(particleCount);

        const float3 gridSize(
            static_cast<float>(dimensions.x - 1) * spacing,
            static_cast<float>(dimensions.y - 1) * spacing,
            static_cast<float>(dimensions.z - 1) * spacing
        );

        const float3 gridMinimum =
            center - gridSize * 0.5f;

        const auto particleIndex =
            [&dimensions](int x, int y, int z) {
                return x
                    + dimensions.x * (
                        y + dimensions.y * z
                    );
            };

        for (int z = 0; z < dimensions.z; ++z) {
            for (int y = 0; y < dimensions.y; ++y) {
                for (int x = 0; x < dimensions.x; ++x) {
                    positions.emplace_back(
                        gridMinimum.x
                            + static_cast<float>(x) * spacing,
                        gridMinimum.y
                            + static_cast<float>(y) * spacing,
                        gridMinimum.z
                            + static_cast<float>(z) * spacing
                    );

                    velocities.emplace_back(float3::Zero);
                    forces.emplace_back(float3::Zero);
                    jerks.emplace_back(float3::Zero);
                    fixedParticles.push_back(false);
                }
            }
        }

        for (int z = 0; z < dimensions.z; ++z) {
            for (int y = 0; y < dimensions.y; ++y) {
                for (int x = 0; x < dimensions.x; ++x) {
                    const int particle =
                        particleIndex(x, y, z);

                    if (x + 1 < dimensions.x) {
                        springs.push_back({
                            particle,
                            particleIndex(x + 1, y, z),
                            spacing
                        });
                    }

                    if (y + 1 < dimensions.y) {
                        springs.push_back({
                            particle,
                            particleIndex(x, y + 1, z),
                            spacing
                        });
                    }

                    if (z + 1 < dimensions.z) {
                        springs.push_back({
                            particle,
                            particleIndex(x, y, z + 1),
                            spacing
                        });
                    }

                    /*DIAGONALS*/
                    constexpr float sqrt2 = 1.41421356237f;
                    constexpr float sqrt3 = 1.73205080757f;

                    // XY face diagonals.
                    if (x + 1 < dimensions.x &&
                        y + 1 < dimensions.y) {

                        springs.push_back({
                            particleIndex(x, y, z),
                            particleIndex(x + 1, y + 1, z),
                            spacing * sqrt2
                        });

                        springs.push_back({
                            particleIndex(x + 1, y, z),
                            particleIndex(x, y + 1, z),
                            spacing * sqrt2
                        });
                    }

                    // XZ face diagonals.
                    if (x + 1 < dimensions.x &&
                        z + 1 < dimensions.z) {

                        springs.push_back({
                            particleIndex(x, y, z),
                            particleIndex(x + 1, y, z + 1),
                            spacing * sqrt2
                        });

                        springs.push_back({
                            particleIndex(x + 1, y, z),
                            particleIndex(x, y, z + 1),
                            spacing * sqrt2
                        });
                    }

                    // YZ face diagonals.
                    if (y + 1 < dimensions.y &&
                        z + 1 < dimensions.z) {

                        springs.push_back({
                            particleIndex(x, y, z),
                            particleIndex(x, y + 1, z + 1),
                            spacing * sqrt2
                        });

                        springs.push_back({
                            particleIndex(x, y + 1, z),
                            particleIndex(x, y, z + 1),
                            spacing * sqrt2
                        });
                    }
                    /*/DIAGONALS*/
                }
            }
        }


        

        simulationAccumulator = 0.0f;
    }

    void initCloth(
    const int2& dimensions = int2(12, 12),
    float spacing = 0.2f,
    const float3& center = float3(0.0f, 3.0f, 0.0f)
    )
    {
        positions.clear();
        velocities.clear();
        forces.clear();
        jerks.clear();
        springs.clear();
        fixedParticles.clear();

        if (dimensions.x <= 0 ||
            dimensions.y <= 0 ||
            spacing <= 0.0f) {
            return;
        }

        const int particleCount =
            dimensions.x * dimensions.y;

        positions.reserve(particleCount);
        velocities.reserve(particleCount);
        forces.reserve(particleCount);
        jerks.reserve(particleCount);
        fixedParticles.reserve(particleCount);

        const float width =
            static_cast<float>(dimensions.x - 1) * spacing;

        const float depth =
            static_cast<float>(dimensions.y - 1) * spacing;

        const float startX = center.x - width * 0.5f;
        const float startZ = center.z - depth * 0.5f;

        const auto particleIndex =
            [&dimensions](int x, int z) {
                return x + dimensions.x * z;
            };

        for (int z = 0; z < dimensions.y; ++z) {
            for (int x = 0; x < dimensions.x; ++x) {
                positions.emplace_back(
                    startX + static_cast<float>(x) * spacing,
                    center.y,
                    startZ + static_cast<float>(z) * spacing
                );

                velocities.emplace_back(float3::Zero);
                forces.emplace_back(float3::Zero);
                jerks.emplace_back(float3::Zero);

                // Fix the entire edge at z == 0.
                fixedParticles.push_back(z == 0);
            }
        }

        constexpr float diagonalScale = 1.41421356237f;

        for (int z = 0; z < dimensions.y; ++z) {
            for (int x = 0; x < dimensions.x; ++x) {
                const int particle =
                    particleIndex(x, z);

                // Structural spring along X.
                if (x + 1 < dimensions.x) {
                    springs.push_back({
                        particle,
                        particleIndex(x + 1, z),
                        spacing
                    });
                }

                // Structural spring along Z.
                if (z + 1 < dimensions.y) {
                    springs.push_back({
                        particle,
                        particleIndex(x, z + 1),
                        spacing
                    });
                }

                // Shear springs.
                if (x + 1 < dimensions.x &&
                    z + 1 < dimensions.y) {
                    springs.push_back({
                        particle,
                        particleIndex(x + 1, z + 1),
                        spacing * diagonalScale
                    });
                }

                if (x > 0 &&
                    z + 1 < dimensions.y) {
                    springs.push_back({
                        particle,
                        particleIndex(x - 1, z + 1),
                        spacing * diagonalScale
                    });
                }

                /*// Bending springs spanning two particles.
                if (x + 2 < dimensions.x) {
                    springs.push_back({
                        particle,
                        particleIndex(x + 2, z),
                        spacing * 2.0f
                    });
                }

                if (z + 2 < dimensions.y) {
                    springs.push_back({
                        particle,
                        particleIndex(x, z + 2),
                        spacing * 2.0f
                    });
                }*/
            }
        }

        simulationAccumulator = 0.0f;
    }
private:
    Camera camera;
    GridRenderer gridRenderer;
    LineRenderer lineRenderer;
    CircleRenderer circleRenderer;

protected:
    std::vector<InterfaceRenderer*> get3DRenderers() override
    {
        return {
            &gridRenderer,
            &lineRenderer,
            &circleRenderer
        };
    }

    Camera* getCamera() override
    {
        return &camera;
    }
};