#pragma once

#include "base_integrator.h"
#include "color_utils.h"
#include <iostream>
#include <vector>


class Path{
public:

    Path(const float3& position, const float3& velocity, const float3& force){
        this->position = position;
        this->velocity = velocity;
        this->force = force;

    }

    float3 position;
    float3 velocity;
    float3 force;

    std::vector<float3> path; // from order 3 and up


    float3 integrateFromPosition(float epsilon) const{
        std::vector<float> taylorSeriesCoefficients;

        taylorSeriesCoefficients.push_back(1); // 0!
        taylorSeriesCoefficients.push_back(1); // 1!
        taylorSeriesCoefficients.push_back(2); // 2!

        int pathSize = path.size();
        for(int i = 3; i < 3 + pathSize; i++){
            float last = taylorSeriesCoefficients.back();
            last *= i;
            taylorSeriesCoefficients.push_back(last);
        }

        for(int i = 0; i < taylorSeriesCoefficients.size(); i++){
            taylorSeriesCoefficients[i] = 1 / taylorSeriesCoefficients[i];
        }



        float3 newtonianPosition = position * taylorSeriesCoefficients[0]
            + velocity * epsilon * taylorSeriesCoefficients[1]
            + force * epsilon * epsilon * taylorSeriesCoefficients[2];

        float3 partialPosition = float3::Zero;
        float epsilonPow = epsilon * epsilon;

        for(int i = 0; i < path.size(); i++){
            epsilonPow *= epsilon;

            partialPosition = partialPosition
                + path[i] * epsilonPow * taylorSeriesCoefficients[3 + i];
        }

        return newtonianPosition + partialPosition;

    }

    float3 integrateFromPositionForDerivative(
        float epsilon,
        int derivativeOrder
    ) const
    {
        float3 result =
            position
            + velocity * epsilon;

        // derivativeOrder 0: estimating jerk.
        // Match TaylorIntegrator by stopping at velocity.
        if (derivativeOrder == 0) {
            return result;
        }

        float epsilonPower = epsilon * epsilon;
        float inverseFactorial = 1.0f / 2.0f;

        result += force * (epsilonPower * inverseFactorial);

        // derivativeOrder 1: estimating snap.
        // Match TaylorIntegrator by stopping at acceleration.
        if (derivativeOrder == 1) {
            return result;
        }

        /*
        * path[0] = jerk,   position order 3
        * path[1] = snap,   position order 4
        * path[2] = crackle, position order 5
        *
        * When estimating derivativeOrder N, include path entries only up to
        * path[N - 2]. Do not include the most recently calculated derivative.
        */
        for (int pathIndex = 0; pathIndex < derivativeOrder - 1 && pathIndex < static_cast<int>(path.size());
            ++pathIndex) {

            const int positionOrder = pathIndex + 3;

            epsilonPower *= epsilon;
            inverseFactorial /= static_cast<float>(positionOrder);

            result +=
                path[pathIndex]
                * (epsilonPower * inverseFactorial);
        }

        return result;
    }

    float3 integrateFromVelocity(float epsilon){

        std::vector<float> taylorSeriesCoefficients;

        taylorSeriesCoefficients.push_back(1); // 0!
        taylorSeriesCoefficients.push_back(1); // 1!
        taylorSeriesCoefficients.push_back(2); // 2!

        int pathSize = path.size();
        for(int i = 3; i < 3 + pathSize; i++){
            float last = taylorSeriesCoefficients.back();
            last *= i;
            taylorSeriesCoefficients.push_back(last);
        }

        for(int i = 0; i < taylorSeriesCoefficients.size(); i++){
            taylorSeriesCoefficients[i] = 1 / taylorSeriesCoefficients[i];
        }

        float3 newtonianVelocity = velocity * taylorSeriesCoefficients[0]
            + force * epsilon * taylorSeriesCoefficients[1];

        float3 partialVelocity = float3::Zero;
        float epsilonPow = epsilon;

        for(int i = 0; i < path.size(); i++){
            epsilonPow *= epsilon;

            partialVelocity = partialVelocity
                + path[i] * epsilonPow * taylorSeriesCoefficients[2 + i];
        }

        return newtonianVelocity + partialVelocity;

    }
};


class PathIntegrator final : public BaseIntegrator {
public:
    explicit PathIntegrator(
        IntegrationSettings& settings
    )
        : BaseIntegrator(settings)
    {
    }

    float3 getColor() override{
        return Colors::RGB;
    }
protected:
    void integratePath(float dt) {
        if (dt <= 0.0f) {
            return;
        }

        std::vector<float3> forces = forceAtPositions(positions);

        std::vector<Path> paths;

        for(int i = 0; i < positions.size(); i++){
            paths.push_back(Path(positions[i], velocities[i], forces[i]));
        }

        const int iterations = 3;
        const float pathEpsilon = 0.001;

        for (int derivativeOrder = 0; derivativeOrder < iterations; ++derivativeOrder) {

            std::vector<float3> positionsBackward2;
            std::vector<float3> positionsBackward1;
            std::vector<float3> positionsForward1;
            std::vector<float3> positionsForward2;

            positionsBackward2.reserve(paths.size());
            positionsBackward1.reserve(paths.size());
            positionsForward1.reserve(paths.size());
            positionsForward2.reserve(paths.size());

            for (const Path& path : paths) {
                positionsBackward2.push_back(
                    path.integrateFromPositionForDerivative(
                        -2.0f * pathEpsilon,
                        derivativeOrder
                    )
                );

                positionsBackward1.push_back(
                    path.integrateFromPositionForDerivative(
                        -pathEpsilon,
                        derivativeOrder
                    )
                );

                positionsForward1.push_back(
                    path.integrateFromPositionForDerivative(
                        pathEpsilon,
                        derivativeOrder
                    )
                );

                positionsForward2.push_back(
                    path.integrateFromPositionForDerivative(
                        2.0f * pathEpsilon,
                        derivativeOrder
                    )
                );
            }
            /*
            for (const Path& path : paths) {
                positionsBackward2.push_back(
                    path.integrateFromPosition(-2.0f * pathEpsilon)
                );

                positionsBackward1.push_back(
                    path.integrateFromPosition(-pathEpsilon)
                );

                positionsForward1.push_back(
                    path.integrateFromPosition(pathEpsilon)
                );

                positionsForward2.push_back(
                    path.integrateFromPosition(2.0f * pathEpsilon)
                );
            }*/

            const std::vector<float3> forceBackward2 =
                forceAtPositions(positionsBackward2);

            const std::vector<float3> forceBackward1 =
                forceAtPositions(positionsBackward1);

            const std::vector<float3> forceForward1 =
                forceAtPositions(positionsForward1);

            const std::vector<float3> forceForward2 =
                forceAtPositions(positionsForward2);

            for (std::size_t p = 0; p < paths.size(); ++p) {
                float3 derivative = float3::Zero;

                switch (derivativeOrder) {
                    case 0:
                        derivative = firstCentralDifference(
                            forceBackward1[p],
                            forceForward1[p],
                            pathEpsilon
                        );
                        break;

                    case 1:
                        derivative = secondCentralDifference(
                            forceBackward1[p],
                            forces[p],
                            forceForward1[p],
                            pathEpsilon
                        );
                        break;

                    case 2:
                        derivative = thirdCentralDifference(
                            forceBackward2[p],
                            forceBackward1[p],
                            forceForward1[p],
                            forceForward2[p],
                            pathEpsilon
                        );
                        break;

                    case 3:
                        derivative = fourthCentralDifference(
                            forceBackward2[p],
                            forceBackward1[p],
                            forces[p],
                            forceForward1[p],
                            forceForward2[p],
                            pathEpsilon
                        );
                        break;
                }

                paths[p].path.push_back(derivative);
            }
        }


        for(int i = 0; i < positions.size(); i++){
            positions[i] = paths[i].integrateFromPosition(dt);
            velocities[i] = paths[i].integrateFromVelocity(dt);
        }

    }

    static float3 firstCentralDifference(
        const float3& backward1,
        const float3& forward1,
        float h)
    {
        return (forward1 - backward1) / (2.0f * h);
    }

    static float3 secondCentralDifference(
        const float3& backward1,
        const float3& center,
        const float3& forward1,
        float h)
    {
        return (
            forward1
            - center * 2.0f
            + backward1
        ) / (h * h);
    }

    static float3 thirdCentralDifference(
        const float3& backward2,
        const float3& backward1,
        const float3& forward1,
        const float3& forward2,
        float h)
    {
        const float h3 = h * h * h;

        return (
            forward2
            - forward1 * 2.0f
            + backward1 * 2.0f
            - backward2
        ) / (2.0f * h3);
    }

    static float3 fourthCentralDifference(
        const float3& backward2,
        const float3& backward1,
        const float3& center,
        const float3& forward1,
        const float3& forward2,
        float h)
    {
        const float h2 = h * h;
        const float h4 = h2 * h2;

        return (
            backward2
            - backward1 * 4.0f
            + center * 6.0f
            - forward1 * 4.0f
            + forward2
        ) / h4;
    }

    


    void integratePositions(float dt) override
    {
        if (dt <= 0.0f) {
            return;
        }

        integratePath(dt);



        
        /*const std::vector<float3> accelerations =
            forceAtPositions(positions);

        const std::vector<float3> jerks =
            calculateJerk(
                positions,
                velocities,
                numDiffEpsilon
            );

        const std::vector<float3> snaps =
            calculateSnap(
                positions,
                velocities,
                accelerations,
                numDiffEpsilon
            );

        const float dt2 = dt * dt;
        const float dt3 = dt2 * dt;
        const float dt4 = dt3 * dt;

        for (std::size_t i = 0; i < positions.size(); ++i) {
            const float3 position = positions[i];
            const float3 velocity = velocities[i];
            const float3 acceleration = accelerations[i];
            const float3 jerk = jerks[i];
            const float3 snap = snaps[i];

            positions[i] =
                position
                + velocity     * dt
                + acceleration * (0.5f * dt2)
                + jerk         * ((1.0f / 6.0f) * dt3)
                + snap         * ((1.0f / 24.0f) * dt4)
                ;

            velocities[i] =
                velocity
                + acceleration * dt
                + jerk         * (0.5f * dt2)
                + snap         * ((1.0f / 6.0f) * dt3)
                ;
        }*/
        
        
    }

    std::string getName() override{
        return "path integral";

    }

    std::vector<float3> calculateJerk(
        const std::vector<float3>& particlePositions,
        const std::vector<float3>& particleVelocities,
        float epsilon
    ) const
    {
        const std::size_t count =
            particlePositions.size();

        std::vector<float3> positionsForward =
            particlePositions;

        std::vector<float3> positionsBackward =
            particlePositions;


        bool has0Velocity = false;

        for (std::size_t i = 0; i < count; ++i) {
            float3 velocity = particleVelocities[i];
            
            float speed = float3::length(velocity);

            if(speed < 0.000001){
                has0Velocity = true;
                break;
            }

            float3 velocityDir = velocity / speed;

            
            positionsForward[i] +=
                speed * velocityDir * epsilon; // speed needs to be taken into consideration

            positionsBackward[i] -=
                speed * velocityDir * epsilon;

        }

        std::vector<float3> result(
            count,
            float3::Zero
        );

        if(has0Velocity){
            std::cout << "!!! 0 velocity speed" << std::endl;

            return result;

        }

        const std::vector<float3> accelerationForward =
            forceAtPositions(
                positionsForward
            );

        const std::vector<float3> accelerationBackward =
            forceAtPositions(
                positionsBackward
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
        float epsilon
    ) const
    {
        const std::size_t count = particlePositions.size();

        if (particleVelocities.size() != count ||
            particleAccelerations.size() != count ||
            epsilon <= 0.0f) {
            return std::vector<float3>(count, float3::Zero);
        }

        std::vector<float3> positionsForward = particlePositions;
        std::vector<float3> positionsBackward = particlePositions;

        const float epsilon2 = epsilon * epsilon;

        for (std::size_t i = 0; i < count; ++i) {
            positionsForward[i] =
                particlePositions[i]
                + particleVelocities[i] * epsilon
                + particleAccelerations[i] * (0.5f * epsilon2);

            positionsBackward[i] =
                particlePositions[i]
                - particleVelocities[i] * epsilon
                + particleAccelerations[i] * (0.5f * epsilon2);
        }

        const std::vector<float3> accelerationForward =
            forceAtPositions(positionsForward);

        const std::vector<float3> accelerationBackward =
            forceAtPositions(positionsBackward);

        const float inverseEpsilonSquared = 1.0f / epsilon2;

        std::vector<float3> result(count, float3::Zero);

        for (std::size_t i = 0; i < count; ++i) {
            result[i] =
                (
                    accelerationForward[i]
                    - particleAccelerations[i] * 2.0f
                    + accelerationBackward[i]
                ) * inverseEpsilonSquared;
        }

        return result;
    }
};