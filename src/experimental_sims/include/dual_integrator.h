#pragma once

#include "base_integrator.h"
#include "color_utils.h"
#include "dual_numbers.h"

#include <cmath>
#include <cstddef>
#include <iostream>
#include <string>
#include <utility>
#include <vector>

// DualOrder 0 -> Taylor order 2.
// DualOrder 1 -> Taylor order 3.
// DualOrder 2 -> Taylor order 4.
template<std::size_t DualOrder>
class DualIntegrator final : public BaseIntegrator {
public:
    explicit DualIntegrator(IntegrationSettings& settings)
        : BaseIntegrator(settings)
    {
    }

    float3 getColor() override
    {
        return Colors::Magenta;
    }

    GraphicsData drawIntegrationTrajectories() override
    {
        GraphicsData graphics;

        if (!drawFutureTrajectories ||
            positions.empty() ||
            velocities.size() != positions.size()) {
            return graphics;
        }

        const std::vector<DualVector> forceJets =
            buildForceJets();

        if (forceJets.size() != positions.size()) {
            return graphics;
        }

        const double dt =
            static_cast<double>(settings.deltaTime);

        if (dt <= 0.0 || !std::isfinite(dt)) {
            return graphics;
        }

        for (std::size_t particle = 0;
            particle < positions.size();
            ++particle) {
            if (!finiteVector(positions[particle]) ||
                !finiteVector(velocities[particle]) ||
                !forceJets[particle].isFinite()) {
                continue;
            }

            // P0 = x
            DualDouble3 partialPosition{
                static_cast<double>(positions[particle].x),
                static_cast<double>(positions[particle].y),
                static_cast<double>(positions[particle].z)
            };

            float3 previous =
                toFloat3(partialPosition);

            // P1 = x + v * dt
            partialPosition.x +=
                static_cast<double>(velocities[particle].x) * dt;

            partialPosition.y +=
                static_cast<double>(velocities[particle].y) * dt;

            partialPosition.z +=
                static_cast<double>(velocities[particle].z) * dt;

            float3 current =
                toFloat3(partialPosition);

            appendTrajectoryLine(
                graphics,
                previous,
                current,
                Colors::White
            );

            previous = current;

            /*
            * Add one force-derivative term at a time:
            *
            * forceOrder 0: acceleration * dt^2 / 2!
            * forceOrder 1: acceleration' * dt^3 / 3!
            * forceOrder 2: acceleration'' * dt^4 / 4!
            * ...
            */
            for (std::size_t forceOrder = 0;
                forceOrder <= DualOrder;
                ++forceOrder) {
                const DualDouble3 forceDerivative =
                    forceJets[particle].derivative(forceOrder);

                const std::size_t positionPower =
                    forceOrder + 2;

                const double coefficient =
                    dualIntegerPower(dt, positionPower)
                    / dualFactorial(positionPower);

                partialPosition.x +=
                    forceDerivative.x * coefficient;

                partialPosition.y +=
                    forceDerivative.y * coefficient;

                partialPosition.z +=
                    forceDerivative.z * coefficient;

                if (!finiteVector(partialPosition)) {
                    break;
                }

                current =
                    toFloat3(partialPosition);

                appendTrajectoryLine(
                    graphics,
                    previous,
                    current,
                    trajectoryOrderColor(forceOrder)
                );

                previous = current;
            }
        }

        return graphics;
    }

    static float3 trajectoryOrderColor(
        std::size_t forceOrder
    )
    {
        switch (forceOrder) {
            case 0:
                // Acceleration term.
                return Colors::Yellow;

            case 1:
                // First acceleration derivative.
                return Colors::Cyan;

            case 2:
                return Colors::Orange;

            case 3:
                return Colors::Green;

            case 4:
                return Colors::Pink;

            default:
                return Colors::RGB;
        }
    }

protected:
    using DualScalar = DualN<DualOrder>;
    using DualVector = DualN3<DualOrder>;

    void integratePositions(float dtFloat) override
    {
        const double dt =
            static_cast<double>(dtFloat);

        if (dt <= 0.0 || !std::isfinite(dt)) {
            return;
        }

        const std::size_t count =
            positions.size();

        if (velocities.size() != count) {
            return;
        }

        const std::vector<DualVector> forceJets =
            buildForceJets();

        if (forceJets.size() != count) {
            return;
        }

        std::vector<float3> nextPositions(count);
        std::vector<float3> nextVelocities(count);

        for (std::size_t i = 0; i < count; ++i) {
            if (!forceJets[i].isFinite() ||
                !finiteVector(positions[i]) ||
                !finiteVector(velocities[i])) {
                reportInvalidJet(i, forceJets[i]);
                return;
            }

            const DualDouble3 nextPosition =
                evaluatePositionDouble(
                    i,
                    forceJets[i],
                    dt
                );

            const DualDouble3 nextVelocity =
                evaluateVelocityDouble(
                    i,
                    forceJets[i],
                    dt
                );

            if (!finiteVector(nextPosition) ||
                !finiteVector(nextVelocity)) {
                std::cerr
                    << "DualIntegrator<"
                    << DualOrder
                    << "> became unstable at particle "
                    << i
                    << '\n';

                return;
            }

            nextPositions[i] =
                toFloat3(nextPosition);

            nextVelocities[i] =
                toFloat3(nextVelocity);
        }

        positions = std::move(nextPositions);
        velocities = std::move(nextVelocities);
    }

    std::string getName() override
    {
        return
            "dual taylor order "
            + std::to_string(DualOrder + 2)
            + " (double)";
    }

private:
    /*
     * Constructs the complete acceleration jet for the current state.
     *
     * This contains the logic that was previously embedded directly in
     * integratePositions(). Both stepping and rendering now use exactly
     * the same Taylor approximation.
     */
    std::vector<DualVector> buildForceJets() const
    {
        const std::size_t count =
            positions.size();

        if (velocities.size() != count) {
            return {};
        }

        std::vector<DualVector> trajectories;
        trajectories.reserve(count);

        for (std::size_t i = 0; i < count; ++i) {
            if (!finiteVector(positions[i]) ||
                !finiteVector(velocities[i])) {
                return {};
            }

            trajectories.push_back(
                makeTrajectory<DualOrder>(
                    positions[i],
                    velocities[i]
                )
            );
        }

        /*
         * x'' = force(x)
         *
         * To determine x^(trajectoryOrder), evaluate the force jet
         * using all trajectory derivatives known so far, then take
         * force^(trajectoryOrder - 2).
         */
        if constexpr (DualOrder >= 2) {
            for (std::size_t trajectoryOrder = 2;
                 trajectoryOrder <= DualOrder;
                 ++trajectoryOrder) {
                const std::vector<DualVector> partialForceJets =
                    this->template forceAtPositionsDual<DualOrder>(
                        trajectories
                    );

                if (partialForceJets.size() != count) {
                    return {};
                }

                const std::size_t requiredForceOrder =
                    trajectoryOrder - 2;

                for (std::size_t i = 0; i < count; ++i) {
                    if (!partialForceJets[i].isFinite()) {
                        return {};
                    }

                    trajectories[i].setDerivative(
                        trajectoryOrder,
                        partialForceJets[i].derivative(
                            requiredForceOrder
                        )
                    );
                }
            }
        }

        return this->template forceAtPositionsDual<DualOrder>(
            trajectories
        );
    }

    /*
     * Evaluates:
     *
     * x(t) = x0 + v0 t
     *      + a(0) t^2 / 2!
     *      + a'(0) t^3 / 3!
     *      + ...
     */
    DualDouble3 evaluatePositionDouble(
        std::size_t particle,
        const DualVector& forceJet,
        double time
    ) const
    {
        DualDouble3 result{
            static_cast<double>(positions[particle].x)
                + static_cast<double>(velocities[particle].x) * time,

            static_cast<double>(positions[particle].y)
                + static_cast<double>(velocities[particle].y) * time,

            static_cast<double>(positions[particle].z)
                + static_cast<double>(velocities[particle].z) * time
        };

        for (std::size_t forceOrder = 0;
             forceOrder <= DualOrder;
             ++forceOrder) {
            const DualDouble3 forceDerivative =
                forceJet.derivative(forceOrder);

            const std::size_t positionPower =
                forceOrder + 2;

            const double coefficient =
                dualIntegerPower(time, positionPower)
                / dualFactorial(positionPower);

            result.x +=
                forceDerivative.x * coefficient;

            result.y +=
                forceDerivative.y * coefficient;

            result.z +=
                forceDerivative.z * coefficient;
        }

        return result;
    }

    /*
     * Evaluates the derivative of the position polynomial:
     *
     * v(t) = v0
     *      + a(0) t
     *      + a'(0) t^2 / 2!
     *      + ...
     */
    DualDouble3 evaluateVelocityDouble(
        std::size_t particle,
        const DualVector& forceJet,
        double time
    ) const
    {
        DualDouble3 result{
            static_cast<double>(velocities[particle].x),
            static_cast<double>(velocities[particle].y),
            static_cast<double>(velocities[particle].z)
        };

        for (std::size_t forceOrder = 0;
             forceOrder <= DualOrder;
             ++forceOrder) {
            const DualDouble3 forceDerivative =
                forceJet.derivative(forceOrder);

            const std::size_t velocityPower =
                forceOrder + 1;

            const double coefficient =
                dualIntegerPower(time, velocityPower)
                / dualFactorial(velocityPower);

            result.x +=
                forceDerivative.x * coefficient;

            result.y +=
                forceDerivative.y * coefficient;

            result.z +=
                forceDerivative.z * coefficient;
        }

        return result;
    }

    float3 evaluatePosition(
        std::size_t particle,
        const DualVector& forceJet,
        double time
    ) const
    {
        return toFloat3(
            evaluatePositionDouble(
                particle,
                forceJet,
                time
            )
        );
    }

    /*
     * Adapt this function to graphics_data.h.
     *
     * Keeping the GraphicsData-specific code isolated here means the
     * integration and polynomial code does not need to change.
     */
    static void appendTrajectoryLine(
        GraphicsData& graphics,
        const float3& start,
        const float3& end,
        const float3& color
    )
    {
        /*
         * Replace this body with the API used by GraphicsData.
         *
         * Possible examples:
         *
         *     graphics.addLine(start, end, color);
         *
         * Or, for a raw indexed-line representation:
         *
         *     const unsigned int first =
         *         static_cast<unsigned int>(graphics.positions.size());
         *
         *     graphics.positions.push_back(start);
         *     graphics.positions.push_back(end);
         *     graphics.colors.push_back(color);
         *     graphics.colors.push_back(color);
         *     graphics.indices.push_back(first);
         *     graphics.indices.push_back(first + 1);
         */

        graphics.addLine(start, end, color);
    }

    static bool finiteVector(const float3& value)
    {
        return
            std::isfinite(value.x) &&
            std::isfinite(value.y) &&
            std::isfinite(value.z);
    }

    static bool finiteVector(const DualDouble3& value)
    {
        return
            std::isfinite(value.x) &&
            std::isfinite(value.y) &&
            std::isfinite(value.z);
    }

    static float3 toFloat3(const DualDouble3& value)
    {
        return {
            static_cast<float>(value.x),
            static_cast<float>(value.y),
            static_cast<float>(value.z)
        };
    }

    static void reportInvalidJet(
        std::size_t particle,
        const DualVector& jet
    )
    {
        std::cerr
            << "Invalid force jet for particle "
            << particle
            << " in DualIntegrator<"
            << DualOrder
            << ">:\n"
            << jet
            << '\n';
    }
};