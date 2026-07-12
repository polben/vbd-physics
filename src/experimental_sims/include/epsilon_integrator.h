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

template<std::size_t DualOrder>
class DualIntegrator final : public BaseIntegrator {
public:
    explicit DualIntegrator(IntegrationSettings& settings)
        : BaseIntegrator(settings) {}

    float3 getColor() override {
        return Colors::Magenta;
    }

protected:
    using DualScalar = DualN<DualOrder>;
    using DualVector = DualN3<DualOrder>;

    void integratePositions(float dtFloat) override {
        const double dt = static_cast<double>(dtFloat);

        if (dt <= 0.0 || !std::isfinite(dt)) {
            return;
        }

        const std::size_t count = positions.size();

        if (velocities.size() != count) {
            return;
        }

        std::vector<DualVector> trajectories;
        trajectories.reserve(count);

        for (std::size_t i = 0; i < count; ++i) {
            trajectories.push_back(
                makeTrajectory<DualOrder>(positions[i], velocities[i])
            );
        }

        if constexpr (DualOrder >= 2) {
            for (std::size_t trajectoryOrder = 2;
                 trajectoryOrder <= DualOrder;
                 ++trajectoryOrder) {
                const std::vector<DualVector> partialForceJets =
                    this->template forceAtPositionsDual<DualOrder>(
                        trajectories
                    );

                if (partialForceJets.size() != count) {
                    return;
                }

                const std::size_t requiredForceOrder =
                    trajectoryOrder - 2;

                for (std::size_t i = 0; i < count; ++i) {
                    trajectories[i].setDerivative(
                        trajectoryOrder,
                        partialForceJets[i].derivative(
                            requiredForceOrder
                        )
                    );
                }
            }
        }

        const std::vector<DualVector> forceJets =
            this->template forceAtPositionsDual<DualOrder>(
                trajectories
            );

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

            DualDouble3 nextPosition{
                static_cast<double>(positions[i].x)
                    + static_cast<double>(velocities[i].x) * dt,
                static_cast<double>(positions[i].y)
                    + static_cast<double>(velocities[i].y) * dt,
                static_cast<double>(positions[i].z)
                    + static_cast<double>(velocities[i].z) * dt
            };

            DualDouble3 nextVelocity{
                static_cast<double>(velocities[i].x),
                static_cast<double>(velocities[i].y),
                static_cast<double>(velocities[i].z)
            };

            for (std::size_t forceOrder = 0;
                 forceOrder <= DualOrder;
                 ++forceOrder) {
                const DualDouble3 forceDerivative =
                    forceJets[i].derivative(forceOrder);

                const std::size_t positionPower = forceOrder + 2;
                const std::size_t velocityPower = forceOrder + 1;

                const double positionCoefficient =
                    dualIntegerPower(dt, positionPower)
                    / dualFactorial(positionPower);

                const double velocityCoefficient =
                    dualIntegerPower(dt, velocityPower)
                    / dualFactorial(velocityPower);

                nextPosition.x +=
                    forceDerivative.x * positionCoefficient;
                nextPosition.y +=
                    forceDerivative.y * positionCoefficient;
                nextPosition.z +=
                    forceDerivative.z * positionCoefficient;

                nextVelocity.x +=
                    forceDerivative.x * velocityCoefficient;
                nextVelocity.y +=
                    forceDerivative.y * velocityCoefficient;
                nextVelocity.z +=
                    forceDerivative.z * velocityCoefficient;
            }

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

            nextPositions[i] = toFloat3(nextPosition);
            nextVelocities[i] = toFloat3(nextVelocity);
        }

        positions = std::move(nextPositions);
        velocities = std::move(nextVelocities);
    }

    std::string getName() override {
        return
            "dual taylor order "
            + std::to_string(DualOrder + 2)
            + " (double)";
    }

private:
    static bool finiteVector(const float3& value) {
        return
            std::isfinite(value.x) &&
            std::isfinite(value.y) &&
            std::isfinite(value.z);
    }

    static bool finiteVector(const DualDouble3& value) {
        return
            std::isfinite(value.x) &&
            std::isfinite(value.y) &&
            std::isfinite(value.z);
    }

    static float3 toFloat3(const DualDouble3& value) {
        return {
            static_cast<float>(value.x),
            static_cast<float>(value.y),
            static_cast<float>(value.z)
        };
    }

    static void reportInvalidJet(
        std::size_t particle,
        const DualVector& jet
    ) {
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