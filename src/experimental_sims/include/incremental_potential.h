
#pragma once

#include "base_integrator.h"
#include "color_utils.h"

#include <Eigen/Core>
#include <Eigen/Sparse>

#include <cmath>
#include <string>
#include <vector>
#include <iostream>

#include <Eigen/SparseCholesky>

class IncrementalPotential final
    : public BaseIntegrator {
public:

    explicit IncrementalPotential(
        IntegrationSettings& settings
    )
        : BaseIntegrator(settings)
    {
    }

    float3 getColor() override {
        return Colors::RGB;
    }

protected:
    void integratePositions(float dt) override {
        if (dt <= 0.0f || !std::isfinite(dt)) {
            return;
        }

        Eigen::VectorXd x = packPositions();

        // Current velocity
        Eigen::VectorXd v = packVelocities();

        // Predicted position using inertia only
        Eigen::VectorXd y = x + dt * v;

        Eigen::Vector3d g(0.0, -9.81, 0.0);

        for (size_t i = 0; i < positions.size(); ++i)
        {
            y.segment<3>(3*i) += dt * dt * g;
        }

        // This will eventually become the Newton iterate
        Eigen::VectorXd xNew = y;

        int iterationsDone = 0;

        constexpr int MaxNewtonIterations = 20;
        constexpr double GradientTolerance = 1e-6;
        constexpr double StepTolerance = 1e-8;

        for (int i = 0; i < MaxNewtonIterations; ++i)
        {
            Eigen::VectorXd g = gradient(xNew, y, dt);

            if (g.norm() < GradientTolerance)
                break;

            Eigen::VectorXd dx = newtonStep(xNew, y, g, dt);

            if (dx.norm() < StepTolerance * (1.0 + xNew.norm()))
                break;

            xNew += dx;

            iterationsDone++;
        }

        std::cout << "Iterations done: " << iterationsDone << std::endl;

        auto oldPositions = positions;
        auto oldVelocities = positions;

        unpackPositions(xNew);

       

        Eigen::VectorXd vNew = (xNew - x) / dt;
        unpackVelocities(vNew);
        

        positions[positions.size() - 1] = oldPositions[positions.size() - 1];
        velocities[positions.size() - 1] = oldVelocities[positions.size() - 1];
    }

    std::string getName() override {
        return
            "implicit euler";
    }

private:

    // minimization

    Eigen::VectorXd newtonStep(
        const Eigen::VectorXd& x,
        const Eigen::VectorXd& y,
        const Eigen::VectorXd& g,
        double dt) const
    {

        Eigen::SparseMatrix<double> H =
            hessian(x, dt);

        Eigen::SimplicialLDLT<
            Eigen::SparseMatrix<double>> solver;

        solver.compute(H);

        if (solver.info() != Eigen::Success)
        {
            std::cout << "Factorization failed\n";
            return Eigen::VectorXd::Zero(x.size());
        }

        Eigen::VectorXd dx =
            solver.solve(-g);

        if (solver.info() != Eigen::Success)
        {
            std::cout << "Linear solve failed\n";
            return Eigen::VectorXd::Zero(x.size());
        }

        return dx;
    }

    //hessian

    Eigen::SparseMatrix<double> hessian(
        const Eigen::VectorXd& x,
        double dt) const
    {
        return inertialHessian(x)
            + dt * dt *
            (elasticHessian(x)
            + groundHessian(x));
    }

    Eigen::SparseMatrix<double> inertialHessian(
        const Eigen::VectorXd& x) const
    {
        Eigen::SparseMatrix<double> H(x.size(), x.size());

        H.setIdentity();

        return H;
    }

    Eigen::SparseMatrix<double> elasticHessian(
        const Eigen::VectorXd& x) const
    {
        const int dofs = static_cast<int>(x.size());

        std::vector<Eigen::Triplet<double>> triplets;
        triplets.reserve(36 * getSprings().size());

        for (const Spring& spring : getSprings())
        {
            addSpringHessian(
                triplets,
                x,
                spring);
        }

        Eigen::SparseMatrix<double> H(dofs, dofs);

        H.setFromTriplets(
            triplets.begin(),
            triplets.end());

        return H;
    }

    Eigen::SparseMatrix<double> groundHessian(
        const Eigen::VectorXd& x) const
    {
        std::vector<Eigen::Triplet<double>> triplets;
        triplets.reserve(positions.size());

        for (size_t i = 0; i < positions.size(); ++i)
        {
            double y = x(3 * i + 1);

            if (y < settings.groundHeight)
            {
                triplets.emplace_back(
                    3 * i + 1,
                    3 * i + 1,
                    settings.groundStiffness);
            }
        }

        Eigen::SparseMatrix<double> H(
            x.size(),
            x.size());

        H.setFromTriplets(
            triplets.begin(),
            triplets.end());

        return H;
    }

    void addSpringHessian(
        std::vector<Eigen::Triplet<double>>& triplets,
        const Eigen::VectorXd& x,
        const Spring& spring) const
    {
        Eigen::Matrix<double,6,6> H =
            springHessian(x, spring);

        const int a = spring.particleA;
        const int b = spring.particleB;

        int dofs[6] =
        {
            3*a,
            3*a + 1,
            3*a + 2,

            3*b,
            3*b + 1,
            3*b + 2
        };

        for (int i = 0; i < 6; ++i)
        {
            for (int j = 0; j < 6; ++j)
            {
                triplets.emplace_back(
                    dofs[i],
                    dofs[j],
                    H(i,j));
            }
        }
    }



    Eigen::Matrix<double, 6, 6> springHessian(
        const Eigen::VectorXd& x,
        const Spring& spring) const
    {
        Eigen::Matrix<double,6,6> H =
            Eigen::Matrix<double,6,6>::Zero();

        Eigen::Matrix3d K =
            springStiffnessMatrix(x, spring);

        H.block<3,3>(0,0) =  K;
        H.block<3,3>(0,3) = -K;
        H.block<3,3>(3,0) = -K;
        H.block<3,3>(3,3) =  K;

        return H;
    }

    Eigen::Matrix3d springStiffnessMatrix(
        const Eigen::VectorXd& x,
        const Spring& spring) const
    {
        Eigen::Vector3d xa = particlePosition(x, spring.particleA);
        Eigen::Vector3d xb = particlePosition(x, spring.particleB);

        Eigen::Vector3d d = xa - xb;

        double length = d.norm();

        if (length < 1e-12)
        {
            return Eigen::Matrix3d::Zero();
        }

        Eigen::Vector3d n = d / length;

        Eigen::Matrix3d I =
            Eigen::Matrix3d::Identity();

        Eigen::Matrix3d outer =
            n * n.transpose();

        double stretch =
            length - spring.restLength;

        Eigen::Matrix3d K =
            settings.springStiffness *
            (
                outer
                +
                (stretch / length) * (I - outer)
            );

        return K;
}

    //gradient

    Eigen::VectorXd gradient(
        const Eigen::VectorXd& x,
        const Eigen::VectorXd& y,
        double dt) const
    {
        return inertialGradient(x, y)
            + dt * dt *
            (elasticGradient(x)
            + groundGradient(x));
    }

    Eigen::VectorXd elasticGradient(
        const Eigen::VectorXd& x) const
    {
        Eigen::VectorXd g =
            Eigen::VectorXd::Zero(x.size());

        for (const Spring& spring : getSprings())
        {
            addSpringGradient(g, x, spring);
        }

        return g;
    }

    Eigen::VectorXd groundGradient(
        const Eigen::VectorXd& x) const
    {
        Eigen::VectorXd g =
            Eigen::VectorXd::Zero(x.size());

        for (size_t i = 0; i < positions.size(); ++i)
        {
            double y = x(3 * i + 1);

            if (y < settings.groundHeight)
            {
                double penetration = settings.groundHeight - y;

                g(3 * i + 1) -=
                    settings.groundStiffness * penetration;
            }
        }

        return g;
    }

    void addSpringGradient(
        Eigen::VectorXd& gradient,
        const Eigen::VectorXd& x,
        const Spring& spring) const
    {
        Eigen::Vector3d xa = particlePosition(x, spring.particleA);

        Eigen::Vector3d xb = particlePosition(x, spring.particleB);

        Eigen::Vector3d d =
            xa - xb;

        double length =
            d.norm();

        if (length < 1e-12)
            return;

        Eigen::Vector3d n =
            d / length;

        Eigen::Vector3d force =
            settings.springStiffness *
            (length - spring.restLength) *
            n;

        gradient.segment<3>(3 * spring.particleA) += force;
        gradient.segment<3>(3 * spring.particleB) -= force;
    }

    Eigen::VectorXd inertialGradient(
        const Eigen::VectorXd& x,
        const Eigen::VectorXd& y) const
    {
        return x - y;
    }

    // energy and helpers
    double incrementalPotential(
        const Eigen::VectorXd& x,
        const Eigen::VectorXd& y,
        double dt) const
    {
        return inertialEnergy(x, y)
            + dt * dt * (elasticEnergy(x) + groundEnergy(x));
    }

    double inertialEnergy(
        const Eigen::VectorXd& x,
        const Eigen::VectorXd& y) const
    {
        return 0.5 * (x - y).squaredNorm();

        /*
            Notice how squaredNorm() computes
            (x−y)^T(x−y)
        */
    }

    double elasticEnergy(
        const Eigen::VectorXd& x) const
    {
        double energy = 0.0;

        for (const Spring& spring : getSprings())
        {
            energy += springEnergy(x, spring);
        }

        return energy;
    }

    double groundEnergy(const Eigen::VectorXd& x) const
    {
        double energy = 0.0;

        for (size_t i = 0; i < positions.size(); ++i)
        {
            double y = x(3 * i + 1);

            if (y < settings.groundHeight)
            {
                double penetration = settings.groundHeight - y;
                energy += 0.5 * settings.groundStiffness * penetration * penetration;
            }
        }

        return energy;
    }

    double springEnergy(
        const Eigen::VectorXd& x,
        const Spring& spring) const
    {
        Eigen::Vector3d xa = particlePosition(x, spring.particleA);

        Eigen::Vector3d xb = particlePosition(x, spring.particleB);


        double length =
            (xa - xb).norm();

        double stretch =
            length - spring.restLength;

        return 0.5 * settings.springStiffness * stretch * stretch;
    }

    inline Eigen::Vector3d particlePosition(
        const Eigen::VectorXd& x,
        int particle) const
    {
        return x.segment<3>(3 * particle);
    }

    inline void addParticleVector(
        Eigen::VectorXd& x,
        int particle,
        const Eigen::Vector3d& value) const
    {
        x.segment<3>(3 * particle) += value;
    }

    inline Eigen::Vector3d toEigen(const float3& v) const
    {
        return Eigen::Vector3d(v.x, v.y, v.z);
    }

    inline float3 fromEigen(const Eigen::Vector3d& v)
    {
        return float3(
            static_cast<float>(v.x()),
            static_cast<float>(v.y()),
            static_cast<float>(v.z()));
    }

    Eigen::VectorXd packPositions() const
    {
        Eigen::VectorXd x(3 * positions.size());

        for (size_t i = 0; i < positions.size(); ++i)
        {
            x.segment<3>(3 * i) = toEigen(positions[i]);
        }

        return x;
    }

    void unpackPositions(const Eigen::VectorXd& x)
    {
        for (size_t i = 0; i < positions.size(); ++i)
        {
            positions[i] = fromEigen(
                x.segment<3>(3 * i));
        }
    }

    void unpackVelocities(const Eigen::VectorXd& v)
    {
        for (size_t i = 0; i < velocities.size(); ++i)
        {
            velocities[i] = fromEigen(
                v.segment<3>(3 * i));
        }
    }

    Eigen::VectorXd packVelocities() const
    {
        Eigen::VectorXd v(3 * velocities.size());

        for (size_t i = 0; i < velocities.size(); ++i)
        {
            v.segment<3>(3 * i) = toEigen(velocities[i]);
        }

        return v;
    }
    
    
    
};
