#pragma once

#include "window.h"
#include "camera.h"
#include "grid_renderer.h"
#include "line_renderer.h"
#include "circle_renderer.h"
#include "interface_renderer.h"
#include "scalars_math.h"

#include <cstddef>
#include <string>
#include <vector>

struct SpringMassParticle
{
    float3 position;
    float3 velocity;
    float mass = 1.0f;
    float radius = 0.15f;
    bool fixed = false;
};

struct Spring
{
    int a = 0;
    int b = 0;

    float restLength = 1.0f;
    float stiffness = 10000.0f;
    float damping = 0.0f;
};

struct SpringMassState
{
    std::vector<float3> positions;
    std::vector<float3> velocities;
};

SpringMassState makeState(size_t count);

SpringMassState addStates(
    const SpringMassState& a,
    const SpringMassState& b
);

SpringMassState subtractStates(
    const SpringMassState& a,
    const SpringMassState& b
);

SpringMassState scaleState(
    const SpringMassState& state,
    float scale
);

class SpringMassWindow : public Window
{
public:
    // ---------------------------------------------------------------------
    // Prototype / script area
    // Tweak these values and methods while experimenting.
    // ---------------------------------------------------------------------

    float3 gravity = float3(0.0f, -9.81f, 0.0f);

    float simulationDt = 0.05f;
    int maxCatchUpFrames = 8;

    int referenceSubsteps = 20;

    // Taylor order:
    //
    // 0 = y(t + dt) ~= y(t)
    // 1 = y(t + dt) ~= y + y' dt
    // 2 = y(t + dt) ~= y + y' dt + y'' dt^2 / 2
    // 3 = includes jerk
    // 4 = includes snap
    //
    // Higher values become expensive and can become numerically fragile.
    int testIterations = 7;

    float correctionStrength = 0.01f;

    // ---------------------------------------------------------------------
    // Taylor-mode automatic differentiation types
    // ---------------------------------------------------------------------

    struct TFloat
    {
        std::vector<float> c;

        TFloat()
        {
        }

        TFloat(int order)
        {
            c.resize(order + 1, 0.0f);
        }

        TFloat(float value, int order)
        {
            c.resize(order + 1, 0.0f);
            c[0] = value;
        }

        int order() const
        {
            return int(c.size()) - 1;
        }

        TFloat operator+(
            const TFloat& other
        ) const
        {
            TFloat result(order());

            for (int i = 0; i <= order(); i++) {
                result.c[i] = c[i] + other.c[i];
            }

            return result;
        }

        TFloat operator-(
            const TFloat& other
        ) const
        {
            TFloat result(order());

            for (int i = 0; i <= order(); i++) {
                result.c[i] = c[i] - other.c[i];
            }

            return result;
        }

        TFloat operator-() const
        {
            TFloat result(order());

            for (int i = 0; i <= order(); i++) {
                result.c[i] = -c[i];
            }

            return result;
        }

        TFloat operator*(
            const TFloat& other
        ) const
        {
            TFloat result(order());

            for (int k = 0; k <= order(); k++) {
                float sum = 0.0f;

                for (int i = 0; i <= k; i++) {
                    sum += c[i] * other.c[k - i];
                }

                result.c[k] = sum;
            }

            return result;
        }

        TFloat operator/(
            const TFloat& other
        ) const
        {
            TFloat result(order());

            const float b0 =
                other.c[0];

            result.c[0] =
                c[0] / b0;

            for (int k = 1; k <= order(); k++) {
                float sum =
                    c[k];

                for (int i = 1; i <= k; i++) {
                    sum -= other.c[i] * result.c[k - i];
                }

                result.c[k] =
                    sum / b0;
            }

            return result;
        }

        TFloat operator*(
            float scalar
        ) const
        {
            TFloat result(order());

            for (int i = 0; i <= order(); i++) {
                result.c[i] = c[i] * scalar;
            }

            return result;
        }

        TFloat operator/(
            float scalar
        ) const
        {
            TFloat result(order());

            for (int i = 0; i <= order(); i++) {
                result.c[i] = c[i] / scalar;
            }

            return result;
        }
    };

    struct TFloat3
    {
        TFloat x;
        TFloat y;
        TFloat z;

        TFloat3()
        {
        }

        TFloat3(int order) :
            x(order),
            y(order),
            z(order)
        {
        }

        TFloat3(
            const float3& value,
            int order
        ) :
            x(value.x, order),
            y(value.y, order),
            z(value.z, order)
        {
        }

        TFloat3(
            const TFloat& x_,
            const TFloat& y_,
            const TFloat& z_
        ) :
            x(x_),
            y(y_),
            z(z_)
        {
        }

        int order() const
        {
            return x.order();
        }

        TFloat3 operator+(
            const TFloat3& other
        ) const
        {
            return TFloat3(
                x + other.x,
                y + other.y,
                z + other.z
            );
        }

        TFloat3 operator-(
            const TFloat3& other
        ) const
        {
            return TFloat3(
                x - other.x,
                y - other.y,
                z - other.z
            );
        }

        TFloat3 operator-() const
        {
            return TFloat3(
                -x,
                -y,
                -z
            );
        }

        TFloat3 operator*(
            const TFloat& scalar
        ) const
        {
            return TFloat3(
                x * scalar,
                y * scalar,
                z * scalar
            );
        }

        TFloat3 operator/(
            const TFloat& scalar
        ) const
        {
            return TFloat3(
                x / scalar,
                y / scalar,
                z / scalar
            );
        }

        TFloat3 operator*(
            float scalar
        ) const
        {
            return TFloat3(
                x * scalar,
                y * scalar,
                z * scalar
            );
        }

        TFloat3 operator/(
            float scalar
        ) const
        {
            return TFloat3(
                x / scalar,
                y / scalar,
                z / scalar
            );
        }
    };

    TFloat dot(
        const TFloat3& a,
        const TFloat3& b
    ) const
    {
        return
            a.x * b.x +
            a.y * b.y +
            a.z * b.z;
    }

    TFloat sqrtTaylor(
        const TFloat& value
    ) const
    {
        TFloat result(value.order());

        const float root =
            std::sqrt(value.c[0]);

        result.c[0] =
            root;

        if (root <= 0.00001f) {
            return result;
        }

        for (int k = 1; k <= value.order(); k++) {
            float sum =
                value.c[k];

            for (int i = 1; i <= k - 1; i++) {
                sum -= result.c[i] * result.c[k - i];
            }

            result.c[k] =
                sum / (2.0f * root);
        }

        return result;
    }

    TFloat length(
        const TFloat3& v
    ) const
    {
        return sqrtTaylor(dot(v, v));
    }

    std::vector<TFloat3> computeAccelerationTaylor(
        const std::vector<TFloat3>& positions,
        const std::vector<TFloat3>& velocities,
        int order
    ) const
    {
        std::vector<TFloat3> forces;
        forces.resize(particles.size());

        for (size_t i = 0; i < particles.size(); i++) {
            forces[i] =
                TFloat3(order);
        }

        // Gravity.
        // Gravity is constant, so only coefficient 0 is nonzero.
        for (size_t i = 0; i < particles.size(); i++) {
            if (!particles[i].fixed) {
                forces[i] =
                    forces[i] +
                    TFloat3(
                        gravity * particles[i].mass,
                        order
                    );
            }
        }

        // Spring forces.
        for (const Spring& spring : springs) {
            const int ia =
                spring.a;

            const int ib =
                spring.b;

            TFloat3 delta =
                positions[ib] - positions[ia];

            TFloat springLength =
                length(delta);

            if (springLength.c[0] <= 0.00001f) {
                continue;
            }

            TFloat3 dir =
                delta / springLength;

            TFloat stretch =
                springLength -
                TFloat(spring.restLength, order);

            TFloat3 relativeVelocity =
                velocities[ib] - velocities[ia];

            TFloat dampingVelocity =
                dot(relativeVelocity, dir);

            TFloat forceMagnitude =
                TFloat(spring.stiffness, order) * stretch +
                TFloat(spring.damping, order) * dampingVelocity;

            TFloat3 force =
                dir * forceMagnitude;

            if (!particles[ia].fixed) {
                forces[ia] =
                    forces[ia] + force;
            }

            if (!particles[ib].fixed) {
                forces[ib] =
                    forces[ib] - force;
            }
        }

        std::vector<TFloat3> accelerations;
        accelerations.resize(particles.size());

        for (size_t i = 0; i < particles.size(); i++) {
            if (particles[i].fixed) {
                accelerations[i] =
                    TFloat3(order);
            } else {
                accelerations[i] =
                    forces[i] / particles[i].mass;
            }
        }

        return accelerations;
    }

    SpringMassState taylorStepWithAD(
        const SpringMassState& c0,
        float dt,
        int taylorOrder
    ) const
    {
        if (taylorOrder < 0) {
            taylorOrder = 0;
        }

        const int order =
            taylorOrder;

        std::vector<TFloat3> positionTaylor;
        std::vector<TFloat3> velocityTaylor;

        positionTaylor.resize(particles.size());
        velocityTaylor.resize(particles.size());

        for (size_t i = 0; i < particles.size(); i++) {
            positionTaylor[i] =
                TFloat3(order);

            velocityTaylor[i] =
                TFloat3(order);

            positionTaylor[i].x.c[0] =
                c0.positions[i].x;

            positionTaylor[i].y.c[0] =
                c0.positions[i].y;

            positionTaylor[i].z.c[0] =
                c0.positions[i].z;

            velocityTaylor[i].x.c[0] =
                c0.velocities[i].x;

            velocityTaylor[i].y.c[0] =
                c0.velocities[i].y;

            velocityTaylor[i].z.c[0] =
                c0.velocities[i].z;
        }

        // Recursively generate Taylor coefficients.
        //
        // If:
        //
        // x(t) = X0 + X1 t + X2 t^2 + ...
        // v(t) = V0 + V1 t + V2 t^2 + ...
        //
        // and:
        //
        // x' = v
        // v' = a(x, v)
        //
        // then:
        //
        // X(k+1) = V(k) / (k+1)
        // V(k+1) = A(k) / (k+1)
        //
        for (int k = 0; k < order; k++) {
            std::vector<TFloat3> accelerationTaylor =
                computeAccelerationTaylor(
                    positionTaylor,
                    velocityTaylor,
                    order
                );

            for (size_t i = 0; i < particles.size(); i++) {
                if (particles[i].fixed) {
                    positionTaylor[i].x.c[k + 1] = 0.0f;
                    positionTaylor[i].y.c[k + 1] = 0.0f;
                    positionTaylor[i].z.c[k + 1] = 0.0f;

                    velocityTaylor[i].x.c[k + 1] = 0.0f;
                    velocityTaylor[i].y.c[k + 1] = 0.0f;
                    velocityTaylor[i].z.c[k + 1] = 0.0f;

                    continue;
                }

                const float inv =
                    1.0f / float(k + 1);

                positionTaylor[i].x.c[k + 1] =
                    velocityTaylor[i].x.c[k] * inv;

                positionTaylor[i].y.c[k + 1] =
                    velocityTaylor[i].y.c[k] * inv;

                positionTaylor[i].z.c[k + 1] =
                    velocityTaylor[i].z.c[k] * inv;

                velocityTaylor[i].x.c[k + 1] =
                    accelerationTaylor[i].x.c[k] * inv;

                velocityTaylor[i].y.c[k + 1] =
                    accelerationTaylor[i].y.c[k] * inv;

                velocityTaylor[i].z.c[k + 1] =
                    accelerationTaylor[i].z.c[k] * inv;
            }
        }

        SpringMassState c1 =
            makeState(particles.size());

        for (size_t i = 0; i < particles.size(); i++) {
            if (particles[i].fixed) {
                c1.positions[i] =
                    particles[i].position;

                c1.velocities[i] =
                    float3(0.0f);

                continue;
            }

            float3 x1 =
                float3(0.0f);

            float3 v1 =
                float3(0.0f);

            float dtPower =
                1.0f;

            for (int k = 0; k <= order; k++) {
                x1 +=
                    float3(
                        positionTaylor[i].x.c[k],
                        positionTaylor[i].y.c[k],
                        positionTaylor[i].z.c[k]
                    ) * dtPower;

                v1 +=
                    float3(
                        velocityTaylor[i].x.c[k],
                        velocityTaylor[i].y.c[k],
                        velocityTaylor[i].z.c[k]
                    ) * dtPower;

                dtPower *= dt;
            }

            c1.positions[i] =
                x1;

            c1.velocities[i] =
                v1;
        }

        enforceFixedParticles(c1);

        return c1;
    }

    SpringMassState explicitEulerStep(
        const SpringMassState& c0,
        float dt
    ) const
    {
        std::vector<float3> forcesAtC0 =
            computeForces(c0);

        return predictWithForces(
            c0,
            forcesAtC0,
            dt
        );
    }

    SpringMassState updateTestState(
        const SpringMassState& c0,
        float dt
    ) const
    {
        return taylorStepWithAD(
            c0,
            dt,
            testIterations
        );
    }

    SpringMassState taylorStepNoJerk(
        const SpringMassState& c0,
        float dt
    ) const;

public:
    // ---------------------------------------------------------------------
    // Construction
    // ---------------------------------------------------------------------

    SpringMassWindow();

    SpringMassWindow(
        int width,
        int height,
        const std::string& title
    );

    // ---------------------------------------------------------------------
    // Window interface
    // ---------------------------------------------------------------------

    int onUpdate(float deltaTime) override
    {
        simulationStopwatch += deltaTime;

        int framesToSimulate =
            static_cast<int>(simulationStopwatch / simulationDt);

        if (framesToSimulate > maxCatchUpFrames) {
            framesToSimulate = maxCatchUpFrames;

            // Drop excess time so we do not spiral forever after a stall.
            simulationStopwatch =
                simulationDt * float(maxCatchUpFrames);
        }

        for (int i = 0; i < framesToSimulate; i++) {
            runStates(simulationDt);
            simulationStopwatch -= simulationDt;
        }

        renderSystem();

        return 0;
    }

    std::vector<InterfaceRenderer*> get3DRenderers() override;

    Camera* getCamera() override;

private:
    // ---------------------------------------------------------------------
    // State progression plumbing
    // ---------------------------------------------------------------------

    void runStates(float dt);

    SpringMassState explicitEulerSubstepped(
        const SpringMassState& c0,
        float dt,
        int substeps
    ) const;

    SpringMassState predictWithForces(
        const SpringMassState& c0,
        const std::vector<float3>& forces,
        float dt
    ) const;

    std::vector<float3> computeForces(
        const SpringMassState& state
    ) const;

    // ---------------------------------------------------------------------
    // State helpers
    // ---------------------------------------------------------------------

    SpringMassState captureParticleState() const;

    void enforceFixedParticles(SpringMassState& state) const;

    // ---------------------------------------------------------------------
    // System initialization
    // ---------------------------------------------------------------------

    void initializeSystem();

    void createParticles(
        int nx,
        int ny,
        int nz,
        float spacing,
        float startX,
        float startY,
        float startZ,
        float dynamicMass,
        float fixedMass,
        float radius
    );

    void createSprings(
        int nx,
        int ny,
        int nz,
        float stiffness,
        float damping
    );

    int particleIndex(
        int x,
        int y,
        int z,
        int nx,
        int ny
    ) const;

    void addSpring(
        int a,
        int b,
        float stiffness,
        float damping
    );

    // ---------------------------------------------------------------------
    // Rendering
    // ---------------------------------------------------------------------

    void renderSystem();

    void renderState(
        const SpringMassState& state,
        const float3& lineColor,
        const float3& dynamicParticleColor,
        const float3& fixedParticleColor,
        float radiusScale
    );

private:
    // ---------------------------------------------------------------------
    // Render objects
    // ---------------------------------------------------------------------

    Camera camera;

    GridRenderer gridRenderer;
    LineRenderer lineRenderer;
    CircleRenderer circleRenderer;

    // ---------------------------------------------------------------------
    // Simulation data
    // ---------------------------------------------------------------------

    std::vector<SpringMassParticle> particles;
    std::vector<Spring> springs;

    SpringMassState referenceState;
    SpringMassState testState;

    float simulationStopwatch = 0.0f;
};