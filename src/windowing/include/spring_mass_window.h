#pragma once

#include "window.h"
#include "camera.h"
#include "grid_renderer.h"
#include "line_renderer.h"
#include "circle_renderer.h"
#include "interface_renderer.h"
#include "scalars_math.h"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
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
    float springStiffness = 1200;
    float particleRadius = 0.055f;

    float simulationDt = 0.01f;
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
    int testIterations = 4;


    // ---------------------------------------------------------------------
    // Taylor-mode automatic differentiation types
    // ---------------------------------------------------------------------

    struct TFloat
    {
        // Runtime-order Taylor coefficient storage.
        // Orders 0..8 use inline storage to avoid heap allocation in the
        // common low-order cases. Higher orders still work and use heapCoeffs.
        static constexpr int InlineOrder = 8;

        int storageOrder = 0;
        int activeOrder = 0;

        std::array<float, InlineOrder + 1> inlineCoeffs{};
        std::vector<float> heapCoeffs;

        TFloat()
        {
        }

        explicit TFloat(int order)
        {
            setZero(order);
        }

        TFloat(float value, int order)
        {
            setZero(order);
            coeff(0) = value;
        }

        int order() const
        {
            return activeOrder;
        }

        int capacityOrder() const
        {
            return storageOrder;
        }

        bool usesHeap() const
        {
            return storageOrder > InlineOrder;
        }

        float* data()
        {
            return usesHeap()
                ? heapCoeffs.data()
                : inlineCoeffs.data();
        }

        const float* data() const
        {
            return usesHeap()
                ? heapCoeffs.data()
                : inlineCoeffs.data();
        }

        float& coeff(int i)
        {
            assert(i >= 0);
            assert(i <= storageOrder);
            return data()[i];
        }

        const float& coeff(int i) const
        {
            assert(i >= 0);
            assert(i <= storageOrder);
            return data()[i];
        }

        float& operator[](int i)
        {
            return coeff(i);
        }

        const float& operator[](int i) const
        {
            return coeff(i);
        }

        void setZero(int order)
        {
            if (order < 0) {
                order = 0;
            }

            storageOrder = order;
            activeOrder = order;

            if (usesHeap()) {
                heapCoeffs.assign(size_t(order + 1), 0.0f);
            } else {
                heapCoeffs.clear();
                std::fill(
                    inlineCoeffs.begin(),
                    inlineCoeffs.end(),
                    0.0f
                );
            }
        }

        void setActiveOrder(int order)
        {
            activeOrder =
                std::clamp(order, 0, storageOrder);
        }

        TFloat operator+(
            const TFloat& other
        ) const
        {
            assert(order() == other.order());

            const int n = order();
            TFloat result(n);

            for (int i = 0; i <= n; i++) {
                result[i] = coeff(i) + other[i];
            }

            return result;
        }

        TFloat operator-(
            const TFloat& other
        ) const
        {
            assert(order() == other.order());

            const int n = order();
            TFloat result(n);

            for (int i = 0; i <= n; i++) {
                result[i] = coeff(i) - other[i];
            }

            return result;
        }

        TFloat operator-() const
        {
            const int n = order();
            TFloat result(n);

            for (int i = 0; i <= n; i++) {
                result[i] = -coeff(i);
            }

            return result;
        }

        TFloat operator*(
            const TFloat& other
        ) const
        {
            assert(order() == other.order());

            const int n = order();
            TFloat result(n);

            for (int k = 0; k <= n; k++) {
                float sum = 0.0f;

                for (int i = 0; i <= k; i++) {
                    sum += coeff(i) * other[k - i];
                }

                result[k] = sum;
            }

            return result;
        }

        TFloat operator/(
            const TFloat& other
        ) const
        {
            assert(order() == other.order());

            const int n = order();
            TFloat result(n);

            const float b0 =
                other[0];

            result[0] =
                coeff(0) / b0;

            for (int k = 1; k <= n; k++) {
                float sum =
                    coeff(k);

                for (int i = 1; i <= k; i++) {
                    sum -= other[i] * result[k - i];
                }

                result[k] =
                    sum / b0;
            }

            return result;
        }

        TFloat operator*(
            float scalar
        ) const
        {
            const int n = order();
            TFloat result(n);

            for (int i = 0; i <= n; i++) {
                result[i] = coeff(i) * scalar;
            }

            return result;
        }

        TFloat operator/(
            float scalar
        ) const
        {
            const int n = order();
            TFloat result(n);

            const float inv =
                1.0f / scalar;

            for (int i = 0; i <= n; i++) {
                result[i] = coeff(i) * inv;
            }

            return result;
        }

        TFloat& operator+=(
            const TFloat& other
        )
        {
            assert(order() == other.order());

            const int n = order();

            for (int i = 0; i <= n; i++) {
                coeff(i) += other[i];
            }

            return *this;
        }

        TFloat& operator-=(
            const TFloat& other
        )
        {
            assert(order() == other.order());

            const int n = order();

            for (int i = 0; i <= n; i++) {
                coeff(i) -= other[i];
            }

            return *this;
        }
    };

    friend TFloat operator*(
        float scalar,
        const TFloat& value
    )
    {
        return value * scalar;
    }

    struct TFloat3
    {
        TFloat x;
        TFloat y;
        TFloat z;

        TFloat3()
        {
        }

        explicit TFloat3(int order) :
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

        void setZero(int order)
        {
            x.setZero(order);
            y.setZero(order);
            z.setZero(order);
        }

        void setActiveOrder(int order)
        {
            x.setActiveOrder(order);
            y.setActiveOrder(order);
            z.setActiveOrder(order);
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
            const float inv =
                1.0f / scalar;

            return TFloat3(
                x * inv,
                y * inv,
                z * inv
            );
        }

        TFloat3& operator+=(
            const TFloat3& other
        )
        {
            x += other.x;
            y += other.y;
            z += other.z;

            return *this;
        }

        TFloat3& operator-=(
            const TFloat3& other
        )
        {
            x -= other.x;
            y -= other.y;
            z -= other.z;

            return *this;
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
        const int n =
            value.order();

        TFloat result(n);

        const float root =
            std::sqrt(value[0]);

        result[0] =
            root;

        if (root <= 0.00001f) {
            return result;
        }

        // If result^2 = value, then each coefficient satisfies:
        //
        // 2 * result[0] * result[k]
        //     + sum(result[i] * result[k - i], i = 1..k-1)
        //     = value[k]
        //
        // Solve this for result[k].
        for (int k = 1; k <= n; k++) {
            float sum =
                value[k];

            for (int i = 1; i <= k - 1; i++) {
                sum -= result[i] * result[k - i];
            }

            result[k] =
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

    void resizeTaylorVector(
        std::vector<TFloat3>& values,
        size_t count,
        int order
    ) const
    {
        values.resize(count);

        for (TFloat3& value : values) {
            value.setZero(order);
        }
    }

    void setTaylorVectorActiveOrder(
        std::vector<TFloat3>& values,
        int activeOrder
    ) const
    {
        for (TFloat3& value : values) {
            value.setActiveOrder(activeOrder);
        }
    }

    void computeAccelerationTaylor(
        const std::vector<TFloat3>& positions,
        const std::vector<TFloat3>& velocities,
        int activeOrder,
        std::vector<TFloat3>& accelerationsOut
    ) const
    {
        const size_t count =
            particles.size();

        taylorForceScratch.resize(count);
        accelerationsOut.resize(count);

        for (size_t i = 0; i < count; i++) {
            taylorForceScratch[i].setZero(activeOrder);
            accelerationsOut[i].setZero(activeOrder);
        }

        // Gravity.
        // Gravity is constant, so only coefficient 0 is nonzero.
        for (size_t i = 0; i < count; i++) {
            if (!particles[i].fixed) {
                taylorForceScratch[i] +=
                    TFloat3(
                        gravity * particles[i].mass,
                        activeOrder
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

            if (springLength[0] <= 0.00001f) {
                continue;
            }

            TFloat3 dir =
                delta / springLength;

            TFloat stretch =
                springLength -
                TFloat(spring.restLength, activeOrder);

            TFloat forceMagnitude =
                stretch * spring.stiffness;

            // Skip damping math entirely when damping is disabled.
            if (spring.damping != 0.0f) {
                TFloat3 relativeVelocity =
                    velocities[ib] - velocities[ia];

                TFloat dampingVelocity =
                    dot(relativeVelocity, dir);

                forceMagnitude +=
                    dampingVelocity * spring.damping;
            }

            TFloat3 force =
                dir * forceMagnitude;

            if (!particles[ia].fixed) {
                taylorForceScratch[ia] += force;
            }

            if (!particles[ib].fixed) {
                taylorForceScratch[ib] -= force;
            }
        }

        for (size_t i = 0; i < count; i++) {
            if (particles[i].fixed) {
                accelerationsOut[i].setZero(activeOrder);
            } else {
                // Same as force / mass, but scalar multiplication is cheaper.
                accelerationsOut[i] =
                    taylorForceScratch[i] *
                    (1.0f / particles[i].mass);
            }
        }
    }

    SpringMassState taylorStepWithAD(
        const SpringMassState& c0,
        float dt,
        int taylorOrder
    ) const
    {
        const int order =
            std::max(0, taylorOrder);

        const size_t count =
            particles.size();

        resizeTaylorVector(
            positionTaylorScratch,
            count,
            order
        );

        resizeTaylorVector(
            velocityTaylorScratch,
            count,
            order
        );

        accelerationTaylorScratch.resize(count);

        for (size_t i = 0; i < count; i++) {
            positionTaylorScratch[i].x[0] =
                c0.positions[i].x;

            positionTaylorScratch[i].y[0] =
                c0.positions[i].y;

            positionTaylorScratch[i].z[0] =
                c0.positions[i].z;

            velocityTaylorScratch[i].x[0] =
                c0.velocities[i].x;

            velocityTaylorScratch[i].y[0] =
                c0.velocities[i].y;

            velocityTaylorScratch[i].z[0] =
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
        // At iteration k, only coefficients 0..k are valid and needed.
        // So acceleration is evaluated with activeOrder = k, not the final
        // Taylor order. This avoids recomputing unused high-order terms.
        for (int k = 0; k < order; k++) {
            setTaylorVectorActiveOrder(
                positionTaylorScratch,
                k
            );

            setTaylorVectorActiveOrder(
                velocityTaylorScratch,
                k
            );

            computeAccelerationTaylor(
                positionTaylorScratch,
                velocityTaylorScratch,
                k,
                accelerationTaylorScratch
            );

            const float inv =
                1.0f / float(k + 1);

            for (size_t i = 0; i < count; i++) {
                if (particles[i].fixed) {
                    positionTaylorScratch[i].x[k + 1] = 0.0f;
                    positionTaylorScratch[i].y[k + 1] = 0.0f;
                    positionTaylorScratch[i].z[k + 1] = 0.0f;

                    velocityTaylorScratch[i].x[k + 1] = 0.0f;
                    velocityTaylorScratch[i].y[k + 1] = 0.0f;
                    velocityTaylorScratch[i].z[k + 1] = 0.0f;

                    continue;
                }

                positionTaylorScratch[i].x[k + 1] =
                    velocityTaylorScratch[i].x[k] * inv;

                positionTaylorScratch[i].y[k + 1] =
                    velocityTaylorScratch[i].y[k] * inv;

                positionTaylorScratch[i].z[k + 1] =
                    velocityTaylorScratch[i].z[k] * inv;

                velocityTaylorScratch[i].x[k + 1] =
                    accelerationTaylorScratch[i].x[k] * inv;

                velocityTaylorScratch[i].y[k + 1] =
                    accelerationTaylorScratch[i].y[k] * inv;

                velocityTaylorScratch[i].z[k + 1] =
                    accelerationTaylorScratch[i].z[k] * inv;
            }
        }

        setTaylorVectorActiveOrder(
            positionTaylorScratch,
            order
        );

        setTaylorVectorActiveOrder(
            velocityTaylorScratch,
            order
        );

        SpringMassState c1 =
            makeState(count);

        for (size_t i = 0; i < count; i++) {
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
                        positionTaylorScratch[i].x[k],
                        positionTaylorScratch[i].y[k],
                        positionTaylorScratch[i].z[k]
                    ) * dtPower;

                v1 +=
                    float3(
                        velocityTaylorScratch[i].x[k],
                        velocityTaylorScratch[i].y[k],
                        velocityTaylorScratch[i].z[k]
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

    SpringMassState futureForcesStep(
        const SpringMassState& c0,
        float dt,
        int testIterations
    ) const
    {

        SpringMassState estimate = c0;

        for (int i = 0; i < testIterations; ++i) {
            auto forces = computeForces(estimate);
            estimate = predictWithForces(c0, forces, dt);
        }

        return estimate;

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

        std::cout << "auto taylor springs: " << springs.size() << std::endl;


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

    // ---------------------------------------------------------------------
    // Taylor-mode scratch buffers
    // ---------------------------------------------------------------------
    // These keep taylorStepWithAD allocation-light. Because they are mutable,
    // this class is still intended for the usual single-threaded simulation
    // loop. Do not call taylorStepWithAD concurrently on the same instance.

    mutable std::vector<TFloat3> positionTaylorScratch;
    mutable std::vector<TFloat3> velocityTaylorScratch;
    mutable std::vector<TFloat3> accelerationTaylorScratch;
    mutable std::vector<TFloat3> taylorForceScratch;

    float simulationStopwatch = 0.0f;
};