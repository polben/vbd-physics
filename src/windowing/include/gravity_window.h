#pragma once

#include "circle_renderer.h"
#include "color_utils.h"
#include "grid_renderer.h"
#include "interface_renderer.h"
#include "line_renderer.h"
#include "camera.h"

#include "editor/editor.h"
#include "scalars_math.h"
#include "window.h"

#include <cmath>
#include <vector>

class Dual {
public:
    float value;
    float derivative;

    Dual(float value = 0.0f, float derivative = 0.0f)
        : value(value), derivative(derivative)
    {
    }

    Dual operator+(const Dual& other) const
    {
        return Dual(
            value + other.value,
            derivative + other.derivative
        );
    }

    Dual operator-(const Dual& other) const
    {
        return Dual(
            value - other.value,
            derivative - other.derivative
        );
    }

    Dual operator*(const Dual& other) const
    {
        return Dual(
            value * other.value,
            value * other.derivative + derivative * other.value
        );
    }

    Dual operator/(const Dual& other) const
    {
        return Dual(
            value / other.value,
            (derivative * other.value - value * other.derivative) /
            (other.value * other.value)
        );
    }

    Dual operator-() const
    {
        return Dual(-value, -derivative);
    }
};

inline Dual operator+(float a, const Dual& b)
{
    return Dual(a, 0.0f) + b;
}

inline Dual operator-(float a, const Dual& b)
{
    return Dual(a, 0.0f) - b;
}

inline Dual operator*(float a, const Dual& b)
{
    return Dual(a, 0.0f) * b;
}

inline Dual operator/(float a, const Dual& b)
{
    return Dual(a, 0.0f) / b;
}

inline Dual exp(const Dual& x)
{
    float e = std::exp(x.value);

    return Dual(
        e,
        e * x.derivative
    );
}

inline Dual log(const Dual& x)
{
    return Dual(
        std::log(x.value),
        x.derivative / x.value
    );
}

inline Dual softplus(const Dual& x)
{
    // Smooth approximation of max(x, 0):
    //
    // softplus(x) = log(1 + exp(x))
    //
    // This is infinitely differentiable.
    return log(Dual(1.0f, 0.0f) + exp(x));
}

inline Dual smoothPositivePart(const Dual& x, float softness)
{
    // Smooth approximation of max(x, 0), with width controlled by softness:
    //
    // softness * log(1 + exp(x / softness))
    //
    // As softness -> 0, this approaches max(x, 0).
    Dual s(softness, 0.0f);
    return s * softplus(x / s);
}

class Dual3 {
public:
    Dual x;
    Dual y;
    Dual z;

    Dual3()
        : x(0.0f), y(0.0f), z(0.0f)
    {
    }

    Dual3(const Dual& x, const Dual& y, const Dual& z)
        : x(x), y(y), z(z)
    {
    }

    static Dual3 fromFloat3(const float3& v)
    {
        return Dual3(
            Dual(v.x, 0.0f),
            Dual(v.y, 0.0f),
            Dual(v.z, 0.0f)
        );
    }

    static Dual3 fromFloat3DerivativeX(const float3& v)
    {
        return Dual3(
            Dual(v.x, 1.0f),
            Dual(v.y, 0.0f),
            Dual(v.z, 0.0f)
        );
    }

    static Dual3 fromFloat3DerivativeY(const float3& v)
    {
        return Dual3(
            Dual(v.x, 0.0f),
            Dual(v.y, 1.0f),
            Dual(v.z, 0.0f)
        );
    }

    static Dual3 fromFloat3DerivativeZ(const float3& v)
    {
        return Dual3(
            Dual(v.x, 0.0f),
            Dual(v.y, 0.0f),
            Dual(v.z, 1.0f)
        );
    }

    float3 value() const
    {
        return float3(x.value, y.value, z.value);
    }

    float3 derivative() const
    {
        return float3(x.derivative, y.derivative, z.derivative);
    }
};

class GravityWindow : public Window {

public:
    GravityWindow(
        int width = 1200,
        int height = 980,
        const std::string& title = "Gravity Window"
    ) : Window(width, height, title),
        lineRenderer(this),
        gridRenderer(this),
        circleRenderer(this)
    {
        camera.resize(width, height);
        camera.setPosition(float3(1, 1, 3));

        ballPosition = float3(0.0f, 2.0f, 0.0f);
        ballVelocity = float3::Zero;
    }

protected:
    int onUpdate(float deltaTime)
    {
        lineRenderer.clear();
        circleRenderer.clear();

        stepSimulation(deltaTime);

        GraphicsData graphics;

        // Draw the falling ball
        graphics.addCircle(ballPosition, ballRadius, Colors::White);

        // Draw ground reference line at y = 0
        graphics.addLine(
            float3(-2.0f, 0.0f, 0.0f),
            float3( 2.0f, 0.0f, 0.0f),
            Colors::Orange
        );

        // Optional vertical reference line
        graphics.addLine(
            float3::Zero,
            float3(0.0f, 2.0f, 0.0f),
            Colors::Orange
        );

        lineRenderer.loadGraphicsData(graphics);
        circleRenderer.loadGraphicsData(graphics);

        return 0;
    }

    std::vector<InterfaceRenderer*> get3DRenderers()
    {
        std::vector<InterfaceRenderer*> renderers;
        renderers.push_back(&gridRenderer);
        renderers.push_back(&lineRenderer);
        renderers.push_back(&circleRenderer);

        return renderers;
    }

    Camera* getCamera()
    {
        return &camera;
    }

private:
    void stepSimulation(float dt)
    {
        Dual3 dualPosition = Dual3::fromFloat3DerivativeY(ballPosition);

        Dual3 dualForce = forceFromPosition(dualPosition);

        float3 force = dualForce.value();

        // This is dF/dy:
        //
        // float3(
        //     dFx/dy,
        //     dFy/dy,
        //     dFz/dy
        // )
        float3 dForceDy = dualForce.derivative();

        float3 acceleration = force / ballMass;

        // Basic semi-implicit Euler integration.
        //
        // We calculate dForceDy for later refinement/debugging,
        // but this update keeps the integrator simple and stable enough
        // for the first version.
        ballVelocity += acceleration * dt;
        ballPosition += ballVelocity * dt;
    }

    Dual3 gravitationalAcceleration(const Dual3& position)
    {
        return Dual3(
            Dual(0.0f, 0.0f),
            Dual(-gravity, 0.0f),
            Dual(0.0f, 0.0f)
        );
    }

    Dual3 forceFromPosition(const Dual3& position)
    {
        Dual mass(ballMass, 0.0f);
        Dual stiffness(groundStiffness, 0.0f);

        Dual3 gravityAcceleration = gravitationalAcceleration(position);

        Dual gravityForceY = mass * gravityAcceleration.y;

        // Smooth approximation of ground penetration:
        //
        // hard version:
        //     penetration = max(-y, 0)
        //
        // smooth version:
        //     penetration = s * log(1 + exp(-y / s))
        //
        // This is infinitely differentiable.
        Dual penetration = smoothPositivePart(-position.y, groundSoftness);

        Dual groundForceY = stiffness * penetration;

        Dual forceY = gravityForceY + groundForceY;

        return Dual3(
            Dual(0.0f, 0.0f),
            forceY,
            Dual(0.0f, 0.0f)
        );
    }

private:
    Camera camera;
    GridRenderer gridRenderer;
    LineRenderer lineRenderer;
    CircleRenderer circleRenderer;

    float ballMass = 1.0f;
    float ballRadius = 0.1f;

    float gravity = 9.81f;

    // Ground force parameters.
    //
    // Larger stiffness pushes harder below y = 0.
    // Larger softness makes the transition around y = 0 smoother/wider.
    float groundStiffness = 3000.0f;
    float groundSoftness = 0.02f;

    float3 ballPosition;
    float3 ballVelocity;
};