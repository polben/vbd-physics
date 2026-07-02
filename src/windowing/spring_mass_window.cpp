#include "spring_mass_window.h"

#include "color_utils.h"

#include <algorithm>

// -----------------------------------------------------------------------------
// SpringMassState math
// -----------------------------------------------------------------------------

SpringMassState makeState(size_t count)
{
    SpringMassState state;

    state.positions.resize(count);
    state.velocities.resize(count);

    return state;
}

SpringMassState addStates(
    const SpringMassState& a,
    const SpringMassState& b
)
{
    SpringMassState result = makeState(a.positions.size());

    for (size_t i = 0; i < a.positions.size(); i++) {
        result.positions[i] = a.positions[i] + b.positions[i];
        result.velocities[i] = a.velocities[i] + b.velocities[i];
    }

    return result;
}

SpringMassState subtractStates(
    const SpringMassState& a,
    const SpringMassState& b
)
{
    SpringMassState result = makeState(a.positions.size());

    for (size_t i = 0; i < a.positions.size(); i++) {
        result.positions[i] = a.positions[i] - b.positions[i];
        result.velocities[i] = a.velocities[i] - b.velocities[i];
    }

    return result;
}

SpringMassState scaleState(
    const SpringMassState& state,
    float scale
)
{
    SpringMassState result = makeState(state.positions.size());

    for (size_t i = 0; i < state.positions.size(); i++) {
        result.positions[i] = state.positions[i] * scale;
        result.velocities[i] = state.velocities[i] * scale;
    }

    return result;
}

// -----------------------------------------------------------------------------
// Construction
// -----------------------------------------------------------------------------

SpringMassWindow::SpringMassWindow() :
    SpringMassWindow(1280, 720, "Spring Mass Cloth")
{
}

SpringMassWindow::SpringMassWindow(
    int width,
    int height,
    const std::string& title
) :
    Window(width, height, title),
    gridRenderer(this),
    lineRenderer(this),
    circleRenderer(this)
{
    camera.resize(width, height);

    initializeSystem();

    camera.setPosition(float3(3.0f, 5.0f, 7.0f));
    camera.lookAt(float3(0.0f, 3.5f, 0.0f));
}



std::vector<InterfaceRenderer*> SpringMassWindow::get3DRenderers()
{
    std::vector<InterfaceRenderer*> renderers;

    renderers.push_back(&gridRenderer);
    renderers.push_back(&lineRenderer);
    renderers.push_back(&circleRenderer);

    return renderers;
}

Camera* SpringMassWindow::getCamera()
{
    return &camera;
}

// -----------------------------------------------------------------------------
// State progression
// -----------------------------------------------------------------------------

void SpringMassWindow::runStates(float dt)
{
    referenceState =
        explicitEulerSubstepped(
            referenceState,
            dt,
            referenceSubsteps
        );

    testState =
        updateTestState(
            testState,
            dt
        );
}

SpringMassState SpringMassWindow::explicitEulerSubstepped(
    const SpringMassState& c0,
    float dt,
    int substeps
) const
{
    if (substeps <= 0) {
        substeps = 1;
    }

    SpringMassState state = c0;

    const float subDt =
        dt / float(substeps);

    for (int i = 0; i < substeps; i++) {
        state =
            explicitEulerStep(state, subDt);
    }

    enforceFixedParticles(state);

    return state;
}

SpringMassState SpringMassWindow::predictWithForces(
    const SpringMassState& c0,
    const std::vector<float3>& forces,
    float dt
) const
{
    SpringMassState c1 =
        makeState(particles.size());

    for (size_t i = 0; i < particles.size(); i++) {
        const SpringMassParticle& p =
            particles[i];

        if (p.fixed) {
            c1.positions[i] = particles[i].position;
            c1.velocities[i] = float3(0.0f);
            continue;
        }

        float3 acceleration =
            forces[i] / p.mass;

        float3 v1 =
            c0.velocities[i] + acceleration * dt;

        float3 x1 =
            c0.positions[i] + v1 * dt;

        c1.positions[i] = x1;
        c1.velocities[i] = v1;
    }

    enforceFixedParticles(c1);

    return c1;
}

SpringMassState SpringMassWindow::taylorStepNoJerk(
    const SpringMassState& c0,
    float dt
) const
{
    std::vector<float3> forces =
        computeForces(c0);

    SpringMassState c1 =
        makeState(particles.size());

    for (size_t i = 0; i < particles.size(); i++) {
        const SpringMassParticle& p =
            particles[i];

        if (p.fixed) {
            c1.positions[i] = particles[i].position;
            c1.velocities[i] = float3(0.0f);
            continue;
        }

        float3 a0 =
            forces[i] / p.mass;

        float3 x1 =
            c0.positions[i]
            + c0.velocities[i] * dt
            + 0.5f * a0 * dt * dt;

        float3 v1 =
            c0.velocities[i]
            + a0 * dt;

        c1.positions[i] = x1;
        c1.velocities[i] = v1;
    }

    enforceFixedParticles(c1);

    return c1;
}

std::vector<float3> SpringMassWindow::computeForces(
    const SpringMassState& state
) const
{
    std::vector<float3> forces;
    forces.resize(
        particles.size(),
        float3(0.0f, 0.0f, 0.0f)
    );

    // Gravity.
    for (size_t i = 0; i < particles.size(); i++) {
        if (!particles[i].fixed) {
            forces[i] += gravity * particles[i].mass;
        }
    }

    // Spring forces.
    for (const Spring& spring : springs) {
        const int ia = spring.a;
        const int ib = spring.b;

        float3 delta =
            state.positions[ib] - state.positions[ia];

        float length =
            float3::length(delta);

        if (length <= 0.00001f) {
            continue;
        }

        float3 dir =
            delta / length;

        float stretch =
            length - spring.restLength;

        float3 relativeVelocity =
            state.velocities[ib] - state.velocities[ia];

        float dampingVelocity =
            float3::dot(relativeVelocity, dir);

        float forceMagnitude =
            spring.stiffness * stretch +
            spring.damping * dampingVelocity;

        float3 force =
            forceMagnitude * dir;

        if (!particles[ia].fixed) {
            forces[ia] += force;
        }

        if (!particles[ib].fixed) {
            forces[ib] -= force;
        }
    }

    return forces;
}

// -----------------------------------------------------------------------------
// State helpers
// -----------------------------------------------------------------------------

SpringMassState SpringMassWindow::captureParticleState() const
{
    SpringMassState state =
        makeState(particles.size());

    for (size_t i = 0; i < particles.size(); i++) {
        state.positions[i] = particles[i].position;
        state.velocities[i] = particles[i].velocity;
    }

    return state;
}

void SpringMassWindow::enforceFixedParticles(SpringMassState& state) const
{
    for (size_t i = 0; i < particles.size(); i++) {
        if (!particles[i].fixed) {
            continue;
        }

        // Fixed particles remain exactly at their initialized position.
        state.positions[i] = particles[i].position;
        state.velocities[i] = float3(0.0f);
    }
}

// -----------------------------------------------------------------------------
// System initialization
// -----------------------------------------------------------------------------

void SpringMassWindow::initializeSystem()
{
    particles.clear();
    springs.clear();

    // Horizontal table-cloth sheet.
    // X/Z form the cloth plane, Y is height.
    const int nx = 15;
    const int ny = 1;
    const int nz = 15;

    const float spacing = 0.45f;

    const float startX = -0.5f * float(nx - 1) * spacing;
    const float startY = 4.0f;
    const float startZ = -0.5f * float(nz - 1) * spacing;

    const float dynamicMass = 0.25f;
    const float fixedMass = 1000000.0f;

    const float radius = 0.055f;

    const float stiffness = 120.0f;
    const float damping = 3.0f;

    createParticles(
        nx,
        ny,
        nz,
        spacing,
        startX,
        startY,
        startZ,
        dynamicMass,
        fixedMass,
        radius
    );

    createSprings(
        nx,
        ny,
        nz,
        stiffness,
        damping
    );

    referenceState = captureParticleState();
    testState = captureParticleState();

    enforceFixedParticles(referenceState);
    enforceFixedParticles(testState);
}

void SpringMassWindow::createParticles(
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
)
{
    for (int z = 0; z < nz; z++) {
        for (int y = 0; y < ny; y++) {
            for (int x = 0; x < nx; x++) {
                // Fix one full side of the cloth in space.
                // This edge acts like the cloth is held or clamped.
                bool fixed = (z == 0);

                float3 velocity(0.0f, 0.0f, 0.0f);

                // Small kick on the free opposite corner.
                if (x == nx - 1 && z == nz - 1) {
                    velocity = float3(0.0f, 0.0f, -1.0f);
                }

                particles.push_back({
                    float3(
                        startX + x * spacing,
                        startY,
                        startZ + z * spacing
                    ),
                    velocity,
                    fixed ? fixedMass : dynamicMass,
                    radius,
                    fixed
                });
            }
        }
    }
}

void SpringMassWindow::createSprings(
    int nx,
    int ny,
    int nz,
    float stiffness,
    float damping
)
{
    // Structural X springs.
    for (int z = 0; z < nz; z++) {
        for (int y = 0; y < ny; y++) {
            for (int x = 0; x < nx - 1; x++) {
                addSpring(
                    particleIndex(x, y, z, nx, ny),
                    particleIndex(x + 1, y, z, nx, ny),
                    stiffness,
                    damping
                );
            }
        }
    }

    // Structural Z springs.
    for (int z = 0; z < nz - 1; z++) {
        for (int y = 0; y < ny; y++) {
            for (int x = 0; x < nx; x++) {
                addSpring(
                    particleIndex(x, y, z, nx, ny),
                    particleIndex(x, y, z + 1, nx, ny),
                    stiffness,
                    damping
                );
            }
        }
    }

    // Optional shear springs.
    // These help a cloth patch keep shape without being overly rigid.
    for (int z = 0; z < nz - 1; z++) {
        for (int x = 0; x < nx - 1; x++) {
            addSpring(
                particleIndex(x, 0, z, nx, ny),
                particleIndex(x + 1, 0, z + 1, nx, ny),
                stiffness,
                damping
            );

            addSpring(
                particleIndex(x + 1, 0, z, nx, ny),
                particleIndex(x, 0, z + 1, nx, ny),
                stiffness,
                damping
            );
        }
    }
}

int SpringMassWindow::particleIndex(
    int x,
    int y,
    int z,
    int nx,
    int ny
) const
{
    return z * nx * ny + y * nx + x;
}

void SpringMassWindow::addSpring(
    int a,
    int b,
    float stiffness,
    float damping
)
{
    float3 delta =
        particles[b].position - particles[a].position;

    float restLength =
        float3::length(delta);

    springs.push_back({
        a,
        b,
        restLength,
        stiffness,
        damping
    });
}

// -----------------------------------------------------------------------------
// Rendering
// -----------------------------------------------------------------------------

void SpringMassWindow::renderSystem()
{
    lineRenderer.clear();
    circleRenderer.clear();

    // Reference:
    // larger pink particles, white springs.
    renderState(
        referenceState,
        Colors::White,
        Colors::Pink,
        Colors::Blue,
        1.0f
    );

    // Implicit fixed-point:
    // smaller white particles, pink springs.
    renderState(
        testState,
        Colors::Pink,
        Colors::White,
        Colors::Blue,
        0.65f
    );
}

void SpringMassWindow::renderState(
    const SpringMassState& state,
    const float3& lineColor,
    const float3& dynamicParticleColor,
    const float3& fixedParticleColor,
    float radiusScale
)
{
    for (const Spring& spring : springs) {
        const float3& a =
            state.positions[spring.a];

        const float3& b =
            state.positions[spring.b];

        lineRenderer.addLine(
            a,
            b,
            lineColor
        );
    }

    for (size_t i = 0; i < particles.size(); i++) {
        const SpringMassParticle& p =
            particles[i];

        circleRenderer.addCircle(
            state.positions[i],
            p.radius * radiusScale,
            p.fixed ? fixedParticleColor : dynamicParticleColor
        );
    }
}