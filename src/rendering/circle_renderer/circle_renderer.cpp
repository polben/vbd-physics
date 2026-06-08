#include "circle_renderer.h"

#include "shader_reader.h"

#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

#include <glad/gl.h>

namespace
{
    constexpr int POSITION_SSBO_INDEX = 0;
    constexpr int PARTICLE_INFO_SSBO_INDEX = 1;

    constexpr int QUAD_VERTEX_COUNT = 6;

    float getElapsedTimeSeconds()
    {
        using Clock = std::chrono::steady_clock;

        static const auto startTime = Clock::now();

        const auto now = Clock::now();

        return std::chrono::duration<float>(now - startTime).count();
    }

    void buildTestCircles(
    std::vector<float3>& positions,
    std::vector<particleinfo>& particleInfos,
    float time)
{
    positions.clear();
    particleInfos.clear();

    constexpr int spiralCount = 1800;
    constexpr int wallColumns = 120;
    constexpr int wallRows = 70;
    constexpr int wallCount = wallColumns * wallRows;
    constexpr int orbitRings = 9;
    constexpr int orbitPerRing = 180;
    constexpr int orbitCount = orbitRings * orbitPerRing;
    constexpr int helixCount = 900;
    constexpr int floorColumns = 100;
    constexpr int floorRows = 60;
    constexpr int floorCount = floorColumns * floorRows;

    constexpr int circleCount =
        spiralCount +
        wallCount +
        orbitCount +
        helixCount +
        floorCount;

    positions.reserve(circleCount);
    particleInfos.reserve(circleCount);

    auto addCircle = [&](
        const float3& position,
        float radius,
        const float3& color,
        int bodyIndex,
        bool selected)
    {
        positions.push_back(position);

        particleinfo info;

        info.setRadius(radius);
        info.setMass(1.0f);
        info.setBodyIndex(bodyIndex);
        info.setVisible(true);
        info.setDynamic(true);
        info.setSelected(selected);

        /*
            Temporary color channel for the shader.
        */
        info.locality = color;

        particleInfos.push_back(info);
    };

    int bodyIndex = 0;

    /*
        Spiral galaxy.
    */
    for (int i = 0; i < spiralCount; ++i)
    {
        const float t =
            static_cast<float>(i) /
            static_cast<float>(spiralCount - 1);

        const float arm =
            static_cast<float>(i % 5);

        const float angle =
            t * 36.0f +
            arm * 1.2566370614f +
            time * 0.25f;

        const float radiusFromCenter =
            0.2f + t * 7.5f;

        const float wobble =
            std::sin(t * 40.0f + time * 2.0f) * 0.25f;

        const float x =
            std::cos(angle) * (radiusFromCenter + wobble);

        const float z =
            std::sin(angle) * (radiusFromCenter + wobble) - 7.0f;

        const float y =
            2.3f +
            std::sin(angle * 2.0f + time) * 0.25f;

        const float pulse =
            0.5f + 0.5f * std::sin(time * 3.0f + t * 50.0f);

        addCircle(
            float3(x, y, z),
            0.035f + pulse * 0.035f,
            float3(
                0.4f + 0.6f * pulse,
                0.25f + 0.45f * t,
                1.0f
            ),
            bodyIndex++,
            (i % 127) == 0
        );
    }

    /*
        Animated wave wall.
    */
    for (int i = 0; i < wallCount; ++i)
    {
        const int column = i % wallColumns;
        const int row = i / wallColumns;

        const float u =
            static_cast<float>(column) /
            static_cast<float>(wallColumns - 1);

        const float v =
            static_cast<float>(row) /
            static_cast<float>(wallRows - 1);

        const float x =
            (u - 0.5f) * 12.0f;

        const float y =
            0.3f + v * 6.0f;

        const float wave =
            std::sin(u * 30.0f + time * 2.0f) *
            std::cos(v * 18.0f + time * 1.5f);

        const float z =
            -13.0f + wave * 0.9f;

        const float glow =
            0.5f + 0.5f * wave;

        addCircle(
            float3(x, y, z),
            0.025f + glow * 0.018f,
            float3(
                0.1f + glow * 0.4f,
                0.35f + v * 0.5f,
                1.0f - glow * 0.3f
            ),
            bodyIndex++,
            false
        );
    }

    /*
        Orbital rings around the origin.
    */
    for (int ring = 0; ring < orbitRings; ++ring)
    {
        const float ringRadius =
            1.2f + static_cast<float>(ring) * 0.45f;

        const float ringHeight =
            0.7f + static_cast<float>(ring) * 0.18f;

        const float ringTilt =
            static_cast<float>(ring) * 0.33f;

        for (int j = 0; j < orbitPerRing; ++j)
        {
            const float t =
                static_cast<float>(j) /
                static_cast<float>(orbitPerRing);

            const float angle =
                t * 6.283185307f +
                time * (0.4f + static_cast<float>(ring) * 0.07f);

            const float x =
                std::cos(angle) * ringRadius;

            const float z =
                std::sin(angle) * ringRadius +
                std::sin(angle + ringTilt) * 0.4f;

            const float y =
                ringHeight +
                std::sin(angle * 2.0f + ringTilt) * 0.25f;

            const float colorAmount =
                static_cast<float>(ring) /
                static_cast<float>(orbitRings - 1);

            addCircle(
                float3(x, y, z),
                0.035f,
                float3(
                    1.0f,
                    0.35f + 0.45f * colorAmount,
                    0.15f + 0.6f * (1.0f - colorAmount)
                ),
                bodyIndex++,
                j == 0
            );
        }
    }

    /*
        Vertical helix column.
    */
    for (int i = 0; i < helixCount; ++i)
    {
        const float t =
            static_cast<float>(i) /
            static_cast<float>(helixCount - 1);

        const float angle =
            t * 52.0f +
            time * 1.4f;

        const float radius =
            1.0f + 0.35f * std::sin(t * 20.0f + time);

        const float x =
            5.0f + std::cos(angle) * radius;

        const float z =
            -4.0f + std::sin(angle) * radius;

        const float y =
            0.2f + t * 7.0f;

        addCircle(
            float3(x, y, z),
            0.032f,
            float3(
                0.2f + 0.8f * t,
                1.0f - 0.5f * t,
                0.6f + 0.4f * std::sin(angle)
            ),
            bodyIndex++,
            (i % 113) == 0
        );
    }

    /*
        Pulsing floor field.
    */
    for (int i = 0; i < floorCount; ++i)
    {
        const int column = i % floorColumns;
        const int row = i / floorColumns;

        const float u =
            static_cast<float>(column) /
            static_cast<float>(floorColumns - 1);

        const float v =
            static_cast<float>(row) /
            static_cast<float>(floorRows - 1);

        const float x =
            (u - 0.5f) * 13.0f;

        const float z =
            (v - 0.5f) * 8.0f + 2.0f;

        const float distance =
            std::sqrt(x * x + z * z);

        const float wave =
            0.5f +
            0.5f * std::sin(distance * 3.0f - time * 4.0f);

        const float y =
            -0.8f + wave * 0.25f;

        addCircle(
            float3(x, y, z),
            0.018f + wave * 0.025f,
            float3(
                0.1f + wave * 0.5f,
                0.8f,
                0.35f + wave * 0.5f
            ),
            bodyIndex++,
            false
        );
    }
}
}

CircleRenderer::CircleRenderer()
{
}

bool CircleRenderer::onInit()
{
    std::string vertexShaderText;
    std::string fragmentShaderText;

    if (!ShaderReader::readShader(
            std::filesystem::path("debug") / "circle" / "circle.vert",
            vertexShaderText
        ))
    {
        std::cout << "Failed to read circle vertex shader\n";
        return false;
    }

    if (!ShaderReader::readShader(
            std::filesystem::path("debug") / "circle" / "circle.frag",
            fragmentShaderText
        ))
    {
        std::cout << "Failed to read circle fragment shader\n";
        return false;
    }

    if (!setShaderProgram(
            vertexShaderText.c_str(),
            fragmentShaderText.c_str()
        ))
    {
        std::cout << "Failed to create circle renderer shader program\n";
        return false;
    }

    /*
        SSBO 0: positions, float3[]
        SSBO 1: particle infos, particleinfo[]
    */
    if (!createBuffer<float3, particleinfo>())
    {
        std::cout << "Failed to create circle renderer SSBOs\n";
        return false;
    }

    positions.clear();
    particleInfos.clear();

    buildTestCircles(
        positions,
        particleInfos,
        0.0f
    );

    return true;
}

bool CircleRenderer::onRender(Camera& camera)
{
    const float time = getElapsedTimeSeconds();

    buildTestCircles(
        positions,
        particleInfos,
        time
    );

    if (positions.empty())
    {
        std::cout << "No circles to upload\n";
        return false;
    }

    if (positions.size() != particleInfos.size())
    {
        std::cout << "Circle position/particle info count mismatch\n";
        return false;
    }

    const int circleCount =
        static_cast<int>(positions.size());

    if (!uploadBufferData<float3>(
            POSITION_SSBO_INDEX,
            positions.data(),
            circleCount
        ))
    {
        std::cout << "Failed to upload circle positions\n";
        return false;
    }

    if (!uploadBufferData<particleinfo>(
            PARTICLE_INFO_SSBO_INDEX,
            particleInfos.data(),
            circleCount
        ))
    {
        std::cout << "Failed to upload circle particle infos\n";
        return false;
    }

    const std::array<float, 16> glMatrixArray =
        camera.getGLMatrix();

    if (!setMat4Uniform(
            "u_view_projection",
            glMatrixArray.data()
        ))
    {
        return false;
    }

    /*
        Draw one quad per circle.
        The vertex shader uses gl_InstanceID to select the circle,
        and gl_VertexID to generate the six quad vertices.
    */
    glDrawArraysInstanced(
        GL_TRIANGLES,
        0,
        QUAD_VERTEX_COUNT,
        circleCount
    );

    return true;
}

void CircleRenderer::onRelease()
{
    positions.clear();
    particleInfos.clear();

    std::cout << "Releasing Circle renderer\n";
}