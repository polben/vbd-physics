#include "mesh_renderer.h"

#include <array>
#include <chrono>
#include <cmath>
#include <iostream>

#include <glad/gl.h>

namespace
{
    constexpr int POSITION_SSBO_INDEX = 0;
    constexpr int COLOR_SSBO_INDEX = 1;

    float getElapsedTimeSeconds()
    {
        using Clock = std::chrono::steady_clock;

        static const auto startTime = Clock::now();

        const auto now = Clock::now();

        return std::chrono::duration<float>(now - startTime).count();
    }

    float heightFunction(float x, float z, float time)
    {
        const float waveA =
            std::sin(x * 1.7f + time * 1.4f);

        const float waveB =
            std::cos(z * 1.3f - time * 1.1f);

        const float waveC =
            std::sin((x + z) * 0.9f + time * 0.8f);

        return 0.35f * waveA + 0.25f * waveB + 0.2f * waveC;
    }

    float3 colorFunction(float x, float z, float y)
    {
        const float r =
            0.35f + 0.35f * std::sin(x * 0.8f + y * 2.0f);

        const float g =
            0.45f + 0.35f * std::sin(z * 0.7f + y * 1.5f);

        const float b =
            0.75f + 0.25f * std::sin((x + z) * 0.5f);

        return float3(r, g, b);
    }

    void addVertex(
        std::vector<float3>& positions,
        std::vector<float3>& colors,
        const float3& position,
        const float3& color
    )
    {
        positions.push_back(position);
        colors.push_back(color);
    }

    void addTriangle(
        std::vector<float3>& positions,
        std::vector<float3>& colors,
        const float3& a,
        const float3& b,
        const float3& c,
        const float3& colorA,
        const float3& colorB,
        const float3& colorC
    )
    {
        addVertex(positions, colors, a, colorA);
        addVertex(positions, colors, b, colorB);
        addVertex(positions, colors, c, colorC);
    }

    void buildTestMesh(
        std::vector<float3>& positions,
        std::vector<float3>& colors,
        float time
    )
    {
        positions.clear();
        colors.clear();

        constexpr int columns = 120;
        constexpr int rows = 120;

        constexpr float width = 14.0f;
        constexpr float depth = 14.0f;

        constexpr float yOffset = 0.0f;
        constexpr float zOffset = -7.0f;

        const int quadCount =
            (columns - 1) * (rows - 1);

        const int triangleCount =
            quadCount * 2;

        const int vertexCount =
            triangleCount * 3;

        positions.reserve(vertexCount);
        colors.reserve(vertexCount);

        auto makePoint = [&](int column, int row) -> float3
        {
            const float u =
                static_cast<float>(column) /
                static_cast<float>(columns - 1);

            const float v =
                static_cast<float>(row) /
                static_cast<float>(rows - 1);

            const float x =
                (u - 0.5f) * width;

            const float z =
                (v - 0.5f) * depth + zOffset;

            const float distance =
                std::sqrt(x * x + z * z);

            const float ripple =
                std::sin(distance * 2.0f - time * 3.0f) * 0.25f;

            const float y =
                yOffset +
                heightFunction(x, z, time) +
                ripple;

            return float3(x, y, z);
        };

        for (int row = 0; row < rows - 1; ++row)
        {
            for (int column = 0; column < columns - 1; ++column)
            {
                const float3 p00 = makePoint(column, row);
                const float3 p10 = makePoint(column + 1, row);
                const float3 p01 = makePoint(column, row + 1);
                const float3 p11 = makePoint(column + 1, row + 1);

                const float3 c00 =
                    colorFunction(p00.x, p00.z, p00.y);

                const float3 c10 =
                    colorFunction(p10.x, p10.z, p10.y);

                const float3 c01 =
                    colorFunction(p01.x, p01.z, p01.y);

                const float3 c11 =
                    colorFunction(p11.x, p11.z, p11.y);

                addTriangle(
                    positions,
                    colors,
                    p00,
                    p10,
                    p11,
                    c00,
                    c10,
                    c11
                );

                addTriangle(
                    positions,
                    colors,
                    p00,
                    p11,
                    p01,
                    c00,
                    c11,
                    c01
                );
            }
        }
    }
}

const Shader& MeshRenderer::getShader() const
{
    return shader;
}

bool MeshRenderer::onInit()
{
    positions.clear();
    colors.clear();

    buildTestMesh(
        positions,
        colors,
        0.0f
    );

    return true;
}

bool MeshRenderer::onRender(Camera& camera)
{
    const float time =
        getElapsedTimeSeconds();

    buildTestMesh(
        positions,
        colors,
        time
    );

    if (positions.empty())
    {
        std::cout << "No mesh vertices to upload\n";
        return false;
    }

    if (positions.size() != colors.size())
    {
        std::cout << "Mesh position/color count mismatch\n";
        return false;
    }

    const int vertexCount =
        static_cast<int>(positions.size());

    if (!uploadBufferData<float3>(
            POSITION_SSBO_INDEX,
            positions.data(),
            vertexCount
        ))
    {
        std::cout << "Failed to upload mesh positions\n";
        return false;
    }

    if (!uploadBufferData<float3>(
            COLOR_SSBO_INDEX,
            colors.data(),
            vertexCount
        ))
    {
        std::cout << "Failed to upload mesh colors\n";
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

    glDrawArrays(
        GL_TRIANGLES,
        0,
        vertexCount
    );

    return true;
}

void MeshRenderer::onRelease()
{
    positions.clear();
    colors.clear();

    std::cout << "Releasing Mesh renderer\n";
}