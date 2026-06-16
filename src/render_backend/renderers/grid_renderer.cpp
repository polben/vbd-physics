#include "grid_renderer.h"

#include <array>
#include <iostream>

#include <glad/gl.h>

namespace
{
    constexpr int POSITION_SSBO_INDEX = 0;
    constexpr int COLOR_SSBO_INDEX = 1;

    void addLine(
        std::vector<float3>& positions,
        std::vector<float3>& colors,
        const float3& a,
        const float3& b,
        const float3& color)
    {
        positions.push_back(a);
        positions.push_back(b);

        colors.push_back(color);
        colors.push_back(color);
    }
}

const Shader& GridRenderer::getShader() const
{
    return shader;
}

bool GridRenderer::onInit()
{
    buildGrid();
    return true;
}

bool GridRenderer::onRender(Camera& camera)
{
    if (positions.empty())
    {
        std::cout << "No grid vertices to upload\n";
        return false;
    }

    if (positions.size() != colors.size())
    {
        std::cout << "Grid position/color count mismatch\n";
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
        std::cout << "Failed to upload grid positions\n";
        return false;
    }

    if (!uploadBufferData<float3>(
            COLOR_SSBO_INDEX,
            colors.data(),
            vertexCount
        ))
    {
        std::cout << "Failed to upload grid colors\n";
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
        GL_LINES,
        0,
        vertexCount
    );

    return true;
}

void GridRenderer::onRelease()
{
    positions.clear();
    colors.clear();

    std::cout << "Releasing Grid renderer\n";
}

void GridRenderer::buildGrid()
{
    positions.clear();
    colors.clear();

    constexpr float gridSize = 100.0f;      // 1 meter x 1 meter
    constexpr int subdivisions = 100;      // 10 cm spacing
    constexpr float halfSize = gridSize * 0.5f;
    constexpr float spacing = gridSize / static_cast<float>(subdivisions);

    const float3 gridColor(0.25f, 0.25f, 0.28f);
    const float3 centerColor(0.45f, 0.45f, 0.48f);
    const float3 borderColor(0.7f, 0.7f, 0.75f);

    for (int i = 0; i <= subdivisions; ++i)
    {
        const float p =
            -halfSize + static_cast<float>(i) * spacing;

        const bool isCenter = i == subdivisions / 2;
        const bool isBorder = i == 0 || i == subdivisions;

        const float3 color =
            isBorder ? borderColor :
            isCenter ? centerColor :
            gridColor;

        // Lines parallel to X axis
        addLine(
            positions,
            colors,
            float3(-halfSize, 0.0f, p),
            float3( halfSize, 0.0f, p),
            color
        );

        // Lines parallel to Z axis
        addLine(
            positions,
            colors,
            float3(p, 0.0f, -halfSize),
            float3(p, 0.0f,  halfSize),
            color
        );
    }
}