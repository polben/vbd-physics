#include "line_renderer.h"

#include <array>
#include <iostream>

#include <glad/gl.h>

namespace
{
    constexpr int POSITION_SSBO_INDEX = 0;
    constexpr int COLOR_SSBO_INDEX = 1;
}

void LineRenderer::clear()
{
    positions.clear();
    colors.clear();
}

void LineRenderer::addLine(
    const float3& a,
    const float3& b,
    const float3& color)
{
    positions.push_back(a);
    positions.push_back(b);

    colors.push_back(color);
    colors.push_back(color);
}

void LineRenderer::addLine(
    const float3& a,
    const float3& b,
    const float3& colorA,
    const float3& colorB)
{
    positions.push_back(a);
    positions.push_back(b);

    colors.push_back(colorA);
    colors.push_back(colorB);
}

void LineRenderer::addLines(
    const std::vector<float3>& linePositions,
    const std::vector<float3>& lineColors)
{
    if (linePositions.size() != lineColors.size())
    {
        std::cout << "Line position/color count mismatch in addLines\n";
        return;
    }

    if ((linePositions.size() % 2) != 0)
    {
        std::cout << "Line vertex count must be even in addLines\n";
        return;
    }

    positions.insert(
        positions.end(),
        linePositions.begin(),
        linePositions.end()
    );

    colors.insert(
        colors.end(),
        lineColors.begin(),
        lineColors.end()
    );
}

int LineRenderer::getLineCount() const
{
    return static_cast<int>(positions.size() / 2);
}

int LineRenderer::getVertexCount() const
{
    return static_cast<int>(positions.size());
}

bool LineRenderer::empty() const
{
    return positions.empty();
}

const Shader& LineRenderer::getShader() const
{
    return shader;
}

bool LineRenderer::onInit()
{
    clear();
    return true;
}

bool LineRenderer::onRender(Camera& camera)
{
    if (positions.empty())
    {
        return true;
    }

    if (positions.size() != colors.size())
    {
        std::cout << "Line position/color count mismatch\n";
        return false;
    }

    if ((positions.size() % 2) != 0)
    {
        std::cout << "Line vertex count must be even\n";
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
        std::cout << "Failed to upload line positions\n";
        return false;
    }

    if (!uploadBufferData<float3>(
            COLOR_SSBO_INDEX,
            colors.data(),
            vertexCount
        ))
    {
        std::cout << "Failed to upload line colors\n";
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

void LineRenderer::onRelease()
{
    clear();

    std::cout << "Releasing Line renderer\n";
}