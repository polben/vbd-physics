#include "circle_renderer.h"

#include <array>
#include <iostream>

#include <glad/gl.h>

namespace
{
    constexpr int POSITION_SSBO_INDEX = 0;
    constexpr int CIRCLE_DATA_SSBO_INDEX = 1;

    constexpr int QUAD_VERTEX_COUNT = 6;
}

void CircleRenderer::clear()
{
    positions.clear();
    circleData.clear();
}

void CircleRenderer::addCircle(
    const float3& position,
    float radius,
    const float3& color)
{
    positions.push_back(position);

    circleData.emplace_back(
        radius,
        color.x,
        color.y,
        color.z
    );
}

void CircleRenderer::addCircles(
    const std::vector<float3>& circlePositions,
    const std::vector<float4>& circleDataValues)
{
    if (circlePositions.size() != circleDataValues.size())
    {
        std::cout << "Circle position/data count mismatch in addCircles\n";
        return;
    }

    positions.insert(
        positions.end(),
        circlePositions.begin(),
        circlePositions.end()
    );

    circleData.insert(
        circleData.end(),
        circleDataValues.begin(),
        circleDataValues.end()
    );
}

int CircleRenderer::getCircleCount() const
{
    return static_cast<int>(positions.size());
}

bool CircleRenderer::empty() const
{
    return positions.empty();
}

const Shader& CircleRenderer::getShader() const
{
    return shader;
}

bool CircleRenderer::onInit()
{
    clear();
    return true;
}

bool CircleRenderer::onRender(Camera& camera)
{
    if (positions.empty())
    {
        return true;
    }

    if (positions.size() != circleData.size())
    {
        std::cout << "Circle position/data count mismatch\n";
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

    if (!uploadBufferData<float4>(
            CIRCLE_DATA_SSBO_INDEX,
            circleData.data(),
            circleCount
        ))
    {
        std::cout << "Failed to upload circle data\n";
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
    clear();

    std::cout << "Releasing Circle renderer\n";
}