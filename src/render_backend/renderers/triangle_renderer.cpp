#include "triangle_renderer.h"

#include <array>
#include <iostream>

#include <glad/gl.h>

namespace
{
    constexpr int POSITION_SSBO_INDEX = 0;
    constexpr int NORMAL_SSBO_INDEX   = 1;
    constexpr int COLOR_SSBO_INDEX    = 2;
}

void TriangleRenderer::clear()
{
    positions.clear();
    normals.clear();
    colors.clear();
}

void TriangleRenderer::addTriangle(
    const float3& a,
    const float3& b,
    const float3& c,
    const float3& color)
{
    positions.push_back(a);
    positions.push_back(b);
    positions.push_back(c);

    float3 normal =
        float3::normalize(
            float3::cross(
                b - a,
                c - a));

    normals.push_back(normal);
    normals.push_back(normal);
    normals.push_back(normal);

    colors.push_back(color);
    colors.push_back(color);
    colors.push_back(color);
}

void TriangleRenderer::addTriangle(
    const TriangleData& triangle)
{
    addTriangle(
        triangle.v1,
        triangle.v2,
        triangle.v3,
        triangle.color
    );
}

int TriangleRenderer::getTriangleCount() const
{
    return static_cast<int>(positions.size()) / 3;
}

bool TriangleRenderer::empty() const
{
    return positions.empty();
}

const Shader& TriangleRenderer::getShader() const
{
    return shader;
}

bool TriangleRenderer::onInit()
{
    clear();
    return true;
}

bool TriangleRenderer::onRender(Camera& camera)
{
    if (positions.empty())
        return true;

    if (!uploadBufferData<float3>(
            POSITION_SSBO_INDEX,
            positions.data(),
            static_cast<int>(positions.size())))
    {
        return false;
    }

    if (!uploadBufferData<float3>(
            NORMAL_SSBO_INDEX,
            normals.data(),
            static_cast<int>(normals.size())))
    {
        return false;
    }

    if (!uploadBufferData<float3>(
            COLOR_SSBO_INDEX,
            colors.data(),
            static_cast<int>(colors.size())))
    {
        return false;
    }

    auto matrix = camera.getGLMatrix();

    if (!setMat4Uniform(
            "u_view_projection",
            matrix.data()))
    {
        return false;
    }

    glDrawArrays(
        GL_TRIANGLES,
        0,
        static_cast<int>(positions.size()));

    return true;
}

void TriangleRenderer::onRelease()
{
    clear();

    std::cout << "Releasing Triangle renderer\n";
}