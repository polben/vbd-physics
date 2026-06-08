#include "line_renderer.h"

#include "scalars_math.h"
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
    constexpr int COLOR_SSBO_INDEX = 1;

    constexpr float PI = 3.1415926535f;
    constexpr float TWO_PI = PI * 2.0f;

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

    void addLine(
        std::vector<float3>& positions,
        std::vector<float3>& colors,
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

    void addGrid(
        std::vector<float3>& positions,
        std::vector<float3>& colors)
    {
        constexpr int gridHalfSize = 20;
        constexpr float gridSpacing = 1.0f;

        const float3 gridColor(0.22f, 0.22f, 0.25f);
        const float3 centerGridColor(0.38f, 0.38f, 0.42f);

        const float limit =
            static_cast<float>(gridHalfSize) * gridSpacing;

        for (int i = -gridHalfSize; i <= gridHalfSize; ++i)
        {
            const float p =
                static_cast<float>(i) * gridSpacing;

            const bool isCenter = i == 0;
            const float3 color =
                isCenter ? centerGridColor : gridColor;

            addLine(
                positions,
                colors,
                float3(-limit, 0.0f, p),
                float3( limit, 0.0f, p),
                color
            );

            addLine(
                positions,
                colors,
                float3(p, 0.0f, -limit),
                float3(p, 0.0f,  limit),
                color
            );
        }
    }

    void addAxes(
        std::vector<float3>& positions,
        std::vector<float3>& colors)
    {
        addLine(
            positions,
            colors,
            float3(-5.0f, 0.02f, 0.0f),
            float3( 5.0f, 0.02f, 0.0f),
            float3(1.0f, 0.0f, 0.0f)
        );

        addLine(
            positions,
            colors,
            float3(0.0f, -5.0f, 0.0f),
            float3(0.0f,  5.0f, 0.0f),
            float3(0.0f, 1.0f, 0.0f)
        );

        addLine(
            positions,
            colors,
            float3(0.0f, 0.02f, -5.0f),
            float3(0.0f, 0.02f,  5.0f),
            float3(0.0f, 0.25f, 1.0f)
        );
    }

    void addAnimatedSineWave(
        std::vector<float3>& positions,
        std::vector<float3>& colors,
        float time)
    {
        constexpr int waveSegments = 96;
        constexpr float waveLength = 16.0f;

        for (int i = 0; i < waveSegments; ++i)
        {
            const float t0 =
                static_cast<float>(i) /
                static_cast<float>(waveSegments);

            const float t1 =
                static_cast<float>(i + 1) /
                static_cast<float>(waveSegments);

            const float x0 = (t0 - 0.5f) * waveLength;
            const float x1 = (t1 - 0.5f) * waveLength;

            const float z0 = 3.0f;
            const float z1 = 3.0f;

            const float y0 =
                1.0f +
                std::sin(x0 * 1.5f + time * 3.0f) * 0.5f;

            const float y1 =
                1.0f +
                std::sin(x1 * 1.5f + time * 3.0f) * 0.5f;

            addLine(
                positions,
                colors,
                float3(x0, y0, z0),
                float3(x1, y1, z1),
                float3(1.0f, 0.8f, 0.1f),
                float3(1.0f, 0.2f, 0.1f)
            );
        }
    }

    void addRotatingRays(
        std::vector<float3>& positions,
        std::vector<float3>& colors,
        float time)
    {
        constexpr int rayCount = 24;
        constexpr float radius = 4.0f;

        const float3 center(0.0f, 1.5f, 0.0f);

        for (int i = 0; i < rayCount; ++i)
        {
            const float a =
                time * 1.2f +
                static_cast<float>(i) *
                TWO_PI /
                static_cast<float>(rayCount);

            const float x = std::cos(a) * radius;
            const float z = std::sin(a) * radius;

            const float y =
                1.5f +
                0.5f * std::sin(time * 2.0f + static_cast<float>(i));

            addLine(
                positions,
                colors,
                center,
                float3(x, y, z),
                float3(0.2f, 1.0f, 1.0f),
                float3(0.8f, 0.2f, 1.0f)
            );
        }
    }

    void addWireCube(
        std::vector<float3>& positions,
        std::vector<float3>& colors,
        const float3& center,
        float halfSize,
        const float3& color)
    {
        const float3 p000 =
            center + float3(-halfSize, -halfSize, -halfSize);

        const float3 p001 =
            center + float3(-halfSize, -halfSize,  halfSize);

        const float3 p010 =
            center + float3(-halfSize,  halfSize, -halfSize);

        const float3 p011 =
            center + float3(-halfSize,  halfSize,  halfSize);

        const float3 p100 =
            center + float3( halfSize, -halfSize, -halfSize);

        const float3 p101 =
            center + float3( halfSize, -halfSize,  halfSize);

        const float3 p110 =
            center + float3( halfSize,  halfSize, -halfSize);

        const float3 p111 =
            center + float3( halfSize,  halfSize,  halfSize);

        addLine(positions, colors, p000, p001, color);
        addLine(positions, colors, p001, p011, color);
        addLine(positions, colors, p011, p010, color);
        addLine(positions, colors, p010, p000, color);

        addLine(positions, colors, p100, p101, color);
        addLine(positions, colors, p101, p111, color);
        addLine(positions, colors, p111, p110, color);
        addLine(positions, colors, p110, p100, color);

        addLine(positions, colors, p000, p100, color);
        addLine(positions, colors, p001, p101, color);
        addLine(positions, colors, p010, p110, color);
        addLine(positions, colors, p011, p111, color);
    }

    void addBouncingCube(
        std::vector<float3>& positions,
        std::vector<float3>& colors,
        float time)
    {
        const float y =
            1.0f + std::sin(time * 2.0f) * 0.5f;

        addWireCube(
            positions,
            colors,
            float3(0.0f, y, -4.0f),
            1.0f,
            float3(0.4f, 1.0f, 0.4f)
        );
    }

    void addLineWall(
        std::vector<float3>& positions,
        std::vector<float3>& colors)
    {
        constexpr int lineCount = 10000;

        constexpr int columns = 100;
        constexpr int rows = 100;

        constexpr float spacing = 0.08f;
        constexpr float lineLength = 0.06f;

        const float wallZ = -10.0f;
        const float wallCenterY = 4.0f;

        const float halfWidth =
            static_cast<float>(columns - 1) * spacing * 0.5f;

        const float halfHeight =
            static_cast<float>(rows - 1) * spacing * 0.5f;

        for (int i = 0; i < lineCount; ++i)
        {
            const int xIndex = i % columns;
            const int yIndex = i / columns;

            const float x =
                static_cast<float>(xIndex) * spacing - halfWidth;

            const float y =
                wallCenterY +
                static_cast<float>(yIndex) * spacing - halfHeight;

            const float wave =
                std::sin(static_cast<float>(xIndex) * 0.21f) *
                std::cos(static_cast<float>(yIndex) * 0.17f);

            const float depthOffset = wave * 0.35f;

            const float3 a(
                x - lineLength,
                y,
                wallZ + depthOffset
            );

            const float3 b(
                x + lineLength,
                y,
                wallZ - depthOffset
            );

            const float colorAmount =
                static_cast<float>(yIndex) /
                static_cast<float>(rows - 1);

            const float3 color(
                0.2f + colorAmount * 0.6f,
                0.4f,
                1.0f - colorAmount * 0.5f
            );

            addLine(
                positions,
                colors,
                a,
                b,
                color
            );
        }
    }

    void buildDebugLines(
        std::vector<float3>& positions,
        std::vector<float3>& colors,
        float time)
    {
        positions.clear();
        colors.clear();

        addGrid(positions, colors);
        addAxes(positions, colors);
        addAnimatedSineWave(positions, colors, time);
        addRotatingRays(positions, colors, time);
        addBouncingCube(positions, colors, time);
        addLineWall(positions, colors);
    }

    float getElapsedTimeSeconds()
    {
        using Clock = std::chrono::steady_clock;

        static const auto startTime = Clock::now();

        const auto now = Clock::now();

        return std::chrono::duration<float>(now - startTime).count();
    }
}

LineRenderer::LineRenderer()
{
}

bool LineRenderer::onInit()
{
    std::string vertexShaderText;
    std::string fragmentShaderText;

    if (!ShaderReader::readShader(
            std::filesystem::path("debug") / "line" / "line.vert",
            vertexShaderText
        ))
    {
        std::cout << "Failed to read line vertex shader\n";
        return false;
    }

    if (!ShaderReader::readShader(
            std::filesystem::path("debug") / "line" / "line.frag",
            fragmentShaderText
        ))
    {
        std::cout << "Failed to read line fragment shader\n";
        return false;
    }

    if (!setShaderProgram(
            vertexShaderText.c_str(),
            fragmentShaderText.c_str()
        ))
    {
        std::cout << "Failed to create line renderer shader program\n";
        return false;
    }

    /*
        SSBO 0: positions, float3[]
        SSBO 1: colors, float3[]
    */
    if (!createBuffer<float3, float3>())
    {
        std::cout << "Failed to create line renderer SSBOs\n";
        return false;
    }

    positions.clear();
    colors.clear();

    buildDebugLines(positions, colors, 0.0f);

    return true;
}

bool LineRenderer::onRender(Camera& camera)
{
    const float time = getElapsedTimeSeconds();

    buildDebugLines(positions, colors, time);

    if (positions.empty())
    {
        std::cout << "No line vertices to upload\n";
        return false;
    }

    if (positions.size() != colors.size())
    {
        std::cout << "Line position/color count mismatch\n";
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

    if (!setMat4Uniform("u_view_projection", glMatrixArray.data()))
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
    positions.clear();
    colors.clear();

    std::cout << "Releasing Line renderer\n";
}