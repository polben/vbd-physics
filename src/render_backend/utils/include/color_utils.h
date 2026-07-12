#pragma once

#include "scalars_math.h"
#include <chrono>

namespace Colors
{
    inline constexpr float3 Red     = float3(1.0f, 0.0f, 0.0f);
    inline constexpr float3 Green   = float3(0.0f, 1.0f, 0.0f);
    inline constexpr float3 Blue    = float3(0.0f, 0.0f, 1.0f);

    inline constexpr float3 White   = float3(1.0f, 1.0f, 1.0f);
    inline constexpr float3 Black   = float3(0.0f, 0.0f, 0.0f);
    inline constexpr float3 Gray    = float3(0.5f, 0.5f, 0.5f);

    inline constexpr float3 Yellow  = float3(1.0f, 1.0f, 0.0f);
    inline constexpr float3 Cyan    = float3(0.0f, 1.0f, 1.0f);
    inline constexpr float3 Magenta = float3(1.0f, 0.0f, 1.0f);

    inline constexpr float3 Orange  = float3(1.0f, 0.5f, 0.0f);
    inline constexpr float3 Purple  = float3(0.5f, 0.0f, 1.0f);
    inline constexpr float3 Pink    = float3(1.0f, 0.4f, 0.7f);
    

    inline float MyGetTime()
    {
        using clock = std::chrono::steady_clock;

        static const auto start = clock::now();

        return std::chrono::duration<float>(
            clock::now() - start
        ).count();
    }

    struct RGBProxy
    {
        operator float3() const
        {
            float t = MyGetTime();

            return float3(
                0.5f + 0.5f * sinf(t),
                0.5f + 0.5f * sinf(t + 2.0943951f), // +120°
                0.5f + 0.5f * sinf(t + 4.1887902f)  // +240°
            );
        }
    };

    inline constexpr RGBProxy RGB{};

    
}