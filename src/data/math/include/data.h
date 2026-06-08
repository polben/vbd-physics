#pragma once

#include "scalars_math.h"

#include <type_traits>

struct particleinfo
{
    float radius = 0.0f;
    int flag = 0;
    int bodyIndex = -1;
    float mass = -1.0f;
    float3 locality = float3(0.0f, 0.0f, 0.0f);

    static constexpr int DynamicBit = 0;
    static constexpr int SurfaceBit = 1;
    static constexpr int VisibleBit = 2;
    static constexpr int SelectedBit = 3;

    static constexpr int DynamicMask = 1 << DynamicBit;
    static constexpr int SurfaceMask = 1 << SurfaceBit;
    static constexpr int VisibleMask = 1 << VisibleBit;
    static constexpr int SelectedMask = 1 << SelectedBit;

    particleinfo() = default;

    void setMass(float newMass)
    {
        mass = newMass;
    }

    void setRadius(float newRadius)
    {
        radius = newRadius;
    }

    void setBodyIndex(int newBodyIndex)
    {
        bodyIndex = newBodyIndex;
    }

    void setDynamic(bool value)
    {
        setBit(DynamicMask, value);
    }

    void setSurface(bool value)
    {
        setBit(SurfaceMask, value);
    }

    void setVisible(bool value)
    {
        setBit(VisibleMask, value);
    }

    void setSelected(bool value)
    {
        setBit(SelectedMask, value);
    }

    bool isDynamic() const
    {
        return (flag & DynamicMask) != 0;
    }

    bool isSurface() const
    {
        return (flag & SurfaceMask) != 0;
    }

    bool isVisible() const
    {
        return (flag & VisibleMask) != 0;
    }

    bool isSelected() const
    {
        return (flag & SelectedMask) != 0;
    }

private:
    void setBit(int mask, bool value)
    {
        if (value)
        {
            flag |= mask;
        }
        else
        {
            flag &= ~mask;
        }
    }
};

static_assert(
    std::is_trivially_copyable<particleinfo>::value,
    "particleinfo must be trivially copyable for SSBO upload"
);