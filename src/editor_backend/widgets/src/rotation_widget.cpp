#include "rotation_widget.h"
#include "base_widget.h"
#include "color_utils.h"
#include "fem_data.h"
#include "graphics_data.h"
#include "graphics_primitives.h"
#include "rotation_interaction.h"
#include <memory>
#include <vector>

#include "scalars_math.h"
#include "transform.h"
#include "user_input.h"

RotationWidget::RotationWidget(Transform* parentTransform) : BaseWidget(parentTransform, 0){

}

FemData RotationWidget::GetPhysicsData() {
    return FemData();
};

std::vector<obb> RotationWidget::GetOBBs() {
    float spacing = radius / 10;
    std::vector<float3> spherePoints = spherePointFibonacci(radius, spacing);

    std::vector<obb> obbs;
    obbs.reserve(spherePoints.size());

    for(int i = 0; i < spherePoints.size(); i++){
        obbs.push_back(obb(spherePoints[i] + getParent()->getPosition(), float3::One * spacing));
    }

    return obbs;
};

GraphicsData RotationWidget::onGetRenderData(UserInput* input) {
    GraphicsData g;

    float3 transformLocalX = getParent()->getRotation() * float3::X;
    float3 transformLocalY = getParent()->getRotation() * float3::Y;
    float3 transformLocalZ = getParent()->getRotation() * float3::Z;

    int ringResolution = 64;

    std::array<GraphicsData, 3> rings = {
        Graphics::Ring(getParent()->getRotation() * float3::X, radius, Colors::Red, ringResolution),
        Graphics::Ring(getParent()->getRotation() * float3::Y, radius, Colors::Green, ringResolution),
        Graphics::Ring(getParent()->getRotation() * float3::Z, radius, Colors::Blue, ringResolution)
    };

    float3 transformPos = getParent()->getPosition();

    for (auto& ring : rings)
    {
        for(LineData& line : ring.lines){
            line.a += transformPos;
            line.b += transformPos;
        }

        g.Add(ring);
    }


    return g;
};

std::unique_ptr<BaseInteraction> RotationWidget::createInteraction() {
    return std::make_unique<RotationInteraction>(this);
};

std::vector<float3> RotationWidget::spherePointFibonacci(float radius, float spacing)
{
    constexpr float PI = 3.14159265358979323846f;
    float GoldenAngle = PI * (3.0f - sqrtf(5.0f));

    const float area = 4.0f * PI * radius * radius;

    // Estimated number of points from desired average spacing.
    const int count = std::max(1, (int)roundf(area / (spacing * spacing)));

    std::vector<float3> points;
    points.reserve(count);

    for (int i = 0; i < count; ++i)
    {
        const float y = 1.0f - (2.0f * i + 1.0f) / count;
        const float r = sqrtf(std::max(0.0f, 1.0f - y * y));
        const float theta = GoldenAngle * i;

        points.emplace_back(float3{
            radius * cosf(theta) * r,
            radius * y,
            radius * sinf(theta) * r
        });
    }

    return points;
}