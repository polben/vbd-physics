#pragma once

#include "base_widget.h"
#include "color_utils.h"
#include "fem/fem_data.h"
#include "graphics_data.h"
#include "scalars_math.h"
#include "transform.h"
#include "user_input.h"


#include <vector>
#include <cmath>
#include <algorithm>

class AxisWidget : public BaseWidget {
public:
    explicit AxisWidget(Transform* parent, int axisNumber)
        : BaseWidget(parent)
    {
        parentedTransform = parent;

        if (axisNumber >= 3 || axisNumber < 0) {
            this->axisNumber = 0;
        } else {
            this->axisNumber = axisNumber;
        }
    }

    FemData GetPhysicsData() override{
        return FemData();
    }
    
    int onInteract(UserInput* input) override {
        if (!parentOk()) {
            stopDragging();
            return -1;
        }

        if (ray::equal(input->mouseRay, ray::NullRay())) {
            stopDragging();
            return -1;
        }

        // Start dragging exactly once, on the first frame of the mouse press.
        if (input->leftMousePressed) {
            beginDrag(input);
        }

        // Continue dragging while the mouse is held.
        //
        // This keeps working even when the mouse leaves the widget bounds,
        // because WidgetSelector captures this widget during the drag.
        if (dragging && input->leftMouseDown) {
            updateDrag(input);
        }

        // Stop dragging on the release frame.
        //
        // The selector intentionally still returns this captured widget on
        // the release frame, so this code gets a chance to clean up.
        if (input->leftMouseReleased) {
            stopDragging();
        }

        return 0;
    }

    int onInteract2D(UserInput* input) override {
        

        return 0;
    }

    std::vector<obb> onGetBoundingBoxes() override {
        if (!parentOk()) {
            return {};
        }

        const float3 parentPosition = getParent()->getPosition();
        const float3 direction = getAxisDirection();

        const float3 start = parentPosition;
        const float3 end = parentPosition + direction * arrowLength;

        const float padding = arrowHeadWidth;

        float3 minPoint {
            std::min(start.x, end.x) - padding,
            std::min(start.y, end.y) - padding,
            std::min(start.z, end.z) - padding
        };

        float3 maxPoint {
            std::max(start.x, end.x) + padding,
            std::max(start.y, end.y) + padding,
            std::max(start.z, end.z) + padding
        };

        return {
            obb(aabb {
                minPoint,
                maxPoint
            })
        };
    }

    GraphicsData onGetRenderData(bool showBoundingBoxes) override {
        GraphicsData data;

        if (showBoundingBoxes) {
            std::vector<obb> bounds = onGetBoundingBoxes();

            for (obb& bound : bounds) {
                data.Add(
                    Graphics::Box(
                        bound,
                        Colors::White));
            }
        }

        if (!parentOk()) {
            return data;
        }

        const float3 parentPosition = getParent()->getPosition();
        const float3 axisDirection = getAxisDirection();

        if (axisNumber == 0) {
            data.Add(Graphics::Arrow(
                axisDirection,
                parentPosition,
                Colors::Red,
                arrowLength,
                arrowHeadWidth,
                coneResolution
            ));
        } else if (axisNumber == 1) {
            data.Add(Graphics::Arrow(
                axisDirection,
                parentPosition,
                Colors::Green,
                arrowLength,
                arrowHeadWidth,
                coneResolution
            ));
        } else if (axisNumber == 2) {
            data.Add(Graphics::Arrow(
                axisDirection,
                parentPosition,
                Colors::Blue,
                arrowLength,
                arrowHeadWidth,
                coneResolution
            ));
        }

        return data;
    }

private:
    Transform* parentedTransform = nullptr;

    int axisNumber = 0;

    float arrowLength = 1.0f;
    float arrowHeadWidth = 0.1f;
    int coneResolution = 8;

    std::vector<aabb> selectBoxes;

    // True while this axis is actively dragging the parent transform.
    bool dragging = false;

    // Parent position at the moment dragging started.
    //
    // During drag, all movement is calculated relative to this stable origin.
    // This avoids feedback problems caused by the parent moving every frame.
    float3 dragStartParentPosition = float3(0.0f);

    // The offset of the initially grabbed point from the parent position,
    // measured along the axis direction.
    //
    // Example:
    // If the user clicked halfway down the X arrow, this stores that distance
    // so the grabbed point stays under the mouse instead of snapping the
    // parent origin to the mouse ray.
    float dragAxisOffset = 0.0f;

private:
    void beginDrag(UserInput* input) {
        Transform* parent = getParent();

        if (parent == nullptr) {
            return;
        }

        const float3 parentPosition = parent->getPosition();
        const float3 axisDirection = getAxisDirection();

        float axisDistance = 0.0f;

        // Find the point on the axis line that is closest to the mouse ray.
        //
        // We store the distance along the axis, not the world-space point,
        // because the transform will move during dragging.
        const bool foundPoint = closestPointOnAxisToRay(
            parentPosition,
            axisDirection,
            input->mouseRay,
            axisDistance
        );

        if (!foundPoint) {
            return;
        }

        dragStartParentPosition = parentPosition;
        dragAxisOffset = axisDistance;
        dragging = true;
    }

    void updateDrag(UserInput* input) {
        Transform* parent = getParent();

        if (parent == nullptr) {
            stopDragging();
            return;
        }

        const float3 axisDirection = getAxisDirection();

        float currentAxisDistance = 0.0f;

        // Use dragStartParentPosition as the axis origin.
        //
        // This gives us a stable drag coordinate system:
        // the axis line is the original parent position plus the axis direction.
        const bool foundPoint = closestPointOnAxisToRay(
            dragStartParentPosition,
            axisDirection,
            input->mouseRay,
            currentAxisDistance
        );

        if (!foundPoint) {
            return;
        }

        // Movement is the difference between:
        //
        // - where the mouse ray currently wants the grabbed point to be
        // - where the grabbed point was when the drag started
        //
        // This prevents snapping.
        const float movementAlongAxis =
            currentAxisDistance - dragAxisOffset;

        const float3 newParentPosition =
            dragStartParentPosition + axisDirection * movementAlongAxis;

        parent->setPosition(newParentPosition);
    }

    void stopDragging() {
        dragging = false;
        dragStartParentPosition = float3(0.0f);
        dragAxisOffset = 0.0f;
    }

    float3 getAxisDirection() {
        if (!parentOk()) {
            return float3::X;
        }

        const quaternion parentRotation = getParent()->getRotation();

        if (axisNumber == 0) {
            return float3::normalize(parentRotation * float3::X);
        }

        if (axisNumber == 1) {
            return float3::normalize(parentRotation * float3::Y);
        }

        return float3::normalize(parentRotation * float3::Z);
    }

    static bool closestPointOnAxisToRay(
        const float3& axisOrigin,
        const float3& axisDirection,
        const ray& mouseRay,
        float& axisDistance
    ) {
        if (ray::equal(mouseRay, ray::NullRay())) {
            return false;
        }

        const float3 axisDir = float3::normalize(axisDirection);
        const float3 rayDir = float3::normalize(mouseRay.dir);

        // Axis line:
        //
        //     A(s) = axisOrigin + axisDir * s
        //
        // Mouse ray:
        //
        //     R(t) = mouseRay.origin + rayDir * t
        //
        // We solve for the closest pair of points between these two lines.
        // The value we care about is s, because s is the distance along
        // the transform axis.
        const float3 betweenOrigins = axisOrigin - mouseRay.origin;

        const float a = float3::dot(axisDir, axisDir);
        const float b = float3::dot(axisDir, rayDir);
        const float c = float3::dot(rayDir, rayDir);
        const float d = float3::dot(axisDir, betweenOrigins);
        const float e = float3::dot(rayDir, betweenOrigins);

        const float denominator = a * c - b * b;
        const float epsilon = 0.00001f;

        // If the axis line and mouse ray are almost parallel, the closest
        // point is numerically unstable.
        //
        // In that case, fall back to projecting the mouse ray origin onto
        // the axis line.
        if (std::abs(denominator) < epsilon) {
            axisDistance = float3::dot(
                mouseRay.origin - axisOrigin,
                axisDir
            );

            return true;
        }

        float s = (b * e - c * d) / denominator;
        float t = (a * e - b * d) / denominator;

        // The mouse is a ray, not an infinite line.
        //
        // If the mathematically closest point would be behind the ray origin,
        // clamp to the ray origin and recompute the closest axis point.
        if (t < 0.0f) {
            t = 0.0f;

            const float3 rayPoint = mouseRay.origin;
            s = float3::dot(rayPoint - axisOrigin, axisDir);
        }

        axisDistance = s;

        return true;
    }
};