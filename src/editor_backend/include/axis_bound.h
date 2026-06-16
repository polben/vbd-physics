#pragma once

#include "bounding_box.h"

#include "scalars_math.h"
#include "transform.h"

#include <algorithm>
#include <cmath>

class AxisBound : public BoundingBox {
public:

    AxisBound(int axisNumber) {
        this->axisNumber = axisNumber;

        switch (axisNumber) {
            case 0:
                initialAxis = float3::X;
                axisColor = float3(1.0f, 0.0f, 0.0f);
                break;

            case 1:
                initialAxis = float3::Y;
                axisColor = float3(0.0f, 1.0f, 0.0f);
                break;

            case 2:
                initialAxis = float3::Z;
                axisColor = float3(0.0f, 0.0f, 1.0f);
                break;

            default:
                initialAxis = float3(1.0f, 1.0f, 1.0f);
                axisColor = float3(1.0f, 1.0f, 1.0f);
                break;
        }
    }

    void input(Transform* transform, Input& input) override {
        Transform& t = *transform;

        const quaternion transformRotation = t.getRotation();

        const float3 axisDirection =
            float3::normalizeSafe(
                quaternion::rotate(transformRotation, initialAxis)
            );

        const float3 position = t.getPosition();

        updateBound(position, axisDirection);

        const bool hovered =
            rayIntersectsAABB(input.mouseRay, bound);

        if (!input.leftMouseDown) {
            dragging = false;
            return;
        }

        if (hovered) {
            dragging = true;
        }

        if (!dragging) {
            return;
        }

        const float deltaAmount =
            getAxisMouseDelta(input, axisDirection);

        const float3 update =
            axisDirection * deltaAmount * dragSpeed;

        t.updatePosition(update);
    }

private:

    float getAxisMouseDelta(
        const Input& input,
        const float3& axisDirection
    ) const {
        const float mouseDX = input.mouseDelta.x;
        const float mouseDY = input.mouseDelta.y;

        const float mouseDeltaLength =
            std::sqrt(mouseDX * mouseDX + mouseDY * mouseDY);

        if (mouseDeltaLength < 0.00001f) {
            return 0.0f;
        }

        if (ray::equal(input.mouseRay, ray::NullRay())) {
            return 0.0f;
        }

        /*
            Project the 3D axis direction onto the camera/view plane.

            input.mouseRay.dir is used as the approximate view direction.
            Removing the view-facing part gives us the visible 2D direction
            of the axis on screen.
        */
        const float3 viewDirection =
            float3::normalizeSafe(input.mouseRay.dir);

        const float axisIntoView =
            float3::dot(axisDirection, viewDirection);

        const float3 axisOnViewPlane =
            axisDirection - viewDirection * axisIntoView;

        const float axisOnViewPlaneLength =
            float3::length(axisOnViewPlane);

        if (axisOnViewPlaneLength < 0.00001f) {
            return 0.0f;
        }

        const float3 screenAxis3 =
            axisOnViewPlane / axisOnViewPlaneLength;

        /*
            Convert the projected 3D direction into a 2D mouse direction.

            This is an approximation. It works best while the camera is not
            heavily rolled. If dragging feels inverted for one axis, flip the
            sign of screenAxisX or screenAxisY.
        */
        float screenAxisX = screenAxis3.x;
        float screenAxisY = -screenAxis3.y;

        const float screenAxisLength =
            std::sqrt(screenAxisX * screenAxisX + screenAxisY * screenAxisY);

        if (screenAxisLength < 0.00001f) {
            return 0.0f;
        }

        screenAxisX /= screenAxisLength;
        screenAxisY /= screenAxisLength;

        const float mouseDirX = mouseDX / mouseDeltaLength;
        const float mouseDirY = mouseDY / mouseDeltaLength;

        const float alignment =
            mouseDirX * screenAxisX + mouseDirY * screenAxisY;

        /*
            Positive when mouse moves along the axis direction.
            Negative when mouse moves opposite the axis direction.
            Near zero when mouse moves perpendicular to the axis direction.
        */
        return mouseDeltaLength * alignment;
    }

    void updateBound(
        const float3& position,
        const float3& axisDirection
    ) {
        const float3 start = position;
        const float3 end = position + axisDirection * axisLength;

        const float3 minPoint(
            std::min(start.x, end.x),
            std::min(start.y, end.y),
            std::min(start.z, end.z)
        );

        const float3 maxPoint(
            std::max(start.x, end.x),
            std::max(start.y, end.y),
            std::max(start.z, end.z)
        );

        const float3 padding(boundThickness);

        bound = aabb(
            minPoint - padding,
            maxPoint + padding
        );
    }

    bool rayIntersectsAABB(
        const ray& r,
        const aabb& box
    ) const {
        if (ray::equal(r, ray::NullRay())) {
            return false;
        }

        float tMin = 0.0f;
        float tMax = 100000.0f;

        return axisTest(r.origin.x, r.dir.x, box.min.x, box.max.x, tMin, tMax)
            && axisTest(r.origin.y, r.dir.y, box.min.y, box.max.y, tMin, tMax)
            && axisTest(r.origin.z, r.dir.z, box.min.z, box.max.z, tMin, tMax);
    }

    bool axisTest(
        float rayOrigin,
        float rayDirection,
        float boxMin,
        float boxMax,
        float& tMin,
        float& tMax
    ) const {
        const float epsilon = 0.00001f;

        if (std::abs(rayDirection) < epsilon) {
            return rayOrigin >= boxMin && rayOrigin <= boxMax;
        }

        const float invDirection = 1.0f / rayDirection;

        float t1 = (boxMin - rayOrigin) * invDirection;
        float t2 = (boxMax - rayOrigin) * invDirection;

        if (t1 > t2) {
            std::swap(t1, t2);
        }

        tMin = std::max(tMin, t1);
        tMax = std::min(tMax, t2);

        return tMin <= tMax;
    }

private:
    int axisNumber = 0;

    float3 initialAxis = float3::X;
    float3 axisColor = float3::One;

    bool dragging = false;

    float axisLength = 1.0f;
    float boundThickness = 0.08f;

    // Lower than before because this now uses full mouse delta magnitude,
    // not only input.mouseDelta.x.
    float dragSpeed = 0.005f;
};