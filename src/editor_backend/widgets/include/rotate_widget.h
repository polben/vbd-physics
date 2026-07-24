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

class RotateWidget : public BaseWidget {
public:
    explicit RotateWidget(Transform* parent, int axisNumber)
        : BaseWidget(parent)
    {
        parentedTransform = parent;

        if (axisNumber < 0 || axisNumber >= 3) {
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

        // Start rotation on the first press frame.
        if (input->leftMousePressed) {
            beginDrag(input);
        }

        // Continue rotating while held.
        //
        // This keeps working outside the widget bounds as long as your
        // WidgetSelector uses drag capture.
        if (dragging && input->leftMouseDown) {
            updateDrag(input);
        }

        // Stop rotation on release.
        if (input->leftMouseReleased) {
            stopDragging();
        }

        return 0;
    }

    int onInteract2D(UserInput* input) override {
        

        return 0;
    }

    std::vector<obb> onGetBoundingBoxes() override {
        std::vector<obb> bounds;

        if (!parentOk()) {
            return bounds;
        }

        const float3 center = getParent()->getPosition();
        const float3 axis = getAxisDirection();

        RingBasis basis = makeRingBasis(axis);

        // Instead of one big box around the entire ring, create one small
        // axis-aligned box per ring segment.
        //
        // This makes picking much tighter because the selector now traces
        // against boxes near the visible ring only.
        for (int i = 0; i < selectionSegments; i++) {
            const float t0 =
                static_cast<float>(i) / static_cast<float>(selectionSegments);

            const float t1 =
                static_cast<float>(i + 1) / static_cast<float>(selectionSegments);

            const float angle0 = t0 * twoPi();
            const float angle1 = t1 * twoPi();

            const float3 p0 = pointOnRing(
                center,
                basis,
                ringRadius,
                angle0
            );

            const float3 p1 = pointOnRing(
                center,
                basis,
                ringRadius,
                angle1
            );

            bounds.push_back(makeSegmentAABB(p0, p1, selectionPadding));
        }

        return bounds;
    }

    GraphicsData onGetRenderData(bool showBoundingBoxes) override {
        GraphicsData data;

        if (showBoundingBoxes) {
            std::vector<obb> bounds = onGetBoundingBoxes();

            for (obb& bound : bounds) {
                data.Add(Graphics::Box(
                    bound,
                    Colors::White
                ));
            }
        }

        if (!parentOk()) {
            return data;
        }

        const float3 center = getParent()->getPosition();
        const float3 axis = getAxisDirection();

        data.Add(makeRotationRing(
            center,
            axis,
            getAxisColor(),
            ringRadius,
            ringSegments
        ));

        return data;
    }

private:
    struct RingBasis {
        float3 normal;
        float3 tangent;
        float3 bitangent;
    };

private:
    Transform* parentedTransform = nullptr;

    // 0 = X, 1 = Y, 2 = Z
    int axisNumber = 0;

    float ringRadius = 1.25f;

    // Thickness of each small selection AABB.
    //
    // Increase this if the ring is too hard to pick.
    // Decrease it if selection still feels too broad.
    float selectionPadding = 0.08f;

    // Visual ring smoothness.
    int ringSegments = 96;

    // Selection ring smoothness.
    //
    // This can be lower than ringSegments if you want fewer bounding boxes,
    // but usually keeping it close to ringSegments gives nice picking.
    int selectionSegments = 64;

    bool dragging = false;

    // Stable values captured when the drag starts.
    float3 dragCenter = float3(0.0f);
    float3 dragAxis = float3::X;
    float3 dragStartVector = float3::X;

    quaternion dragStartRotation;

private:
    void beginDrag(UserInput* input) {
        Transform* parent = getParent();

        if (parent == nullptr) {
            return;
        }

        const float3 center = parent->getPosition();

        // Capture the axis direction at drag start.
        //
        // This avoids the axis changing while the parent is being rotated.
        const float3 axis = getAxisDirection();

        float3 hitPoint;

        const bool hitPlane = rayIntersectsPlane(
            input->mouseRay,
            center,
            axis,
            hitPoint
        );

        if (!hitPlane) {
            return;
        }

        float3 startVector = hitPoint - center;

        // Keep the vector inside the rotation plane.
        startVector = projectOntoPlane(startVector, axis);

        if (float3::length(startVector) < 0.00001f) {
            return;
        }

        dragCenter = center;
        dragAxis = axis;
        dragStartVector = float3::normalize(startVector);
        dragStartRotation = parent->getRotation();

        dragging = true;
    }

    void updateDrag(UserInput* input) {
        Transform* parent = getParent();

        if (parent == nullptr) {
            stopDragging();
            return;
        }

        float3 hitPoint;

        const bool hitPlane = rayIntersectsPlane(
            input->mouseRay,
            dragCenter,
            dragAxis,
            hitPoint
        );

        if (!hitPlane) {
            return;
        }

        float3 currentVector = hitPoint - dragCenter;
        currentVector = projectOntoPlane(currentVector, dragAxis);

        if (float3::length(currentVector) < 0.00001f) {
            return;
        }

        currentVector = float3::normalize(currentVector);

        const float angle = signedAngleOnPlane(
            dragStartVector,
            currentVector,
            dragAxis
        );

        const quaternion rotationDelta =
            quaternion::fromAxisAngle(dragAxis, angle);

        // World-space rotation around the axis captured at drag start.
        //
        // If your quaternion convention is opposite, swap this to:
        //
        //     dragStartRotation * rotationDelta
        //
        const quaternion newRotation =
            rotationDelta * dragStartRotation;

        parent->setRotation(newRotation);
    }

    void stopDragging() {
        dragging = false;

        dragCenter = float3(0.0f);
        dragAxis = float3::X;
        dragStartVector = float3::X;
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

    float3 getAxisColor() const {
        if (axisNumber == 0) {
            return Colors::Red;
        }

        if (axisNumber == 1) {
            return Colors::Green;
        }

        return Colors::Blue;
    }

private:
    static float twoPi() {
        return 6.28318530718f;
    }

    static RingBasis makeRingBasis(const float3& normal) {
        RingBasis basis;

        basis.normal = float3::normalize(normal);

        // Build two perpendicular vectors in the ring plane.
        //
        // We avoid using a helper axis that is almost parallel to the normal,
        // because that would produce a tiny cross product.
        if (std::abs(float3::dot(basis.normal, float3::Y)) < 0.95f) {
            basis.tangent =
                float3::normalize(float3::cross(basis.normal, float3::Y));
        } else {
            basis.tangent =
                float3::normalize(float3::cross(basis.normal, float3::X));
        }

        basis.bitangent =
            float3::normalize(float3::cross(basis.normal, basis.tangent));

        return basis;
    }

    static float3 pointOnRing(
        const float3& center,
        const RingBasis& basis,
        float radius,
        float angle
    ) {
        return center
            + basis.tangent * std::cos(angle) * radius
            + basis.bitangent * std::sin(angle) * radius;
    }

    static aabb makeSegmentAABB(
        const float3& p0,
        const float3& p1,
        float padding
    ) {
        float3 minPoint {
            std::min(p0.x, p1.x) - padding,
            std::min(p0.y, p1.y) - padding,
            std::min(p0.z, p1.z) - padding
        };

        float3 maxPoint {
            std::max(p0.x, p1.x) + padding,
            std::max(p0.y, p1.y) + padding,
            std::max(p0.z, p1.z) + padding
        };

        return aabb {
            minPoint,
            maxPoint
        };
    }

    static bool rayIntersectsPlane(
        const ray& r,
        const float3& planePoint,
        const float3& planeNormal,
        float3& hitPoint
    ) {
        const float epsilon = 0.00001f;

        const float3 normal = float3::normalize(planeNormal);

        const float denominator = float3::dot(r.dir, normal);

        // Ray is parallel to the rotation plane.
        if (std::abs(denominator) < epsilon) {
            return false;
        }

        const float t =
            float3::dot(planePoint - r.origin, normal) / denominator;

        // Plane is behind camera/ray origin.
        if (t < 0.0f) {
            return false;
        }

        hitPoint = r.origin + r.dir * t;

        return true;
    }

    static float3 projectOntoPlane(
        const float3& value,
        const float3& planeNormal
    ) {
        const float3 normal = float3::normalize(planeNormal);

        return value - normal * float3::dot(value, normal);
    }

    static float signedAngleOnPlane(
        const float3& from,
        const float3& to,
        const float3& planeNormal
    ) {
        const float3 normal = float3::normalize(planeNormal);

        const float3 fromNormalize = float3::normalize(from);
        const float3 toNormalize = float3::normalize(to);

        const float dotValue = std::clamp(
            float3::dot(fromNormalize, toNormalize),
            -1.0f,
            1.0f
        );

        const float unsignedAngle = std::acos(dotValue);

        const float3 crossValue =
            float3::cross(fromNormalize, toNormalize);

        const float sign =
            float3::dot(crossValue, normal) >= 0.0f
                ? 1.0f
                : -1.0f;

        return unsignedAngle * sign;
    }

    static GraphicsData makeRotationRing(
        const float3& center,
        const float3& normal,
        const float3& color,
        float radius,
        int segments
    ) {
        GraphicsData data;

        const RingBasis basis = makeRingBasis(normal);

        for (int i = 0; i < segments; i++) {
            const float t0 =
                static_cast<float>(i) / static_cast<float>(segments);

            const float t1 =
                static_cast<float>(i + 1) / static_cast<float>(segments);

            const float angle0 = t0 * twoPi();
            const float angle1 = t1 * twoPi();

            const float3 p0 = pointOnRing(
                center,
                basis,
                radius,
                angle0
            );

            const float3 p1 = pointOnRing(
                center,
                basis,
                radius,
                angle1
            );

            
            data.addLine(p0, p1, color);
        }

        return data;
    }
};