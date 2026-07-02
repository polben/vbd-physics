#pragma once

#include "base_widget.h"
#include "color_utils.h"
#include "line_utils.h"
#include "transform.h"
#include "input.h"

#include <vector>
#include <cmath>
#include <algorithm>
#include <limits>

class GridWidget : public BaseWidget {
public:
    explicit GridWidget(Transform* parent)
        : BaseWidget(parent)
    {
    }

    int onInteract(Input& input) override {
        if (!parentOk()) {
            stopDragging();
            return -1;
        }

        if (ray::equal(input.mouseRay, ray::NullRay())) {
            stopDragging();
            return -1;
        }

        // Start dragging exactly once, on the first frame of the mouse press.
        if (input.leftMousePressed) {
            beginDrag(input);
        }

        // Continue dragging while the mouse is held.
        //
        // WidgetSelector should keep this widget captured during dragging,
        // even if the mouse ray leaves the current AABB.
        if (dragging && input.leftMouseDown) {
            updateDrag(input);
        }

        // Stop dragging on release.
        if (input.leftMouseReleased) {
            stopDragging();
        }

        return 0;
    }

    std::vector<aabb> onGetBoundingBoxes() override {
        if (!parentOk()) {
            return {};
        }

        return {
            getWorldBounds()
        };
    }

    LineUtils::LineData onGetRenderData(bool showBoundingBoxes) override {
        LineUtils::LineData data;

        if (!parentOk()) {
            return data;
        }

        const aabb worldBounds = getWorldBounds();

        // Current editable AABB.
        data += LineUtils::boundingBox(
            worldBounds.min,
            worldBounds.max,
            Colors::White
        );

        // Optional selector/debug bounding box.
        if (showBoundingBoxes) {
            data += LineUtils::boundingBox(
                worldBounds.min,
                worldBounds.max,
                Colors::Yellow
            );
        }

        // Drag visualization:
        //
        // Blue   = bounds at drag start
        // Yellow = selected wall + normal arrow
        // Green  = actual movement along the wall normal
        if (dragging && activeWall != Wall::None) {
            data += LineUtils::boundingBox(
                dragStartWorldBounds.min,
                dragStartWorldBounds.max,
                Colors::Blue
            );

            data += makeWallHighlight(
                worldBounds,
                activeWall,
                Colors::Yellow
            );

            data += makeWallNormalArrow(
                worldBounds,
                activeWall
            );

            data += makeDragLine();
        }

        return data;
    }

    aabb getLocalBounds() const {
        return localBounds;
    }

    void setLocalBounds(const aabb& bounds) {
        localBounds = sanitizeBounds(bounds);
    }

    aabb getWorldBoundsPublic() const {
        return getWorldBounds();
    }

private:
    enum class Wall {
        None,
        MinX,
        MaxX,
        MinY,
        MaxY,
        MinZ,
        MaxZ
    };

    struct RayAabbHit {
        float distance = 0.0f;
        Wall wall = Wall::None;
    };

private:
    // Editable grid bounds in local space.
    //
    // This implementation assumes the parent transform translates the grid.
    // It does not rotate the AABB with the parent.
    //
    // For rotated support, convert the mouse ray into grid-local space,
    // do all ray/AABB/drag math there, then convert debug lines back to world.
    aabb localBounds {
        float3(-0.5f, -0.5f, -0.5f),
        float3( 0.5f,  0.5f,  0.5f)
    };

    float minBoxSize = 0.05f;

    bool dragging = false;
    Wall activeWall = Wall::None;

    // Bounds at the moment dragging started.
    //
    // Dragging is always calculated relative to this stable box.
    // This prevents feedback from the box changing every frame.
    aabb dragStartWorldBounds {
        float3(0.0f),
        float3(0.0f)
    };

    // The actual world-space point where the mouse ray first hit the AABB.
    //
    // The drag line is:
    //
    //     dragStartHitPoint + wallNormal * s
    //
    // where s is the signed movement along the wall normal.
    float3 dragStartHitPoint = float3(0.0f);
    float3 currentDragHitPoint = float3(0.0f);

    // Distance along the wall-normal line at drag start.
    //
    // Usually zero, because the line starts at dragStartHitPoint.
    // Kept explicit to match the AxisWidget drag style.
    float dragNormalOffset = 0.0f;

    float normalArrowLength = 0.35f;
    float normalArrowHeadWidth = 0.05f;
    int normalArrowResolution = 8;

private:
    aabb getWorldBounds() const {
        const float3 parentPosition = getParent()->getPosition();

        return aabb {
            localBounds.min + parentPosition,
            localBounds.max + parentPosition
        };
    }

    void setWorldBounds(const aabb& worldBounds) {
        const float3 parentPosition = getParent()->getPosition();

        localBounds.min = worldBounds.min - parentPosition;
        localBounds.max = worldBounds.max - parentPosition;

        localBounds = sanitizeBounds(localBounds);
    }

    void beginDrag(Input& input) {
        const aabb worldBounds = getWorldBounds();

        RayAabbHit hit;

        if (!rayIntersectsAabbWithWall(
            input.mouseRay,
            worldBounds,
            hit
        )) {
            return;
        }

        if (hit.wall == Wall::None) {
            return;
        }

        const float3 normal =
            getWallNormal(hit.wall);

        // Use the actual AABB hit point as the anchor of the drag normal.
        //
        // Unlike the previous plane-intersection method, this allows motion
        // both outward and inward because later frames are projected onto
        // the wall-normal line, not onto the original wall plane.
        const float3 hitPoint =
            input.mouseRay.origin + input.mouseRay.dir * hit.distance;

        float initialNormalDistance = 0.0f;

        const bool foundInitialDistance =
            closestPointOnLineToRay(
                hitPoint,
                normal,
                input.mouseRay,
                initialNormalDistance
            );

        if (!foundInitialDistance) {
            return;
        }

        activeWall = hit.wall;
        dragStartWorldBounds = worldBounds;

        dragStartHitPoint = hitPoint;
        currentDragHitPoint = hitPoint;

        dragNormalOffset = initialNormalDistance;

        dragging = true;
    }

    void updateDrag(Input& input) {
        if (activeWall == Wall::None) {
            return;
        }

        const float3 normal =
            getWallNormal(activeWall);

        float currentNormalDistance = 0.0f;

        const bool foundPoint =
            closestPointOnLineToRay(
                dragStartHitPoint,
                normal,
                input.mouseRay,
                currentNormalDistance
            );

        if (!foundPoint) {
            return;
        }

        const float movementAlongNormal =
            currentNormalDistance - dragNormalOffset;

        currentDragHitPoint =
            dragStartHitPoint + normal * movementAlongNormal;

        aabb newWorldBounds = dragStartWorldBounds;

        applyWallMovement(
            newWorldBounds,
            activeWall,
            movementAlongNormal
        );

        setWorldBounds(newWorldBounds);
    }

    void stopDragging() {
        dragging = false;
        activeWall = Wall::None;

        dragStartWorldBounds = aabb {
            float3(0.0f),
            float3(0.0f)
        };

        dragStartHitPoint = float3(0.0f);
        currentDragHitPoint = float3(0.0f);

        dragNormalOffset = 0.0f;
    }

private:
    static aabb sanitizeBounds(const aabb& bounds) {
        aabb result = bounds;

        if (result.min.x > result.max.x) {
            std::swap(result.min.x, result.max.x);
        }

        if (result.min.y > result.max.y) {
            std::swap(result.min.y, result.max.y);
        }

        if (result.min.z > result.max.z) {
            std::swap(result.min.z, result.max.z);
        }

        return result;
    }

    void applyWallMovement(
        aabb& bounds,
        Wall wall,
        float movementAlongNormal
    ) const {
        switch (wall) {
            case Wall::MinX:
                bounds.min.x -= movementAlongNormal;
                bounds.min.x = std::min(
                    bounds.min.x,
                    bounds.max.x - minBoxSize
                );
                break;

            case Wall::MaxX:
                bounds.max.x += movementAlongNormal;
                bounds.max.x = std::max(
                    bounds.max.x,
                    bounds.min.x + minBoxSize
                );
                break;

            case Wall::MinY:
                bounds.min.y -= movementAlongNormal;
                bounds.min.y = std::min(
                    bounds.min.y,
                    bounds.max.y - minBoxSize
                );
                break;

            case Wall::MaxY:
                bounds.max.y += movementAlongNormal;
                bounds.max.y = std::max(
                    bounds.max.y,
                    bounds.min.y + minBoxSize
                );
                break;

            case Wall::MinZ:
                bounds.min.z -= movementAlongNormal;
                bounds.min.z = std::min(
                    bounds.min.z,
                    bounds.max.z - minBoxSize
                );
                break;

            case Wall::MaxZ:
                bounds.max.z += movementAlongNormal;
                bounds.max.z = std::max(
                    bounds.max.z,
                    bounds.min.z + minBoxSize
                );
                break;

            default:
                break;
        }
    }

    static float3 getWallNormal(Wall wall) {
        switch (wall) {
            case Wall::MinX:
                return float3(-1.0f, 0.0f, 0.0f);

            case Wall::MaxX:
                return float3(1.0f, 0.0f, 0.0f);

            case Wall::MinY:
                return float3(0.0f, -1.0f, 0.0f);

            case Wall::MaxY:
                return float3(0.0f, 1.0f, 0.0f);

            case Wall::MinZ:
                return float3(0.0f, 0.0f, -1.0f);

            case Wall::MaxZ:
                return float3(0.0f, 0.0f, 1.0f);

            default:
                return float3(0.0f);
        }
    }

    static float3 getWallPoint(
        const aabb& bounds,
        Wall wall
    ) {
        const float3 center =
            (bounds.min + bounds.max) * 0.5f;

        switch (wall) {
            case Wall::MinX:
                return float3(bounds.min.x, center.y, center.z);

            case Wall::MaxX:
                return float3(bounds.max.x, center.y, center.z);

            case Wall::MinY:
                return float3(center.x, bounds.min.y, center.z);

            case Wall::MaxY:
                return float3(center.x, bounds.max.y, center.z);

            case Wall::MinZ:
                return float3(center.x, center.y, bounds.min.z);

            case Wall::MaxZ:
                return float3(center.x, center.y, bounds.max.z);

            default:
                return center;
        }
    }

    static float3 getWallCenter(
        const aabb& bounds,
        Wall wall
    ) {
        return getWallPoint(bounds, wall);
    }

private:
    static bool rayIntersectsAabbWithWall(
        const ray& r,
        const aabb& bounds,
        RayAabbHit& hit
    ) {
        float tMin = 0.0f;
        float tMax = std::numeric_limits<float>::max();

        Wall enteredWall = Wall::None;
        Wall exitedWall = Wall::None;

        const float epsilon = 0.00001f;

        for (int axis = 0; axis < 3; axis++) {
            const float origin =
                getComponent(r.origin, axis);

            const float direction =
                getComponent(r.dir, axis);

            const float minValue =
                getComponent(bounds.min, axis);

            const float maxValue =
                getComponent(bounds.max, axis);

            if (std::abs(direction) < epsilon) {
                if (origin < minValue || origin > maxValue) {
                    return false;
                }

                continue;
            }

            const float inverseDirection =
                1.0f / direction;

            float t1 =
                (minValue - origin) * inverseDirection;

            float t2 =
                (maxValue - origin) * inverseDirection;

            Wall wall1 =
                getMinWallForAxis(axis);

            Wall wall2 =
                getMaxWallForAxis(axis);

            if (t1 > t2) {
                std::swap(t1, t2);
                std::swap(wall1, wall2);
            }

            if (t1 > tMin) {
                tMin = t1;
                enteredWall = wall1;
            }

            if (t2 < tMax) {
                tMax = t2;
                exitedWall = wall2;
            }

            if (tMin > tMax) {
                return false;
            }
        }

        // If the ray starts outside the box, use the entry wall.
        if (enteredWall != Wall::None) {
            hit.distance = tMin;
            hit.wall = enteredWall;
            return true;
        }

        // If the ray starts inside the box, there is no entry wall.
        // In that case, use the exit wall.
        if (exitedWall != Wall::None) {
            hit.distance = tMax;
            hit.wall = exitedWall;
            return true;
        }

        return false;
    }

    static bool closestPointOnLineToRay(
        const float3& lineOrigin,
        const float3& lineDirection,
        const ray& mouseRay,
        float& lineDistance
    ) {
        if (ray::equal(mouseRay, ray::NullRay())) {
            return false;
        }

        const float3 lineDir =
            float3::normalize(lineDirection);

        const float3 rayDir =
            float3::normalize(mouseRay.dir);

        // Line:
        //
        //     L(s) = lineOrigin + lineDir * s
        //
        // Mouse ray:
        //
        //     R(t) = mouseRay.origin + rayDir * t
        //
        // We solve for the closest pair of points.
        // The value we care about is s.
        const float3 betweenOrigins =
            lineOrigin - mouseRay.origin;

        const float a =
            float3::dot(lineDir, lineDir);

        const float b =
            float3::dot(lineDir, rayDir);

        const float c =
            float3::dot(rayDir, rayDir);

        const float d =
            float3::dot(lineDir, betweenOrigins);

        const float e =
            float3::dot(rayDir, betweenOrigins);

        const float denominator =
            a * c - b * b;

        const float epsilon = 0.00001f;

        if (std::abs(denominator) < epsilon) {
            lineDistance = float3::dot(
                mouseRay.origin - lineOrigin,
                lineDir
            );

            return true;
        }

        float s =
            (b * e - c * d) / denominator;

        float t =
            (a * e - b * d) / denominator;

        // The mouse is a ray, not an infinite line.
        if (t < 0.0f) {
            t = 0.0f;

            const float3 rayPoint =
                mouseRay.origin;

            s = float3::dot(
                rayPoint - lineOrigin,
                lineDir
            );
        }

        lineDistance = s;

        return true;
    }

    static float getComponent(
        const float3& value,
        int axis
    ) {
        if (axis == 0) {
            return value.x;
        }

        if (axis == 1) {
            return value.y;
        }

        return value.z;
    }

    static Wall getMinWallForAxis(int axis) {
        if (axis == 0) {
            return Wall::MinX;
        }

        if (axis == 1) {
            return Wall::MinY;
        }

        return Wall::MinZ;
    }

    static Wall getMaxWallForAxis(int axis) {
        if (axis == 0) {
            return Wall::MaxX;
        }

        if (axis == 1) {
            return Wall::MaxY;
        }

        return Wall::MaxZ;
    }

private:
    LineUtils::LineData makeWallHighlight(
        const aabb& bounds,
        Wall wall,
        const float3& color
    ) const {
        LineUtils::LineData data;

        const float3 min = bounds.min;
        const float3 max = bounds.max;

        float3 a;
        float3 b;
        float3 c;
        float3 d;

        switch (wall) {
            case Wall::MinX:
                a = float3(min.x, min.y, min.z);
                b = float3(min.x, max.y, min.z);
                c = float3(min.x, max.y, max.z);
                d = float3(min.x, min.y, max.z);
                break;

            case Wall::MaxX:
                a = float3(max.x, min.y, min.z);
                b = float3(max.x, max.y, min.z);
                c = float3(max.x, max.y, max.z);
                d = float3(max.x, min.y, max.z);
                break;

            case Wall::MinY:
                a = float3(min.x, min.y, min.z);
                b = float3(max.x, min.y, min.z);
                c = float3(max.x, min.y, max.z);
                d = float3(min.x, min.y, max.z);
                break;

            case Wall::MaxY:
                a = float3(min.x, max.y, min.z);
                b = float3(max.x, max.y, min.z);
                c = float3(max.x, max.y, max.z);
                d = float3(min.x, max.y, max.z);
                break;

            case Wall::MinZ:
                a = float3(min.x, min.y, min.z);
                b = float3(max.x, min.y, min.z);
                c = float3(max.x, max.y, min.z);
                d = float3(min.x, max.y, min.z);
                break;

            case Wall::MaxZ:
                a = float3(min.x, min.y, max.z);
                b = float3(max.x, min.y, max.z);
                c = float3(max.x, max.y, max.z);
                d = float3(min.x, max.y, max.z);
                break;

            default:
                return data;
        }

        addLine(data, a, b, color);
        addLine(data, b, c, color);
        addLine(data, c, d, color);
        addLine(data, d, a, color);

        // Diagonals make the selected wall easier to see.
        addLine(data, a, c, color);
        addLine(data, b, d, color);

        return data;
    }

    LineUtils::LineData makeWallNormalArrow(
        const aabb& bounds,
        Wall wall
    ) const {
        const float3 normal =
            getWallNormal(wall);

        const float3 wallCenter =
            getWallCenter(bounds, wall);

        return LineUtils::Arrow(
            normal,
            wallCenter,
            Colors::Yellow,
            normalArrowLength,
            normalArrowHeadWidth,
            normalArrowResolution
        );
    }

    LineUtils::LineData makeDragLine() const {
        LineUtils::LineData data;

        addLine(
            data,
            dragStartHitPoint,
            currentDragHitPoint,
            Colors::Green
        );

        return data;
    }

    static void addLine(
        LineUtils::LineData& data,
        const float3& start,
        const float3& end,
        const float3& color
    ) {
        data.positions.push_back(start);
        data.positions.push_back(end);

        data.colors.push_back(color);
        data.colors.push_back(color);
    }
};