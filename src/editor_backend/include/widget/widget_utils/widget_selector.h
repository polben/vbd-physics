#pragma once

#include "widget/widgets/base_widget.h"
#include "editor/input.h"

#include "editor/transform.h"

#include <memory>
#include <vector>
#include <cmath>
#include <algorithm>
#include <limits>

class WidgetSelector {
private:
    // Last widget chosen by normal ray tracing.
    BaseWidget* lastSelected = nullptr;

    // Widget that is actively captured during a drag.
    //
    // Once this is set, the widget keeps receiving input even if the mouse
    // ray leaves its bounding box.
    BaseWidget* capturedWidget = nullptr;

    // Widget that was under the mouse when the press began.
    //
    // This is only promoted to capturedWidget once the mouse actually moves.
    // That keeps click-through cycling working for simple clicks.
    BaseWidget* pendingCaptureWidget = nullptr;

    // Mouse position where the current press started.
    float3 mousePressPosition = float3(0.0f);

    // True once mouse movement exceeds pixelRadius during a press.
    bool mouseMovedSincePress = false;

    int pixelRadius = 5;

public:
    WidgetSelector() = default;

    std::vector<BaseWidget*> trace(
        Input& input,
        const std::vector<std::unique_ptr<Transform>>& transforms
    ) {
        updateMouseClickState(input);

        // If the user moved while holding the mouse, this is now a drag.
        // Promote the pending widget to captured widget.
        if (
            input.leftMouseDown
            && mouseMovedSincePress
            && capturedWidget == nullptr
            && pendingCaptureWidget != nullptr
        ) {
            capturedWidget = pendingCaptureWidget;
        }

        // Active drag capture.
        //
        // While dragging, keep returning the captured widget.
        // On the release frame, still return it once so it can receive
        // input.leftMouseReleased and clean itself up.
        if (capturedWidget != nullptr) {
            BaseWidget* result = capturedWidget;

            if (input.leftMouseReleased) {
                capturedWidget = nullptr;
                pendingCaptureWidget = nullptr;
            }

            return { result };
        }

        if (ray::equal(input.mouseRay, ray::NullRay())) {
            clearSelection();
            return { nullptr };
        }

        if (transforms.empty()) {
            clearSelection();
            return { nullptr };
        }

        std::vector<BaseWidget*> widgets = collectWidgets(transforms);
        std::vector<WidgetHit> hits = traceAllWidgets(input, widgets);

        sortHits(hits);

        if (hits.empty()) {
            lastSelected = nullptr;

            if (input.leftMouseReleased) {
                pendingCaptureWidget = nullptr;
            }

            return { nullptr };
        }

        const bool clickReleasedWithoutMove =
            input.leftMouseReleased && !mouseMovedSincePress;

        // Click-through rule:
        //
        // This now works again because we do not fully capture a widget
        // until the mouse has actually moved.
        if (clickReleasedWithoutMove && lastSelected != nullptr) {
            int selectedHitIndex = findHitIndex(hits, lastSelected);

            if (selectedHitIndex != -1) {
                if (hits.size() > 1) {
                    const int nextIndex =
                        (selectedHitIndex + 1) % static_cast<int>(hits.size());

                    lastSelected = hits[nextIndex].widget;
                    pendingCaptureWidget = nullptr;

                    return { lastSelected };
                }

                pendingCaptureWidget = nullptr;

                return { lastSelected };
            }
        }

        // Sticky rule:
        //
        // If the ray still intersects the last selected widget, keep it.
        if (lastSelected != nullptr) {
            int selectedHitIndex = findHitIndex(hits, lastSelected);

            if (selectedHitIndex != -1) {
                if (input.leftMousePressed) {
                    pendingCaptureWidget = lastSelected;
                }

                return { lastSelected };
            }
        }

        // Otherwise select the best hit.
        lastSelected = hits[0].widget;

        if (input.leftMousePressed) {
            pendingCaptureWidget = lastSelected;
        }

        if (input.leftMouseReleased) {
            pendingCaptureWidget = nullptr;
        }

        return { lastSelected };
    }

private:
    struct WidgetHit {
        BaseWidget* widget = nullptr;
        float distance = 0.0f;
        int hierarchyIndex = 0;
    };

    void updateMouseClickState(Input& input) {
        if (input.leftMousePressed) {
            mousePressPosition = input.mousePosition;
            mouseMovedSincePress = false;
        }

        if (input.leftMouseDown) {
            if (mousePositionMovedFromPress(input)) {
                mouseMovedSincePress = true;
            }
        }

        if (input.leftMouseReleased) {
            // Do not reset mouseMovedSincePress here.
            // The release-frame logic still needs to know whether this was
            // a click or a drag.
        }
    }

    bool mousePositionMovedFromPress(Input& input) const {
        return float3::length(input.mousePosition - mousePressPosition)
            > static_cast<float>(pixelRadius);
    }

    void clearSelection() {
        lastSelected = nullptr;
        capturedWidget = nullptr;
        pendingCaptureWidget = nullptr;

        mousePressPosition = float3(0.0f);
        mouseMovedSincePress = false;
    }

    std::vector<BaseWidget*> collectWidgets(
        const std::vector<std::unique_ptr<Transform>>& transforms
    ) {
        std::vector<BaseWidget*> result;

        for (const std::unique_ptr<Transform>& transform : transforms) {
            if (!transform) {
                continue;
            }

            for (const std::unique_ptr<BaseWidget>& widget : transform->getWidgets()) {
                if (widget) {
                    result.push_back(widget.get());
                }
            }
        }

        return result;
    }

    std::vector<WidgetHit> traceAllWidgets(
        Input& input,
        const std::vector<BaseWidget*>& widgets
    ) {
        std::vector<WidgetHit> hits;

        for (int i = 0; i < static_cast<int>(widgets.size()); i++) {
            BaseWidget* widget = widgets[i];

            if (widget == nullptr) {
                continue;
            }

            float distance = 0.0f;

            if (intersectsWidget(widget, input, distance)) {
                hits.push_back({
                    widget,
                    distance,
                    i
                });
            }
        }

        return hits;
    }

    void sortHits(std::vector<WidgetHit>& hits) {
        std::sort(
            hits.begin(),
            hits.end(),
            [](const WidgetHit& a, const WidgetHit& b) {
                const float epsilon = 0.0001f;

                if (std::abs(a.distance - b.distance) > epsilon) {
                    return a.distance < b.distance;
                }

                return a.hierarchyIndex < b.hierarchyIndex;
            }
        );
    }

    int findHitIndex(
        const std::vector<WidgetHit>& hits,
        BaseWidget* widget
    ) {
        for (int i = 0; i < static_cast<int>(hits.size()); i++) {
            if (hits[i].widget == widget) {
                return i;
            }
        }

        return -1;
    }

    bool intersectsWidget(
        BaseWidget* widget,
        Input& input,
        float& closestDistance
    ) {
        std::vector<aabb> widgetBounds = widget->onGetBoundingBoxes();

        bool hitAnything = false;
        closestDistance = std::numeric_limits<float>::max();

        for (const aabb& box : widgetBounds) {
            float distance = 0.0f;

            if (rayIntersectsAABB(input.mouseRay, box, distance)) {
                hitAnything = true;
                closestDistance = std::min(closestDistance, distance);
            }
        }

        return hitAnything;
    }


public:

    
    static bool rayIntersectsAABB(
        const ray& r,
        const aabb& box,
        float& distance
    ) {
        if (ray::equal(r, ray::NullRay())) {
            return false;
        }

        float tMin = 0.0f;
        float tMax = 100000.0f;

        const bool hit =
            axisTest(r.origin.x, r.dir.x, box.min.x, box.max.x, tMin, tMax)
            && axisTest(r.origin.y, r.dir.y, box.min.y, box.max.y, tMin, tMax)
            && axisTest(r.origin.z, r.dir.z, box.min.z, box.max.z, tMin, tMax);

        if (!hit) {
            return false;
        }

        distance = tMin;

        return true;
    }

private:
    static bool axisTest(
        float rayOrigin,
        float rayDirection,
        float boxMin,
        float boxMax,
        float& tMin,
        float& tMax
    ) {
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
};