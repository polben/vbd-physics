#pragma once

#include "ray_utils.h"
#include "base_widget.h"
#include "user_input.h"

#include "transform.h"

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
        UserInput* input,
        const std::vector<std::unique_ptr<Transform>>& transforms
    ) {
        updateMouseClickState(input);

        // If the user moved while holding the mouse, this is now a drag.
        // Promote the pending widget to captured widget.
        if (
            input->leftMouseDown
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
        // input->leftMouseReleased and clean itself up.
        if (capturedWidget != nullptr) {
            BaseWidget* result = capturedWidget;

            if (input->leftMouseReleased) {
                capturedWidget = nullptr;
                pendingCaptureWidget = nullptr;
            }

            return { result };
        }

        if (ray::equal(input->mouseRay, ray::NullRay())) {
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

            if (input->leftMouseReleased) {
                pendingCaptureWidget = nullptr;
            }

            return { nullptr };
        }

        const bool clickReleasedWithoutMove =
            input->leftMouseReleased && !mouseMovedSincePress;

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
                if (input->leftMousePressed) {
                    pendingCaptureWidget = lastSelected;
                }

                return { lastSelected };
            }
        }

        // Otherwise select the best hit.
        lastSelected = hits[0].widget;

        if (input->leftMousePressed) {
            pendingCaptureWidget = lastSelected;
        }

        if (input->leftMouseReleased) {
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

    void updateMouseClickState(UserInput* input) {
        if (input->leftMousePressed) {
            mousePressPosition = input->mousePosition;
            mouseMovedSincePress = false;
        }

        if (input->leftMouseDown) {
            if (mousePositionMovedFromPress(input)) {
                mouseMovedSincePress = true;
            }
        }

        if (input->leftMouseReleased) {
            // Do not reset mouseMovedSincePress here.
            // The release-frame logic still needs to know whether this was
            // a click or a drag.
        }
    }

    bool mousePositionMovedFromPress(UserInput* input) const {
        return float3::length(input->mousePosition - mousePressPosition)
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
        UserInput* input,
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
        UserInput* input,
        float& closestDistance
    ) {
        std::vector<obb> widgetBounds = widget->onGetBoundingBoxes();

        bool hitAnything = false;
        closestDistance = std::numeric_limits<float>::max();

        for (const obb& box : widgetBounds) {
            float distance = 0.0f;

            float3 intersectionPoint;
            float3 intersectionPointNormal;
            if (RayUtils::IntersectsOBB(input->mouseRay, box, &intersectionPoint, &intersectionPointNormal)) {
                distance = float3::length(intersectionPoint - input->mouseRay.origin);
                hitAnything = true;
                closestDistance = std::min(closestDistance, distance);
            }
        }

        return hitAnything;
    }

};