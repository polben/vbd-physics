#pragma once

#include "camera.h"
#include "line_utils.h"
#include "scalars_math.h"
#include "transform.h"

#include <vector>
#include <memory>
#include "input.h"

#include "widget/widget_utils/widget_selector.h"

class Editor {

public:
    Editor();

    GraphicsData getDrawData(Input& input);
    void update(Input& input, Camera* camera);

    void castRay(ray r);
    
private:
    std::vector<std::unique_ptr<Transform>> transforms;
    WidgetSelector selector;

    bool showWidgetBoundingBoxes = false;
};