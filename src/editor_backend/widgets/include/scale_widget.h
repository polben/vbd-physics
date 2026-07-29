#pragma once


#include "base_interaction.h"
#include "base_widget.h"
#include <memory>

class ScaleWidget : public BaseWidget{

public:
    ScaleWidget(Transform* transform, int axisNumber, int precedence, FemData* initialData = nullptr);
    ~ScaleWidget();
    

    FemData GetPhysicsData() override;
    
public: // overrides
    std::vector<obb> GetOBBs() override;
    GraphicsData onGetRenderData(bool showBoundingBoxes) override;
    std::unique_ptr<BaseInteraction> createInteraction() override;
};