#pragma once


#include "base_widget.h"

class ScaleWidget : public BaseWidget{

public:
    ScaleWidget(Transform* transform, int axisNumber, FemData* initialData = nullptr);
    ~ScaleWidget();
    

    FemData GetPhysicsData() override;
    
public: // overrides
    std::vector<obb> onGetBoundingBoxes() override;
    int onInteract(UserInput* input) override;
    GraphicsData onGetRenderData(bool showBoundingBoxes) override;
    int onInteract2D(UserInput* input) override {
        

        return 0;
    }

};