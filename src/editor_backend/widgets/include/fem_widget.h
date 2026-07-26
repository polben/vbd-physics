#pragma once

#include "fem/fem_data.h"
#include "graphics_data.h"
#include "base_widget.h"

#include <memory>
#include <vector>


class FemInteraction;


class FemWidget : public BaseWidget{



public:
    FemWidget(Transform* transform, int precedence, FemData* initialData = nullptr);
    // ~FemWidget() = default;, wont compile
    ~FemWidget();
    

    void SetData(const FemData& newData);
    FemData GetPhysicsData() override;
    
public: // overrides
    std::vector<obb> onGetBoundingBoxes() override;
    int onInteract(UserInput* input) override;
    GraphicsData onGetRenderData(bool showBoundingBoxes) override;
    

protected:


private:

    std::unique_ptr<FemInteraction> femInteraction;
    FemData data;

};