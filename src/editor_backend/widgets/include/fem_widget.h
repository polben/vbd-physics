#pragma once

#include "fem/fem_data.h"
#include "graphics_data.h"
#include "base_widget.h"

#include <memory>
#include <vector>


class FemInteraction;


class FemWidget : public BaseWidget{



public:
    FemWidget(Transform* transform, FemData* initialData = nullptr);
    // ~FemWidget() = default;, wont compile
    ~FemWidget();
    

    void SetData(const FemData& newData);
    FemData GetPhysicsData() override;
    
public: // overrides
    std::vector<obb> onGetBoundingBoxes() override;
    int onInteract(UserInput* input) override;
    GraphicsData onGetRenderData(bool showBoundingBoxes) override;
    
    int onInteract2D(UserInput* input) override {
        

        return 0;
    }

protected:


private:

    std::unique_ptr<FemInteraction> femInteraction;
    FemData data;

};