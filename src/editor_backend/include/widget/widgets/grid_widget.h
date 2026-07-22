#pragma once


#include "base_widget.h"
#include "color_utils.h"
#include "graphics_data.h"
#include <memory>
#include <vector>
#include "scalars_math.h"
#include "editor/transform.h"
#include "widget/widget_interaction/grid_interaction.h"
#include <map>
#include "widget/widget_data/grid_data.h"
#include "widget/widget_data/obb.h"

class GridWidget : public BaseWidget{


public:
    explicit GridWidget(Transform* parent)
        : BaseWidget(parent), parent(parent)
    {
        std::cout << "Grid widget added" << std::endl;
        gridInteraction = std::make_unique<GridInteraction>(this);
    }

    ~GridWidget(){
        
    }

    FemData GetPhysicsData() override{
        return FemData();
    }

    int onInteract(Input& input) override{
        
        gridInteraction->update(input);

        return 0;

    }

    std::vector<obb> onGetBoundingBoxes() override {
        if (!parentOk()) {
            return {};
        };

        std::vector<obb> boundingBoxes;

        
        obb obbGridWalls = obb(getParent()->getPosition(), gridData.getGridSize(), getParent()->getRotation());

        boundingBoxes.push_back(obbGridWalls);


        return boundingBoxes;
    }

    aabb getWorldGridBound(){
        float3 gridSize = gridData.getGridSize();
        
        aabb transformedGridBounds = aabb(-gridSize / 2 + getParent()->getPosition(), gridSize / 2 + getParent()->getPosition());

        return transformedGridBounds;
    }

    GraphicsData onGetRenderData(bool showBoundingBoxes) override{
        GraphicsData graphicsData;

        for(const obb& ob : onGetBoundingBoxes()){
            graphicsData.Add(Graphics::Box(ob, rgb));
        }

        graphicsData.Add(getGridCells());


        return graphicsData;
    }

    GridData& getGridData(){
        return gridData;
    }



protected:

private:

    float3 worldGridMinCorner(){
        float3 transformPositon = parent->getPosition();
        float3 minCornerWorld = transformPositon - gridData.getGridSize() / 2.0f;

        return minCornerWorld;
    }

    GraphicsData getGridCells(){
        GraphicsData gridCellsGraphics;
        

        const std::map<int3, GridCell>& grid = gridData.getGridMap();
        for(const auto& [id, gridCell] : grid){
            float3 gridCellCoordFloat = float3(gridCell.gridCoord.x, gridCell.gridCoord.y, gridCell.gridCoord.z);

            float3 minGridCorner = worldGridMinCorner() + gridCell.size / 2;

            float3 cellCenter = minGridCorner + gridCellCoordFloat * gridCell.size;

            obb obbGridCell = obb(cellCenter, gridCell.size, quaternion::identity());
            obbGridCell.rotateAroundPoint(parent->getRotation(), parent->getPosition());

            gridCellsGraphics.Add(Graphics::Box(obbGridCell, Colors::White));
        }

        return gridCellsGraphics;

    }



private:
    Transform* parent;
    
    GridData gridData;
    std::unique_ptr<GridInteraction> gridInteraction;
};