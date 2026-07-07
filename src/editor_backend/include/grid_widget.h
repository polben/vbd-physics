#pragma once


#include "base_widget.h"
#include "color_utils.h"
#include "graphics_data.h"
#include <memory>
#include <vector>
#include "scalars_math.h"
#include "transform.h"
#include "widget_data/grid/grid_cell.h"
#include "widget_data/grid/grid_data.h"
#include "widget_interaction/grid_interaction.h"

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

    int onInteract(Input& input) override{
        
        gridInteraction->update(input);

        return 0;

    }

    std::vector<aabb> onGetBoundingBoxes() override {
        if (!parentOk()) {
            return {};
        };

        std::vector<aabb> boundingBoxes;

        

        boundingBoxes.push_back(getWorldGridBound());


        return boundingBoxes;
    }

    aabb getWorldGridBound(){
        float3 gridSize = gridData.getGridSize();
        
        aabb transformedGridBounds = aabb(-gridSize / 2 + getParent()->getPosition(), gridSize / 2 + getParent()->getPosition());

        return transformedGridBounds;
    }

    GraphicsData onGetRenderData(bool showBoundingBoxes) override{
        GraphicsData graphicsData;

        for(const aabb& bb : onGetBoundingBoxes()){
            graphicsData.Add(Graphics::Box(bb.min, bb.max, rgb));
        }

        graphicsData.Add(getGridCells());

        return graphicsData;
    }

    GridData& getGridData(){
        return gridData;
    }

protected:

private:

    float3 getGridAnchor(){
        float3 transformPositon = parent->getPosition();
        float3 transformAnchor = transformPositon - gridData.getGridSize() / 2.0f;

        return transformAnchor;
    }

    GraphicsData getGridCells(){
        GraphicsData gridCellsGraphics;
        

        const std::map<int3, GridCell>& grid = gridData.getGridMap();
        for(const auto& [id, gridCell] : grid){
            float3 gridCellCoordFloat = float3(gridCell.gridCoord.x, gridCell.gridCoord.y, gridCell.gridCoord.z);

            float3 transformAnchor = getGridAnchor();

            float3 cellMin = transformAnchor + gridCellCoordFloat * gridCell.size;
            float3 cellMax = cellMin + gridCell.size;

            gridCellsGraphics.Add(Graphics::Box(cellMin, cellMax, Colors::White));
        }

        return gridCellsGraphics;

    }



private:
    Transform* parent;

    GridData gridData;
    std::unique_ptr<GridInteraction> gridInteraction;
};