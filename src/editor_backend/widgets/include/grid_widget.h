#pragma once


#include "base_widget.h"
#include "color_utils.h"
#include "fem/fem_data.h"
#include "graphics_data.h"
#include <memory>
#include <vector>
#include "scalars_math.h"
#include "transform.h"
#include "grid_interaction.h"
#include <map>
#include "grid_data.h"
#include "obb.h"
#include "imgui.h"
#include "fem_widget.h"


class GridConnectionMode
{
private:
    inline static const std::vector<int3> FaceDiagonalOnly = {
        // XY plane
        int3(-1, -1,  0),
        int3(-1,  1,  0),
        int3( 1, -1,  0),
        int3( 1,  1,  0),

        // XZ plane
        int3(-1,  0, -1),
        int3(-1,  0,  1),
        int3( 1,  0, -1),
        int3( 1,  0,  1),

        // YZ plane
        int3( 0, -1, -1),
        int3( 0, -1,  1),
        int3( 0,  1, -1),
        int3( 0,  1,  1)
    };

    inline static const std::vector<int3> BodyDiagonalOnly = {
        int3(-1, -1, -1),
        int3(-1, -1,  1),
        int3(-1,  1, -1),
        int3(-1,  1,  1),

        int3( 1, -1, -1),
        int3( 1, -1,  1),
        int3( 1,  1, -1),
        int3( 1,  1,  1)
    };

    static std::vector<int3> combine(
        const std::vector<int3>& first,
        const std::vector<int3>& second
    )
    {
        std::vector<int3> result;

        result.reserve(first.size() + second.size());

        result.insert(
            result.end(),
            first.begin(),
            first.end()
        );

        result.insert(
            result.end(),
            second.begin(),
            second.end()
        );

        return result;
    }

public:
    inline static const std::vector<int3> Axis = {
        int3(-1,  0,  0),
        int3( 1,  0,  0),

        int3( 0, -1,  0),
        int3( 0,  1,  0),

        int3( 0,  0, -1),
        int3( 0,  0,  1)
    };

    inline static const std::vector<int3> FaceDiagonal =
        combine(Axis, FaceDiagonalOnly);

    inline static const std::vector<int3> BodyDiagonal =
        combine(FaceDiagonal, BodyDiagonalOnly);
};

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

    int onInteract(UserInput* input) override{
        
        //gridInteraction->update(input);

        if(input->isReleased("p")){
            std::cout << " grid" << std::endl;
        }

        return 0;

    }

    int onInteract2D(UserInput* input) override {
        
        if (input->rightMouseReleased &&
            !input->rightMouseMovedSincePressed)
        {
            ImGui::OpenPopup("grid_widget_context");
            std::cout << "open" << std::endl;
        }

        bool bakeRquested = false;

        if (ImGui::BeginPopup("grid_widget_context"))
        {
            std::cout << "begin popup" << std::endl;
            ImGui::Text("Grid Menu");
            ImGui::Separator();

            if (ImGui::MenuItem("Bake"))
            {
                //selection somehow steams the click
                
                std::cout << "bake" << std::endl;
                FemData data = gridData.getFem(getParent(), GridConnectionMode::FaceDiagonal);
                getParent()->addWidget<FemWidget>(&data);
                getParent()->RemoveWidget(this);
                
            }


            ImGui::EndPopup();
        }

        if(bakeRquested){
            
        }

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
            graphicsData.Add(Graphics::Box(ob, Colors::RGB));
        }

        graphicsData.Add(displayGrid());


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

    GraphicsData displayGrid(){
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