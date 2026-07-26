#pragma once

#include "transform.h"
#include "fem/fem_data.h"
#include "scalars_math.h"
#include <iostream>
#include <set>
#include <vector>
#include "grid_cell.h"
#include <map>

/*


*/
class GridData{

public:
    GridData(){
        float initialGridSize = 1.0f;
        int initialResolution = 10;

        gridSize = float3::One;

        gridResolution = int3(initialResolution, initialResolution, initialResolution);
        gridStretch = float3::One;

        generateFromResolution(gridResolution, gridCells);
        recalculateCellSizes();

    }

    FemData getFem(Transform* referenceTransform, const std::vector<int3>& conntectionIndex){
        FemData fem;

        float radius = std::min(std::min(getCellSize().x, getCellSize().y),getCellSize().z) / 2;

        // Maps grid coordinates to particle indices.
        std::map<int3, int> gridToParticleIndex;

        for(const auto& [id, gridCell] : gridCells){
            float3 gridCellCoordFloat = float3(gridCell.gridCoord.x, gridCell.gridCoord.y, gridCell.gridCoord.z);

            float3 minGridCorner = -getGridSize() / 2.0f + gridCell.size / 2;

            float3 cellCenter = minGridCorner + gridCellCoordFloat * gridCell.size;

            fem.positions.push_back(cellCenter);

            particleinfo info;
            info.radius = radius;
            info.mass = 1;
            info.SetDynamic(true);

            fem.particleInfos.push_back(info);

            gridToParticleIndex.emplace(id, fem.Positions().size() - 1);
        }

        // Stores normalized particle-index pairs.
        std::set<std::pair<int, int>> uniqueEdges;

        for (const auto& [gridId, particleIndexA] : gridToParticleIndex)
        {
            for (const int3& connectionOffset : conntectionIndex)
            {
                const int3 neighborGridId =
                    gridId + connectionOffset;

                const auto neighborIt =
                    gridToParticleIndex.find(neighborGridId);

                // This hypothetical neighbor is outside the grid.
                if (neighborIt == gridToParticleIndex.end())
                {
                    continue;
                }

                const int particleIndexB = neighborIt->second;

                if (particleIndexA == particleIndexB)
                {
                    continue;
                }

                const int minIndex =
                    std::min(particleIndexA, particleIndexB);

                const int maxIndex =
                    std::max(particleIndexA, particleIndexB);

                uniqueEdges.emplace(minIndex, maxIndex);
            }
        }

        // Flatten the unique index pairs into FEM constraints.
        fem.distanceEdges.reserve(uniqueEdges.size());

        for (const auto& [indexA, indexB] : uniqueEdges)
        {
            const float restLength = float3::distance(
                fem.positions[indexA],
                fem.positions[indexB]
            );

            fem.distanceEdges.emplace_back(
                indexA,
                indexB,
                restLength
            );
        }

        return fem;
    }

    void modifySize(float3 sizeChange){
        float3 delta2 = sizeChange / 2;
        gridSize += delta2;
        recalculateCellSizes();
    }

    void setSize(float3 newSize){
        gridSize = newSize;
        recalculateCellSizes();
    }


    
    void modifyResolution(int3 resolutionChange)
    {
        int3 oldResolution = gridResolution;
        int3 newResolution = gridResolution + resolutionChange;

        // Prevent invalid grid sizes.
        if (newResolution.x <= 0 || newResolution.y <= 0 || newResolution.z <= 0) {
            return;
        }

        // Add cells that are inside the new resolution but do not already exist.
        for (int x = 0; x < newResolution.x; x++) {
            for (int y = 0; y < newResolution.y; y++) {
                for (int z = 0; z < newResolution.z; z++) {
                    int3 id(x, y, z);

                    if (gridCells.find(id) == gridCells.end()) {
                        gridCells.emplace(id, GridCell(id));
                    }
                }
            }
        }

        // Remove cells that are outside the new resolution.
        for (auto it = gridCells.begin(); it != gridCells.end(); ) {
            const int3& id = it->first;

            bool outside =
                id.x < 0 || id.x >= newResolution.x ||
                id.y < 0 || id.y >= newResolution.y ||
                id.z < 0 || id.z >= newResolution.z;

            if (outside) {
                it = gridCells.erase(it);
            } else {
                ++it;
            }
        }

        gridResolution = newResolution;

        recalculateCellSizes();
    }

    

    void setResolution(int3 newResolution){

        if(newResolution.x <= 0 || newResolution.y <= 0 || newResolution.z <= 0){
            std::cout << "cannot set non-positive counts for grid" << std::endl;
            return;
        }

        gridResolution = newResolution;

        generateFromResolution(gridResolution, gridCells);
        recalculateCellSizes();
    }



    float3 getGridSize(){
        return gridSize;
    }

    const std::map<int3, GridCell>& getGridMap() const{
        return gridCells;
    }

    float3 getCellSize(){
        return float3(
            gridSize.x / gridResolution.x,
            gridSize.y / gridResolution.y,
            gridSize.z / gridResolution.z
        );
    }

    

private:
    void recalculateCellSizes(){

        float3 cellSize = getCellSize();

        for(auto& [id, cell] : gridCells){
            cell.setSize(cellSize);
        }

    }

    void generateFromResolution(int3 resolution, std::map<int3, GridCell>& newGrid){
        newGrid.clear();

        for (int x = 0; x < resolution.x; x++) {
            for (int y = 0; y < resolution.y; y++) {
                for (int z = 0; z < resolution.z; z++) {
                    int3 id(x, y, z);
                    newGrid.emplace(id, GridCell(x, y, z));
                }
            }
        }
    }

   

private:

    int3 gridResolution;
    float3 gridStretch;

    float3 gridSize;

    std::map<int3, GridCell> gridCells;
};

