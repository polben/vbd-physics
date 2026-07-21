#pragma once

#include <vector>
#include "scalars_math.h"


class FemData{

public:
    FemData(){

    }

    static FemData TestData(float3 center){
        constexpr int gridSize = 5;
        constexpr float radius = 0.1f;
        constexpr float spacing = radius * 2;

        const float3 offset = center;

        std::vector<float3> positions;
        std::vector<particleinfo> infos;

        for (int z = 0; z < gridSize; ++z) {
            for (int y = 0; y < gridSize; ++y) {
                for (int x = 0; x < gridSize; ++x) {
                    const float3 position =
                        offset +
                        float3(
                            static_cast<float>(x) * spacing,
                            static_cast<float>(y) * spacing,
                            static_cast<float>(z) * spacing
                        );

                    positions.push_back(position);

                    particleinfo info;
                    info.SetRadius(radius);
                    info.SetMass(1);
                    info.SetBodyIndex(0);

                    // Keep locality in body-local space, not rotated world space.
                    info.locality = position;

                    info.SetDynamic(true);
                    info.SetVisible(true);
                    info.SetSurface(false);
                    info.SetSelected(false);
                    

                    infos.push_back(info);
                }
            }
        }

        FemData result;
        result.positions = positions;
        result.particleInfos = infos;

        return result;
    }

    float3 GetSize(){
        if(changed()){
            RecalculateBoundsAndCenter();
        }

        return size;
    }

    float3 GetCenter(){
        if(changed()){
            RecalculateBoundsAndCenter();
        }

        return center;
    }
    void RecalculateBoundsAndCenter(){
        aabb ab = aabb::Inverted;
        float3 center = float3::Zero;

        for(int i = 0; i < positions.size(); i++){
            ab.GrowToFit(positions[i] + float3::One * particleInfos[i].radius);
            ab.GrowToFit(positions[i] - float3::One * particleInfos[i].radius);

            center += positions[i];
        }


        
        size = ab.max - ab.min;
        if(!positions.empty()){
            this->center = center / positions.size();
        }
    }

    bool HasData(){
        return !positions.empty();
    }

    void SetData(
        const std::vector<float3>& positions,
        const std::vector<particleinfo>& infos,
        const std::vector<distanceconstraint>& distanceConstraints,
        const std::vector<volumeconstraint>& volumeConstraints
    ){
        this->positions = positions;
        this->particleInfos = infos;
        this->distanceEdges = distanceConstraints;
        this->volumeEdges = volumeConstraints;

        dataChange = true;
    }

    void Stretch(float3 stretchDelta){
        this->stretch += stretchDelta;
    }

private:
    

    bool changed(){
        if(dataChange){
            dataChange = false;
            return true;
        }

        if(!float3::ApproxEquals(stretch, previousStretch)){
            previousStretch = stretch;
            return true;
        }

        return false;
    }


public:
    const std::vector<float3>& Positions() const{
        return positions;
    }

    const std::vector<particleinfo>& Infos() const{
        return particleInfos;
    }

    const std::vector<distanceconstraint>& Distances() const {
        return distanceEdges;
    }

    const std::vector<volumeconstraint>& Volumes() const {
        return volumeEdges;
    }

    const float3& GetStretch() const{
        return stretch;
    }

private:
    std::vector<float3> positions;
    std::vector<particleinfo> particleInfos;
    std::vector<distanceconstraint> distanceEdges;
    std::vector<volumeconstraint> volumeEdges;

    float3 center;
    float3 size;

    bool dataChange = true;
    float3 stretch = float3::One;
    float3 previousStretch = stretch;
};