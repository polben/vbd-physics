#pragma once

#include <vector>
#include "scalars_math.h"


class FemData{

public:
    FemData(){

    }

    bool IsNull(){
        return positions.size() <= 0;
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

public:
    std::vector<float3> positions;
    std::vector<particleinfo> particleInfos;
    std::vector<distanceconstraint> distanceEdges;
    std::vector<volumeconstraint> volumeEdges;

private:

    float3 center;
    float3 size;

    bool dataChange = true;
    float3 stretch = float3::One;
    float3 previousStretch = stretch;


public:
    static FemData TestData(
        float3 center,
        int sizeX = 5,
        int sizeY = 5,
        int sizeZ = 5)
    {
        constexpr float radius = 0.1f;
        constexpr float spacing = radius * 2.0f;

        const float3 offset = center;

        std::vector<float3> positions;
        std::vector<particleinfo> infos;
        std::vector<distanceconstraint> distances;

        auto Index = [&](int x, int y, int z)
        {
            return x + y * sizeX + z * sizeX * sizeY;
        };

        // Create particles
        for (int z = 0; z < sizeZ; ++z)
        {
            for (int y = 0; y < sizeY; ++y)
            {
                for (int x = 0; x < sizeX; ++x)
                {
                    float3 position =
                        offset +
                        float3(
                            float(x) * spacing,
                            float(y) * spacing,
                            float(z) * spacing);

                    positions.push_back(position);

                    particleinfo info;
                    info.SetRadius(radius);
                    info.SetMass(1.0f);
                    info.SetBodyIndex(0);
                    info.locality = position;
                    info.SetDynamic(true);
                    info.SetVisible(true);
                    info.SetSurface(false);
                    info.SetSelected(false);

                    infos.push_back(info);
                }
            }
        }

        auto AddConstraint = [&](int a, int b)
        {
            distances.emplace_back(a, b, float3::distance(positions[a], positions[b]));
        };

        // Generate constraints per cube.
        for (int z = 0; z < sizeZ - 1; ++z)
        {
            for (int y = 0; y < sizeY - 1; ++y)
            {
                for (int x = 0; x < sizeX - 1; ++x)
                {
                    int v000 = Index(x,     y,     z);
                    int v100 = Index(x + 1, y,     z);
                    int v010 = Index(x,     y + 1, z);
                    int v110 = Index(x + 1, y + 1, z);

                    int v001 = Index(x,     y,     z + 1);
                    int v101 = Index(x + 1, y,     z + 1);
                    int v011 = Index(x,     y + 1, z + 1);
                    int v111 = Index(x + 1, y + 1, z + 1);

                    // 12 edges
                    AddConstraint(v000, v100);
                    AddConstraint(v010, v110);
                    AddConstraint(v001, v101);
                    AddConstraint(v011, v111);

                    AddConstraint(v000, v010);
                    AddConstraint(v100, v110);
                    AddConstraint(v001, v011);
                    AddConstraint(v101, v111);

                    AddConstraint(v000, v001);
                    AddConstraint(v100, v101);
                    AddConstraint(v010, v011);
                    AddConstraint(v110, v111);

                    // 12 face diagonals
                    AddConstraint(v000, v110);
                    AddConstraint(v100, v010);

                    AddConstraint(v001, v111);
                    AddConstraint(v101, v011);

                    AddConstraint(v000, v101);
                    AddConstraint(v100, v001);

                    AddConstraint(v010, v111);
                    AddConstraint(v110, v011);

                    AddConstraint(v000, v011);
                    AddConstraint(v010, v001);

                    AddConstraint(v100, v111);
                    AddConstraint(v110, v101);

                    // 4 body diagonals
                    AddConstraint(v000, v111);
                    AddConstraint(v100, v011);
                    AddConstraint(v010, v101);
                    AddConstraint(v110, v001);
                }
            }
        }

        // Remove duplicates.
        for (auto& c : distances)
            c = distanceconstraint::Uniquefy(c);

        std::sort(distances.begin(), distances.end(),
            [](const distanceconstraint& a, const distanceconstraint& b)
            {
                if (a.indexA != b.indexA)
                    return a.indexA < b.indexA;
                return a.indexB < b.indexB;
            });

        distances.erase(
            std::unique(
                distances.begin(),
                distances.end(),
                [](const distanceconstraint& a, const distanceconstraint& b)
                {
                    return a.indexA == b.indexA &&
                        a.indexB == b.indexB;
                }),
            distances.end());

        FemData result;
        result.SetData(
            positions,
            infos,
            distances,
            {});

        return result;
    }
};