#include "base_widget.h"


#include "fem_widget.h"

#include "fem_interaction.h"

#include "transform.h"
#include "fem_data.h"
#include "graphics_data.h"
#include "scalars_math.h"
#include <memory>
#include <vector>
#include <iostream>

FemWidget::~FemWidget() = default;

FemWidget::FemWidget(Transform* transform, int precedence, FemData* initialData)
    : BaseWidget(transform, precedence)
{
    if(initialData != nullptr){
        SetData(*initialData);
    }

}

FemWidget::FemWidget(Transform* transform, MeshWidget* meshWidget) : BaseWidget(transform, 2){
    this->meshWidget = meshWidget;

    const std::vector<float3>& vertices = meshWidget->GetVertices();
    const std::vector<int>& triangleIndexes = meshWidget->GetTriangleFans();

    FemData triangleFem;

    for(int i = 0; i < vertices.size(); i++){
        triangleFem.positions.push_back(vertices[i]);

        particleinfo info;
        info.SetDynamic(true);
        info.SetMass(1);
        info.SetRadius(0.01);

        triangleFem.particleInfos.push_back(info);
    }

    
    std::set<std::pair<int, int>> uniqueEdges;

    for (int i = 0; i < triangleIndexes.size(); i += 3)
    {
        int v1i = triangleIndexes[i + 0];
        int v2i = triangleIndexes[i + 1];
        int v3i = triangleIndexes[i + 2];

        auto addEdge = [&](int a, int b)
        {
            if (a > b)
                std::swap(a, b);

            uniqueEdges.insert({a, b});
        };

        addEdge(v1i, v2i);
        addEdge(v2i, v3i);
        addEdge(v3i, v1i);
    }

    for (const auto& [a, b] : uniqueEdges)
    {
        distanceconstraint dc;
        dc.indexA = a;
        dc.indexB = b;

        dc.distance = float3::distance(
            vertices[a],
            vertices[b]
        );

        triangleFem.distanceEdges.push_back(dc);
    }


    SetData(triangleFem);

}

// overrides
std::unique_ptr<BaseInteraction> FemWidget::createInteraction() {
    return std::make_unique<FemInteraction>(this);
};

std::vector<obb> FemWidget::GetOBBs() {
    return {};
    
    if(data.HasData()){
        return {obb(getParent()->TransformPoint(data.GetCenter()), data.GetSize(), getParent()->getRotation())};
    }else{
        return {obb(getParent()->getPosition(), float3::One * 0.01, getParent()->getRotation())};
    }
};

GraphicsData FemWidget::onGetRenderData(UserInput* input) {
    GraphicsData g = GraphicsData::Empty;

    if(data.HasData()){

        std::vector<float3> stretchedPoints(data.Positions().size(), float3::Zero);

        for (int i = 0; i < data.Positions().size(); i++) {
            stretchedPoints[i] = (data.Positions()[i] - data.GetCenter()) * data.GetStretch() + data.GetCenter();
        }

        const std::vector<float3>& femPositions = getParent()->TransformPoints(stretchedPoints);

        const std::vector<particleinfo>& particleInfos = data.Infos();
        const std::vector<distanceconstraint>& distanceEdges = data.Distances();
        const std::vector<volumeconstraint>& volumeEdges = data.Volumes();

        

        for(int i = 0; i < femPositions.size(); i++)
        {
            g.addCircle(femPositions[i], particleInfos[i].radius);   
        }

        for(int i = 0; i < distanceEdges.size(); i++){
            const distanceconstraint& distanceEdge = distanceEdges[i];

            g.addLine(femPositions[distanceEdge.indexA], femPositions[distanceEdge.indexB]);
        }

        for(const volumeconstraint& vc : volumeEdges){
            g.addLine(femPositions[vc.indexA], femPositions[vc.indexB]);
            g.addLine(femPositions[vc.indexB], femPositions[vc.indexC]);
            g.addLine(femPositions[vc.indexC], femPositions[vc.indexA]);

            g.addLine(femPositions[vc.indexA], femPositions[vc.indexD]);
            g.addLine(femPositions[vc.indexB], femPositions[vc.indexD]);
            g.addLine(femPositions[vc.indexC], femPositions[vc.indexD]);
        }
    }


    std::vector<obb> boundingBoxes = GetOBBs();
    for(const obb& ob : boundingBoxes){
        g.Add(Graphics::Box(ob));
    }



    return g;
};



void FemWidget::SetData(const FemData& femData){

    if(femData.Positions().empty() || femData.Infos().empty()){
        std::cout << "Cannot set new femdata: positions or descriptors are empty" << std::endl;
        return;
    }

    if(femData.Positions().size() != femData.Infos().size()){
        std::cout << "Cannot set new femdata: positions and descriptors dont match" << std::endl;
        return;
    }
    
    // validation
    this->data = femData;
}

FemData FemWidget::GetPhysicsData() {
    FemData transformedData;

    for(int i = 0; i < data.positions.size(); i++){
        transformedData.positions.push_back(getParent()->TransformPoint(data.positions[i]));
    }

    transformedData.distanceEdges = data.distanceEdges;
    transformedData.volumeEdges = data.volumeEdges;
    transformedData.particleInfos = data.particleInfos;

    return transformedData;
}
