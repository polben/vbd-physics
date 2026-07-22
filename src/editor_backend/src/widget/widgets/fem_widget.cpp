#include "widget/widgets/base_widget.h"


#include "widget/widgets/fem_widget.h"

#include "widget/widget_interaction/fem_interaction.h"

#include "editor/transform.h"
#include "fem/fem_data.h"
#include "graphics_data.h"
#include "scalars_math.h"
#include <memory>
#include <vector>

FemWidget::~FemWidget() = default;

FemWidget::FemWidget(Transform* transform, FemData* initialData)
    : BaseWidget(transform)
{
    if(initialData != nullptr){
        SetData(*initialData);
    }

}

// overrides
std::vector<obb> FemWidget::onGetBoundingBoxes() {
    return {};
    
    if(data.HasData()){
        return {obb(getParent()->TransformPoint(data.GetCenter()), data.GetSize(), getParent()->getRotation())};
    }else{
        return {obb(getParent()->getPosition(), float3::One * 0.01, getParent()->getRotation())};
    }
};

int FemWidget::onInteract(Input& input) {
    
    //femInteraction->update(input);
    
    return 0;
};

GraphicsData FemWidget::onGetRenderData(bool showBoundingBoxes) {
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


    std::vector<obb> boundingBoxes = onGetBoundingBoxes();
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
