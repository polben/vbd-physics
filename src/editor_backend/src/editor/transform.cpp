#include "editor/transform.h"

#include "widget/widgets/axis_widget.h"
#include "widget/widgets/rotate_widget.h"

Transform::Transform(Transform* parent)
        : parent(parent),
          position(float3::Zero),
          rotation(quaternion::Identity)
    {
        addWidget<AxisWidget>(0);
        addWidget<AxisWidget>(1);
        addWidget<AxisWidget>(2);
        addWidget<RotateWidget>(0);
        addWidget<RotateWidget>(1);
        addWidget<RotateWidget>(2);
    }