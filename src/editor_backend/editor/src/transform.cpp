#include "transform.h"

#include "axis_widget.h"
#include "rotate_widget.h"

Transform::Transform(Transform* parent)
        : parent(parent),
          position(float3::Zero),
          rotation(quaternion::Identity),
          scale(float3::One)
    {
        addWidget<AxisWidget>(0);
        addWidget<AxisWidget>(1);
        addWidget<AxisWidget>(2);
        addWidget<RotateWidget>(0);
        addWidget<RotateWidget>(1);
        addWidget<RotateWidget>(2);
    }