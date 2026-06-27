#pragma once
#include "scalars_math.h"

#include <array>

class Input;

class Camera{

    quaternion rotation;
    float3 position;

public:
    struct CameraConfig
    {
        int width = 500;
        int height = 500;

        float fovYRadians = 60.0f * 3.1415926535f / 180.0f;
        float nearPlane = 0.1f;
        float farPlane = 100.0f;
    };

    Camera(const CameraConfig& config);
    Camera();

    void updateFromInput(const Input& input);

    
    void resize(int width, int height);

    ray screenPointToRay(float screenX, float screenY);
    
    void updatePosition(float forwardDelta, float sidewaysDelta);
    void updateView(float xDelta, float yDelta);
    float3 forward();
    float3 up();
    std::array<float, 16> getGLMatrix();
    void updateCameraProperties(CameraConfig& cameraConfig);

private:
    CameraConfig currentConfig;

};