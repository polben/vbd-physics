#include "mouse_camera_updater.h"

#include "camera.h"
#include "editor/input.h"


#include <algorithm>
#include <cmath>

MouseCameraUpdater::MouseCameraUpdater(Camera* camera)
    : CameraUpdater(camera)
{
}

void MouseCameraUpdater::updateCamera(const Input& input)
{
    const int framebufferWidth =
        static_cast<int>(input.windowSize.x);

    const int framebufferHeight =
        static_cast<int>(input.windowSize.y);

    getCamera()->resize(framebufferWidth, framebufferHeight);

    if (framebufferWidth <= 0 || framebufferHeight <= 0)
    {
        return;
    }

    const float3 cameraForward =
        float3::normalizeSafe(-getCamera()->forward());

    const float3 cameraUp =
        float3::normalizeSafe(getCamera()->up());

    const float3 cameraRight =
        float3::normalizeSafe(
            float3::cross(cameraForward, cameraUp)
        );

    float3 positionDelta = float3(0);

    if (input.scrollingY != 0.0f)
    {
        const float scrollStepSize = 0.1f;

        positionDelta =
            positionDelta +
            cameraForward * input.scrollingY * scrollStepSize;
    }

    if (input.middleMouseDown)
    {
        const float panSensitivity = 0.005f;

        positionDelta =
            positionDelta +
            cameraRight * -input.mouseDelta.x * panSensitivity +
            cameraUp * input.mouseDelta.y * panSensitivity;
    }

    if (positionDelta.x != 0.0f ||
        positionDelta.y != 0.0f ||
        positionDelta.z != 0.0f)
    {
        getCamera()->updatePosition(positionDelta);
    }

    if (input.rightMouseDown)
    {
        const float orbitFocusDistance = 5.0f;

        getCamera()->orbitAroundFocusPoint(
            orbitFocusDistance,
            input.mouseDelta.x,
            input.mouseDelta.y
        );
    }
}