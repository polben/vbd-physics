#include "fps_camera_updater.h"

#include "camera.h"

FpsCameraUpdater::FpsCameraUpdater(Camera* camera)
    : CameraUpdater(camera)
{
}

void FpsCameraUpdater::updateCamera(const UserInput* input)
{
    const int framebufferWidth =
        static_cast<int>(input->windowSize.x);

    const int framebufferHeight =
        static_cast<int>(input->windowSize.y);

    getCamera()->resize(framebufferWidth, framebufferHeight);

    if (!input->rightMouseDown)
    {
        return;
    }

    if (input->rightMousePressed)
    {
        return;
    }

    float forwardDelta = 0.0f;
    float sidewaysDelta = 0.0f;

    const float moveSpeed = 5.0f;
    const float moveAmount = moveSpeed * input->deltaTime;

    if (input->isDown("w"))
    {
        forwardDelta += moveAmount;
    }

    if (input->isDown("s"))
    {
        forwardDelta -= moveAmount;
    }

    if (input->isDown("d"))
    {
        sidewaysDelta += moveAmount;
    }

    if (input->isDown("a"))
    {
        sidewaysDelta -= moveAmount;
    }

    getCamera()->updatePosition(-forwardDelta, sidewaysDelta);

    const float mouseSensitivity = 0.35f;

    const float xDelta =
        input->mouseDelta.x * mouseSensitivity;

    const float yDelta =
        input->mouseDelta.y * mouseSensitivity;

    getCamera()->updateView(-xDelta, -yDelta);
}