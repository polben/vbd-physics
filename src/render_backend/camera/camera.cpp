#include "camera.h"
#include "scalars_math.h"
#include <array>
#include "input.h"

Camera::Camera(const CameraConfig& config)
    : rotation(quaternion::Identity),
      position(float3::One),
      currentConfig(config)
{
}

Camera::Camera()
    : rotation(quaternion::Identity),
      position(float3::One),
      currentConfig(Camera::CameraConfig{
            1280,
            920,
            1.0f,
            0.1f,
            100.0f
        })
{
}

void Camera::updateFromInput(const Input& input)
{
    const int framebufferWidth =
        static_cast<int>(input.windowSize.x);

    const int framebufferHeight =
        static_cast<int>(input.windowSize.y);

    resize(framebufferWidth, framebufferHeight);

    if (!input.rightMouseDown)
    {
        return;
    }

    if (input.rightMousePressed)
    {
        return;
    }

    float forwardDelta = 0.0f;
    float sidewaysDelta = 0.0f;

    const float moveSpeed = 5.0f;
    const float moveAmount = moveSpeed * input.deltaTime;

    if (input.isDown("w"))
    {
        forwardDelta += moveAmount;
    }

    if (input.isDown("s"))
    {
        forwardDelta -= moveAmount;
    }

    if (input.isDown("d"))
    {
        sidewaysDelta += moveAmount;
    }

    if (input.isDown("a"))
    {
        sidewaysDelta -= moveAmount;
    }

    updatePosition(-forwardDelta, sidewaysDelta);

    const float mouseSensitivity = 0.35f;

    const float xDelta =
        input.mouseDelta.x * mouseSensitivity;

    const float yDelta =
        input.mouseDelta.y * mouseSensitivity;

    updateView(-xDelta, -yDelta);
}

ray Camera::screenPointToRay(float screenX, float screenY) {
    const float width = static_cast<float>(currentConfig.width);
    const float height = static_cast<float>(currentConfig.height);

    if (width <= 0.0f || height <= 0.0f) {
        return ray::NullRay();
    }

    const float ndcX = (2.0f * screenX / width) - 1.0f;
    const float ndcY = 1.0f - (2.0f * screenY / height);

    const float aspect = width / height;

    const float halfVerticalSize =
        std::tan(currentConfig.fovYRadians * 0.5f);

    const float halfHorizontalSize =
        aspect * halfVerticalSize;

    const float3 cameraForward = float3::normalizeSafe(-forward());
    const float3 cameraUp = float3::normalizeSafe(up());

    const float3 cameraRight =
        float3::normalizeSafe(float3::cross(cameraForward, cameraUp));

    const float3 rayDirection = float3::normalizeSafe(
        cameraForward +
        cameraRight * (ndcX * halfHorizontalSize) +
        cameraUp * (ndcY * halfVerticalSize)
    );

    return ray(
        rayDirection,
        position,
        currentConfig.farPlane
    );
}

void Camera::updatePosition(float forwardDelta, float sidewaysDelta)
{
    float3 directionForward = this->forward();
    float3 forwardDelta3 = directionForward * forwardDelta;
    float3 sidewaysDelta3 = float3::cross(directionForward, this->up()) * -sidewaysDelta;

    position = position + forwardDelta3 + sidewaysDelta3;
}

void Camera::updateView(float xDelta, float yDelta)
{
    const float sensitivity = 0.005f;

    float yaw = xDelta * sensitivity;
    float pitch = yDelta * sensitivity;

    float3 worldUp = float3::Y;

    float3 forward = this->forward();
    float3 right = float3::normalize(float3::cross(forward, worldUp));

    quaternion yawRotation = quaternion::fromAxisAngle(worldUp, yaw);
    quaternion pitchRotation = quaternion::fromAxisAngle(right, -pitch);

    rotation = yawRotation * pitchRotation * rotation;
}

std::array<float, 16> Camera::getGLMatrix()
{
    const float aspect =
        static_cast<float>(currentConfig.width) / static_cast<float>(currentConfig.height);

    const mat3 cameraRotation = quaternion::toMatrix(rotation);

    const mat4 view = mat4::viewFromCamera(
        cameraRotation,
        position
    );

    const mat4 projection = mat4::perspective(
        currentConfig.fovYRadians,
        aspect,
        currentConfig.nearPlane,
        currentConfig.farPlane
    );

    const mat4 viewProjection = projection * view;

    return viewProjection.toArray();
}

void Camera::resize(int width, int height)
{
    currentConfig.width = width;
    currentConfig.height = height;
}

float3 Camera::forward()
{
    return rotation * float3::Z;
}

float3 Camera::up()
{
    return rotation * float3::Y;
}