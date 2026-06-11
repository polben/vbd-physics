#include "camera.h"
#include "scalars_math.h"
#include <array>

Camera::Camera(const CameraConfig& config)
    : rotation(quaternion::Identity),
      position(float3::Zero),
      currentConfig(config)
{
}

Camera::Camera()
    : rotation(quaternion::Identity),
      position(float3::Zero),
      currentConfig(Camera::CameraConfig{
            1280,
            920,
            1.0f,
            0.1f,
            100.0f
        })
{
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