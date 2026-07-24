#include "camera.h"
#include "fps_camera_updater.h"
#include "mouse_camera_updater.h"
#include "scalars_math.h"
#include <array>
#include "user_input.h"
#include "user_input.h"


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
    cameraUpdater = std::make_unique<FpsCameraUpdater>(this);
}

void Camera::updateFromInput(const UserInput* input)
{
    cameraUpdater->updateCamera(input);

    
}

void Camera::orbitAroundFocusPoint(float focusDistance, float xDelta, float yDelta)
{
    const float sensitivity = 0.005f;

    const float yaw =
        -xDelta * sensitivity;

    const float pitch =
        yDelta * sensitivity;

    const float3 cameraForward =
        float3::normalizeSafe(-this->forward());

    const float3 focusPoint =
        position + cameraForward * focusDistance;

    const float3 worldUp =
        float3::Y;

    const float3 cameraRight =
        float3::normalizeSafe(
            float3::cross(cameraForward, worldUp)
        );

    const quaternion yawRotation =
        quaternion::fromAxisAngle(worldUp, yaw);

    const quaternion pitchRotation =
        quaternion::fromAxisAngle(cameraRight, -pitch);

    const quaternion orbitRotation =
        yawRotation * pitchRotation;

    const float3 offsetFromFocus =
        position - focusPoint;

    position =
        focusPoint + orbitRotation * offsetFromFocus;

    rotation =
        orbitRotation * rotation;
}

void Camera::setPosition(const float3& newPosition)
{
    position = newPosition;
}

void Camera::lookAt(const float3& target)
{
    float3 forwardDir = target - position;

    if (float3::length(forwardDir) <= 0.00001f) {
        return;
    }

    forwardDir = float3::normalizeSafe(forwardDir);

    const float3 worldUp(0.0f, 1.0f, 0.0f);

    float3 rightDir = float3::cross(forwardDir, worldUp);

    if (float3::length(rightDir) <= 0.00001f) {
        rightDir = float3(1.0f, 0.0f, 0.0f);
    } else {
        rightDir = float3::normalizeSafe(rightDir);
    }

    float3 upDir = float3::cross(rightDir, forwardDir);
    upDir = float3::normalizeSafe(upDir);

    mat3 rotationMatrix(
        rightDir,
        upDir,
        -forwardDir
    );

    rotation = quaternion::fromMatrix(rotationMatrix);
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

void Camera::updatePosition(float3 positionDelta)
{

    position = position + positionDelta;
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