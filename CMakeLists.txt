cmake_minimum_required(VERSION 3.16)

project(VbdPhysics LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(OpenGL REQUIRED)
find_package(glfw3 REQUIRED)

add_library(glad
    external/glad/src/gl.c
)

target_include_directories(glad PUBLIC
    external/glad/include
)

add_library(render_window
    src/rendering/render_window/render_window.cpp
)

target_include_directories(render_window PUBLIC
    src/rendering/render_window/include
)

target_link_libraries(render_window PUBLIC
    OpenGL::GL
    glfw
    glad
)

add_executable(vbd_physics
    src/main.cpp
)

target_link_libraries(vbd_physics PRIVATE
    render_window
)