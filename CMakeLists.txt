cmake_minimum_required(VERSION 3.16)

project(VbdPhysics LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(OpenGL REQUIRED)
find_package(glfw3 REQUIRED)

add_library(corelibs
    external/glad/src/gl.c

    src/rendering/render_window/render_window.cpp
    src/rendering/base_renderer/shader_reader.cpp
    src/rendering/camera/camera.cpp
    
    src/rendering/test_renderers/line_renderer/line_renderer.cpp
    src/rendering/test_renderers/circle_renderer/circle_renderer.cpp
    src/rendering/test_renderers/mesh_renderer/mesh_renderer.cpp
)

target_include_directories(corelibs PUBLIC
    external/glad/include

    src/rendering/render_window/include
    src/rendering/base_renderer/include
    src/rendering/camera/include

    src/data/math/include

    src/rendering/shaders/debug/include

    src/rendering/test_renderers/line_renderer/include
    src/rendering/test_renderers/circle_renderer/include
    src/rendering/test_renderers/mesh_renderer/include
)

target_link_libraries(corelibs PUBLIC
    OpenGL::GL
    glfw
)

add_executable(vbd_physics
    src/main.cpp
)

target_link_libraries(vbd_physics PRIVATE
    corelibs
)

target_compile_definitions(corelibs PUBLIC
    PROJECT_ROOT_DIR="${CMAKE_SOURCE_DIR}"
)