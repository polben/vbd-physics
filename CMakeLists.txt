cmake_minimum_required(VERSION 3.16)

project(VbdPhysics LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(OpenGL REQUIRED)
find_package(glfw3 REQUIRED)

add_library(corelibs
    external/glad/src/gl.c

    src/render_backend/base_renderer/shader_reader.cpp
    src/render_backend/camera/camera.cpp
    
    src/render_backend/test_renderers/line_renderer/line_renderer.cpp
    src/render_backend/test_renderers/circle_renderer/circle_renderer.cpp
    src/render_backend/test_renderers/mesh_renderer/mesh_renderer.cpp

    src/windowing/window.cpp
    src/windowing/menu_window.cpp
    src/windowing/opengl_window.cpp
    src/windowing/editor_window.cpp
    
    src/runtime/app.cpp

)

target_include_directories(corelibs PUBLIC
    external/glad/include

    src/render_backend/base_renderer/include
    src/render_backend/camera/include

    src/data/math/include

    src/render_backend/shaders/debug/include

    src/render_backend/test_renderers/line_renderer/include
    src/render_backend/test_renderers/circle_renderer/include
    src/render_backend/test_renderers/mesh_renderer/include


    src/windowing/include

    src/runtime/include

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