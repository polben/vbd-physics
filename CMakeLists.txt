cmake_minimum_required(VERSION 3.16)

project(VbdPhysics LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(OpenGL REQUIRED)
find_package(glfw3 REQUIRED)

# OpenUSD
set(USD_ROOT "${CMAKE_SOURCE_DIR}/external/OpenUSD")

list(APPEND CMAKE_PREFIX_PATH
    "${USD_ROOT}/install"
)

find_package(pxr REQUIRED)


find_package(LLVM REQUIRED CONFIG)
find_package(Clang REQUIRED CONFIG)

# Gmsh C++ API
find_path(GMSH_INCLUDE_DIR
    NAMES gmsh.h
    HINTS
        ${GMSH_ROOT}
        ${GMSH_ROOT}/include
    PATH_SUFFIXES include
)

find_library(GMSH_LIBRARY
    NAMES gmsh
    HINTS
        ${GMSH_ROOT}
        ${GMSH_ROOT}/lib
        ${GMSH_ROOT}/lib64
    PATH_SUFFIXES lib lib64
)

if(NOT GMSH_INCLUDE_DIR OR NOT GMSH_LIBRARY)
    message(FATAL_ERROR
        "Gmsh C++ API not found. Install Gmsh development files "
        "or set GMSH_ROOT to your Gmsh SDK installation."
    )
endif()

message(STATUS "Gmsh include directory: ${GMSH_INCLUDE_DIR}")
message(STATUS "Gmsh library: ${GMSH_LIBRARY}")

add_library(Gmsh::gmsh UNKNOWN IMPORTED)

set_target_properties(Gmsh::gmsh PROPERTIES
    IMPORTED_LOCATION "${GMSH_LIBRARY}"
    INTERFACE_INCLUDE_DIRECTORIES "${GMSH_INCLUDE_DIR}"
)

# /Gmsh C++ API


message(STATUS "Found LLVM ${LLVM_PACKAGE_VERSION}")
message(STATUS "Using LLVMConfig.cmake in: ${LLVM_DIR}")
message(STATUS "Using ClangConfig.cmake in: ${Clang_DIR}")


add_subdirectory(external/Eigen)
add_subdirectory(external/googletest)
add_subdirectory(external/matplotplusplus)


add_library(corelibs
    external/glad/src/gl.c

    # Dear ImGui core
    external/imgui/imgui.cpp
    external/imgui/imgui_draw.cpp
    external/imgui/imgui_tables.cpp
    external/imgui/imgui_widgets.cpp

    # Optional, but useful for ImGui::ShowDemoWindow()
    external/imgui/imgui_demo.cpp

    # GLFW + OpenGL backends
    external/imgui/backends/imgui_impl_glfw.cpp
    external/imgui/backends/imgui_impl_opengl3.cpp

    # compute backend
    src/compute_backend/compute_utilities/src/bvh_builder.cpp
    src/compute_backend/compute_utilities/src/toi_calculator.cpp
    src/compute_backend/compute_utilities/src/contact_utilities.cpp
    src/compute_backend/compute_utilities/src/potential_evaluator.cpp

    src/compute_backend/shader_utils/src/activate_context.cpp
    src/compute_backend/shader_utils/src/compute_buffer_manager.cpp
    src/compute_backend/shader_utils/src/compute_shader.cpp
    src/compute_backend/shader_utils/src/opengl_shader.cpp
    src/compute_backend/shader_utils/src/shader_parser.cpp

    #logging
    src/compute_backend/logging/src/logging.cpp


    # system manager
    src/compute_backend/system_manager/src/system_configuration.cpp
    src/compute_backend/system_manager/src/configuration_evaluator.cpp


    src/compute_backend/dispatch_utilities/src/compute_dispatcher.cpp
    src/compute_backend/dispatch_utilities/src/dispatch_config.cpp

    src/compute_backend/simulation/src/mesh_binder.cpp
    src/compute_backend/simulation/src/fem_loader.cpp
    src/compute_backend/simulation/src/simulation_container.cpp
    src/compute_backend/simulation/src/simulation_interaction.cpp

    #io
    src/io/file_reader/src/file_reader.cpp
    src/io/file_reader/src/source_file.cpp


    # compute linker
    src/compute_linker/src/compute_linker.cpp
    src/compute_linker/src/cpp_static_analyzer.cpp
    src/compute_linker/src/glsl_static_analyzer.cpp
    src/compute_linker/src/code_dependency.cpp
    src/compute_linker/src/glsl_lexer.cpp

    # compute linker test fixtures
    src/compute_linker/test/test_source_files/src/struct_definitions.cpp
    src/compute_linker/test/test_source_files/src/function_definitions.cpp
    src/compute_linker/test/test_source_files/src/operator_definitions.cpp

    # shared math
    src/compute_backend/shared_math/src/ipc_potentials.cpp
    src/compute_backend/shared_math/src/shared_math.cpp



    # solvers base
    src/compute_backend/solvers/base/src/solver_base.cpp
    src/compute_backend/solvers/base/src/solver_module.cpp
    
    # solvers
    src/compute_backend/solvers/ipc/core/src/ipc_solver.cpp
    src/compute_backend/solvers/ipc/builders/src/ipc_utils.cpp
    src/compute_backend/solvers/ipc/builders/src/potential_builder.cpp
    src/compute_backend/solvers/ipc/builders/src/gradient_builder.cpp
    src/compute_backend/solvers/ipc/builders/src/hessian_module.cpp
    src/compute_backend/solvers/ipc/builders/src/line_search.cpp

    # algorithm
    src/compute_backend/solvers/ipc/algorithm/src/sparse_matrix_vector.cpp
    src/compute_backend/solvers/ipc/algorithm/src/base_algorithm.cpp
    src/compute_backend/solvers/ipc/algorithm/src/linearizer.cpp
    src/compute_backend/solvers/ipc/algorithm/src/barzilai_borwein_minimizer.cpp
    src/compute_backend/solvers/ipc/algorithm/src/gradient_descent_minimizer.cpp

    # feasible region
    src/compute_backend/solvers/ipc/feasible_region/src/time_of_inversion.cpp

    # data and algorithms
    src/data/math/src/scalars.cpp
    src/compute_backend/shared_math/src/double_math.cpp



    # algorithms
    src/editor_backend/algorithms/src/algorithm_utils.cpp
    src/editor_backend/algorithms/src/selection.cpp
    src/editor_backend/algorithms/src/selection_distance.cpp
    src/editor_backend/algorithms/src/selection_click_trough.cpp
    src/editor_backend/algorithms/src/widget_selection.cpp
    
    # editor
    src/editor_backend/editor/src/editor.cpp
    src/editor_backend/editor/src/transform_getters.cpp
    src/editor_backend/editor/src/transform_logic.cpp
    src/editor_backend/editor/src/tracable.cpp

    # widgets
    src/editor_backend/widgets/src/base_widget_getters.cpp
    src/editor_backend/widgets/src/base_widget_logic.cpp
    src/editor_backend/widgets/src/fem_widget.cpp
    src/editor_backend/widgets/src/scale_widget.cpp
    src/editor_backend/widgets/src/position_widget.cpp
    src/editor_backend/widgets/src/rotation_widget.cpp
    src/editor_backend/widgets/src/mesh_widget.cpp

    src/editor_backend/widget_interaction/src/base_interaction.cpp
    src/editor_backend/widget_interaction/src/fem_interaction.cpp
    src/editor_backend/widget_interaction/src/grid_interaction.cpp
    src/editor_backend/widget_interaction/src/position_interaction.cpp
    src/editor_backend/widget_interaction/src/interaction_util.cpp
    src/editor_backend/widget_interaction/src/rotation_interaction.cpp

    src/editor_backend/widget_data/src/grid_cell.cpp
    src/editor_backend/widget_data/src/grid_data.cpp
    src/editor_backend/widget_data/src/obb.cpp

    #tracing
    src/editor_backend/tracing/src/ray_utils.cpp
    src/editor_backend/tracing/src/tracable_tracer.cpp
    src/editor_backend/tracing/src/widget_tracer.cpp

    # usd scenes
    src/editor_backend/scene/src/scene.cpp
    src/editor_backend/scene/src/poly_mesh.cpp

    # windowing
    src/windowing/input/src/user_input.cpp

    # persistence
    src/persistence/usd/src/usd_reader.cpp
    src/persistence/usd/src/msh_reader.cpp


    src/render_backend/camera/camera.cpp
    src/render_backend/camera/camera_updater.cpp
    src/render_backend/camera/fps_camera_updater.cpp
    src/render_backend/camera/mouse_camera_updater.cpp
    
    src/render_backend/test_renderers/line_renderer/test_line_renderer.cpp
    src/render_backend/test_renderers/circle_renderer/test_circle_renderer.cpp
    src/render_backend/test_renderers/mesh_renderer/mesh_renderer.cpp

    src/render_backend/renderers/grid_renderer.cpp
    src/render_backend/renderers/line_renderer.cpp
    src/render_backend/renderers/circle_renderer.cpp
    src/render_backend/renderers/triangle_renderer.cpp
    src/render_backend/renderers/triangle_shader.cpp


    src/windowing/window.cpp
    src/windowing/editor_window.cpp
    src/windowing/simulation_window.cpp
    
    src/runtime/app.cpp

)


target_include_directories(corelibs PUBLIC

    ${LLVM_INCLUDE_DIRS}
    ${CLANG_INCLUDE_DIRS}

    # graphics
    external/glad/include
    external/imgui
    external/imgui/backends

    # compute backend
    src/compute_backend/shader_utils/include
    src/compute_backend/simulation/include
    src/compute_backend/solvers/base/include
    src/compute_backend/solvers/ipc/algorithm/include
    src/compute_backend/solvers/ipc/builders/include
    src/compute_backend/solvers/ipc/core/include
    src/compute_backend/solvers/ipc/feasible_region/include
    src/compute_backend/shared_math/include
    src/compute_backend/shared_math/test/shared_test/

    #logging
    src/compute_backend/logging/include

    # system manager
    src/compute_backend/system_manager/include/

    src/compute_backend/dispatch_utilities/include
    src/compute_backend/compute_utilities/include
    src/compute_backend/compute_utilities/test

    # compute linker
    src/compute_linker/include
    src/compute_linker/test/test_source_files/include

    # editor
    src/editor_backend/algorithms/include
    src/editor_backend/editor/include
    src/editor_backend/widget_data/include
    src/editor_backend/widget_interaction/include
    src/editor_backend/widget_utils/include
    src/editor_backend/widgets/include
    src/editor_backend/tracing/include


    # data
    src/data/math/include
    src/data/3d/include
    src/data/math/test

    # io
    src/io/file_reader/include

    # windowing
    src/windowing/include
    src/windowing/input/include

    src/render_backend/base_renderer/include
    src/render_backend/camera/include

    # persistence
    src/persistence/usd/include
    
    # usd scene
    src/editor_backend/scene/include


    src/render_backend/shaders/debug/include

    src/render_backend/test_renderers/line_renderer/include
    src/render_backend/test_renderers/circle_renderer/include
    src/render_backend/test_renderers/mesh_renderer/include

    src/render_backend/utils/include

    src/experimental_sims/include


    src/render_backend/renderers/include


    src/runtime/include

)



target_link_libraries(corelibs PUBLIC
    OpenGL::GL
    glfw

    # Gmsh
    Gmsh::gmsh

    # USD
    usd
    usdGeom

    Eigen3::Eigen

    matplot
    
    clangAST
    clangASTMatchers
    clangBasic
    clangFrontend
    clangLex
    clangTooling
)


add_executable(vbd_physics
    src/main.cpp
)


target_link_libraries(vbd_physics PRIVATE
    corelibs

)

enable_testing()

add_executable(unit_tests

    # compute linker
    src/compute_linker/test/test_compute_linker.cpp
    src/compute_linker/test/test_clang_setup.cpp
    src/compute_linker/test/test_cpp_static_analyzer.cpp
    src/compute_linker/test/test_glsl_static_analyzer.cpp
    src/compute_linker/test/test_glsl_lexer.cpp

    # dispatch_utilities
    src/compute_backend/dispatch_utilities/test/test_compute_dispatcher.cpp

    # shared math
    src/compute_backend/shared_math/test/shared_math_test.cpp
    src/compute_backend/shared_math/test/double_math_test.cpp
    src/compute_backend/shared_math/test/gpu_double_math_test.cpp
    src/compute_backend/shared_math/test/test_ipc_potentials.cpp
    src/compute_backend/shared_math/test/test_ipc_derivatives.cpp
    src/compute_backend/shared_math/test/test_ipc_second_derivatives.cpp

    # io
    src/io/file_reader/test/test_file_reader.cpp

    # utils
    src/compute_backend/compute_utilities/test/test_compute_utils.cpp

    # ipc builders
    src/compute_backend/solvers/ipc/builders/test/test_ipc_utils.cpp
    src/compute_backend/solvers/ipc/builders/test/test_potential_builder.cpp
    src/compute_backend/solvers/ipc/builders/test/test_gradient_builder.cpp
    src/compute_backend/solvers/ipc/builders/test/test_hessian_module.cpp
    src/compute_backend/solvers/ipc/builders/test/test_line_search.cpp

    # ipc
    src/compute_backend/solvers/ipc/core/test/test_ipc_solver.cpp

    # algorithm
    src/compute_backend/solvers/ipc/algorithm/test/test_linearizer_minimizer.cpp
    src/compute_backend/solvers/ipc/algorithm/test/test_sparse_matrix_vector.cpp
)

target_link_libraries(unit_tests
    PRIVATE
        corelibs
        GTest::gtest
        GTest::gtest_main
        GTest::gmock

        Eigen3::Eigen

        clangAST
        clangASTMatchers
        clangBasic
        clangFrontend
        clangLex
        clangTooling
)

include(GoogleTest)
gtest_discover_tests(unit_tests)


target_compile_definitions(corelibs PUBLIC
    PROJECT_ROOT_DIR="${CMAKE_SOURCE_DIR}"
)

target_compile_options(corelibs PRIVATE -Wno-deprecated)
