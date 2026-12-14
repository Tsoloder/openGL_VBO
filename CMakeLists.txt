cmake_minimum_required(VERSION 3.16)
project(CFDViewer LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

if(MSVC)
    add_compile_options(/W3 /utf-8 /DNOMINMAX /D_CRT_SECURE_NO_WARNINGS)
else()
    add_compile_options(-Wall -Wextra -Wno-unused-parameter)
endif()

# ---------------------------------------------------------------------------
# 核心静态库：不依赖 Qt、不依赖 GL、不依赖窗口系统
# ---------------------------------------------------------------------------
add_library(meshview_core STATIC
    src/core/types.cpp
    src/pack/mapped_file.cpp
    src/pack/pack_io.cpp
    src/geom/octree.cpp
    src/geom/lod.cpp
    src/geom/edge_lines.cpp
    src/geom/quality.cpp
    src/select/selection.cpp
    src/select/bvh.cpp
    src/select/stats.cpp
    src/preprocess/gen_grid.cpp
    src/render/gl_loader.cpp
    src/render/gl33_device.cpp
    src/render/geom_pool.cpp
    src/render/picker.cpp
    src/render/scheduler.cpp
    src/io/openfoam.cpp
    src/io/hdf5_lite.cpp
    src/io/cgns.cpp
    src/preprocess/openfoam_pack.cpp
    src/io/stl.cpp
)

target_include_directories(meshview_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

# ---------------------------------------------------------------------------
# 离线预处理工具
# ---------------------------------------------------------------------------
add_executable(preprocess
    tools/preprocess/main.cpp
)
target_link_libraries(preprocess PRIVATE meshview_core)

# ---------------------------------------------------------------------------
# 包结构检查工具（排查数据侧用）
# ---------------------------------------------------------------------------
add_executable(dump_pack
    tools/dump/main.cpp
)
target_link_libraries(dump_pack PRIVATE meshview_core)

# ---------------------------------------------------------------------------
# HDF5 结构检查工具（调试 CGNS 读取用）
# ---------------------------------------------------------------------------
add_executable(h5dump_lite
    tools/h5dump/main.cpp
)
target_link_libraries(h5dump_lite PRIVATE meshview_core)

# ---------------------------------------------------------------------------
# 测试
# ---------------------------------------------------------------------------
add_executable(mvw_tests
    tests/test_main.cpp
)
target_link_libraries(mvw_tests PRIVATE meshview_core)

enable_testing()
add_test(NAME core_tests COMMAND mvw_tests)

# ---------------------------------------------------------------------------
# Qt 宿主（找不到 Qt5 就自动跳过）
# ---------------------------------------------------------------------------
find_package(Qt5 COMPONENTS Core Gui Widgets QUIET)
if(Qt5_FOUND)
    add_executable(cfdviewer
        app/main.cpp
        app/viewer_widget.cpp
        app/viewer_widget.h
        app/display_panel.cpp
        app/display_panel.h
    )
    set_target_properties(cfdviewer PROPERTIES AUTOMOC ON)
    target_link_libraries(cfdviewer PRIVATE
        meshview_core
        Qt5::Core Qt5::Gui Qt5::Widgets
    )
    if(WIN32)
        target_link_libraries(cfdviewer PRIVATE opengl32)
    endif()
    message(STATUS "Qt5 已找到，构建 cfdviewer")
else()
    message(STATUS "Qt5 未找到，跳过 cfdviewer")
endif()

# ---------------------------------------------------------------------------
# 图形能力探针（仅 POSIX + X11，Windows 上自动跳过）
# ---------------------------------------------------------------------------
if(UNIX AND NOT APPLE)
    add_subdirectory(tools/probe)
endif()