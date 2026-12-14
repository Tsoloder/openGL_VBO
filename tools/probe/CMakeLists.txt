cmake_minimum_required(VERSION 3.16)
project(meshview_probe LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

find_package(X11 REQUIRED)
find_package(OpenGL REQUIRED)

add_executable(meshview_probe probe.cpp)

target_link_libraries(meshview_probe PRIVATE
    X11::X11
    OpenGL::GL
)

# XRandR 可选：只影响刷新率与模式列表的上报，缺了也能跑
find_library(XRANDR_LIBRARY NAMES Xrandr)
if(XRANDR_LIBRARY)
    target_link_libraries(meshview_probe PRIVATE ${XRANDR_LIBRARY})
    target_compile_definitions(meshview_probe PRIVATE HAVE_XRANDR)
    message(STATUS "XRandR: 已启用（会上报刷新率与模式表）")
else()
    message(WARNING "XRandR: 未找到 libXrandr，刷新率将无法上报。装 libxrandr-dev 后重编")
endif()

# 有些发行版的 libGL 是 GLVND，需要额外链接 GLdispatch（一般由 OpenGL::GL 带出）
if(UNIX AND NOT APPLE)
    target_link_libraries(meshview_probe PRIVATE ${CMAKE_DL_LIBS} m)
endif()

install(TARGETS meshview_probe RUNTIME DESTINATION bin)