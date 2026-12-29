# Parallelverse build for NVIDIA Jetson boards (ARM Linux, CUDA 12).
#
# The main CMakeLists.txt uses Madrona's own build, which downloads compilers
# and libraries that only exist for x86 Linux and macOS. This file compiles
# just the parts of Madrona the sim needs with the system compiler instead.
# See README.md in this folder.
cmake_minimum_required(VERSION 3.18)
project(ParallelverseJetson LANGUAGES C CXX)

set(REPO ${CMAKE_CURRENT_SOURCE_DIR}/..)
set(MADRONA_DIR ${REPO}/external/madrona CACHE PATH "Madrona with madrona-jetson.patch applied")
set(SIM2D_MAX_WAYPOINTS 64 CACHE STRING "Waypoints per robot capacity")
set(SIM2D_MAX_MAP_DIM 128 CACHE STRING "Largest map side in cells")

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(Threads REQUIRED)
find_package(nlohmann_json 3.2 REQUIRED)

file(READ ${MADRONA_DIR}/include/madrona/macros.hpp _macros)
if(NOT _macros MATCHES "__aarch64__")
    message(FATAL_ERROR "Apply jetson/madrona-jetson.patch to ${MADRONA_DIR} first (see jetson/README.md)")
endif()

set(MSRC ${MADRONA_DIR}/src)

# ---- Madrona: ECS core and CPU executor ----
add_library(madrona_jetson STATIC
    ${MSRC}/common/crash.cpp
    ${MSRC}/common/memory.cpp
    ${MSRC}/common/stack_alloc.cpp
    ${MSRC}/common/type_tracker.cpp
    ${MSRC}/common/hashmap.cpp
    ${MSRC}/common/table.cpp
    ${MSRC}/common/virtual.cpp
    ${MSRC}/common/tracing.cpp
    ${MSRC}/common/io.cpp
    ${MSRC}/core/state.cpp
    ${MSRC}/core/context.cpp
    ${MSRC}/core/base.cpp
    ${MSRC}/core/taskgraph.cpp
    ${MSRC}/mw/cpu_exec.cpp
)
target_include_directories(madrona_jetson PUBLIC ${MADRONA_DIR}/include)
target_compile_definitions(madrona_jetson PUBLIC
    MADRONA_LINUX=\(1\) MADRONA_MW_MODE=1 MADRONA_USE_TASK_GRAPH=1)
target_compile_options(madrona_jetson PUBLIC
    $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions -fno-rtti>)
target_link_libraries(madrona_jetson PUBLIC Threads::Threads)

# ---- The simulator ----
add_library(sim2d_core STATIC
    ${REPO}/src/sim.cpp ${REPO}/src/mgr.cpp ${REPO}/src/config.cpp
    ${REPO}/src/map.cpp ${REPO}/src/placement.cpp
    ${REPO}/src/floor_plan.cpp ${REPO}/src/heat_map.cpp
    ${REPO}/src/parcel_counter.cpp)
target_include_directories(sim2d_core PUBLIC ${REPO}/src)
target_compile_definitions(sim2d_core PUBLIC
    SIM2D_MAX_WAYPOINTS=${SIM2D_MAX_WAYPOINTS} SIM2D_MAX_MAP_DIM=${SIM2D_MAX_MAP_DIM})
target_link_libraries(sim2d_core PUBLIC madrona_jetson nlohmann_json::nlohmann_json)

# ---- GPU version ----
include(${REPO}/cmake/gpu.cmake)
sim2d_add_gpu(sim2d_core)

foreach(t collision_test backend_test floor_plan_test heat_map_test parcel_counter_test bench map_check)
    add_executable(sim2d_${t} ${REPO}/src/${t}.cpp)
    target_link_libraries(sim2d_${t} PRIVATE sim2d_core)
endforeach()

# ---- GUI app: built only if its libraries are installed ----
find_package(glfw3 QUIET)
find_package(OpenGL QUIET)
find_path(ZMQ_INCLUDE_DIR zmq.h)
find_library(ZMQ_LIBRARY zmq)
if(glfw3_FOUND AND OpenGL_FOUND AND ZMQ_INCLUDE_DIR AND ZMQ_LIBRARY)
    set(IMGUI_DIR ${REPO}/external/madrona/external/imgui)
    add_library(sim2d_imgui STATIC
        ${IMGUI_DIR}/imgui.cpp ${IMGUI_DIR}/imgui_draw.cpp
        ${IMGUI_DIR}/imgui_tables.cpp ${IMGUI_DIR}/imgui_widgets.cpp
        ${IMGUI_DIR}/backends/imgui_impl_glfw.cpp
        ${IMGUI_DIR}/backends/imgui_impl_opengl3.cpp)
    target_include_directories(sim2d_imgui PUBLIC ${IMGUI_DIR} ${IMGUI_DIR}/backends)
    target_link_libraries(sim2d_imgui PUBLIC glfw OpenGL::GL ${CMAKE_DL_LIBS})

    add_library(sim2d_msgs STATIC
        ${REPO}/third_party/nanopb/pb_common.c ${REPO}/third_party/nanopb/pb_encode.c
        ${REPO}/third_party/nanopb/pb_decode.c ${REPO}/gen/sim2d_msgs.pb.c)
    target_include_directories(sim2d_msgs PUBLIC ${REPO}/third_party/nanopb ${REPO}/gen)

    add_executable(parallelverse ${REPO}/src/app.cpp ${REPO}/src/bridge.cpp
        ${REPO}/src/window.cpp ${REPO}/src/map_view.cpp
        ${REPO}/src/floor_view.cpp ${REPO}/src/heat_view.cpp)
    target_include_directories(parallelverse PRIVATE ${ZMQ_INCLUDE_DIR})
    target_link_libraries(parallelverse PRIVATE sim2d_msgs sim2d_core sim2d_imgui ${ZMQ_LIBRARY})
else()
    message(STATUS "GUI app skipped: install libglfw3-dev, libgl1-mesa-dev and libzmq3-dev to build it")
endif()
