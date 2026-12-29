cmake_minimum_required(VERSION 3.18 FATAL_ERROR)
cmake_policy(VERSION 3.18)
include("${CMAKE_CURRENT_SOURCE_DIR}/external/madrona/cmake/madrona_init.cmake")

project(MultiWorldSim2D LANGUAGES C CXX)

include(setup)
# Madrona's own GPU backend is not used. Ours is in cmake/gpu.cmake.
set(MADRONA_DISABLE_CUDA ON)
include(dependencies)

add_subdirectory(external)

# Madrona needs fixed-size tables, so these are build-time capacities.
# The number of robots is not here: it is chosen when the app is launched.
set(SIM2D_MAX_WAYPOINTS 64 CACHE STRING "Waypoints per robot capacity")
set(SIM2D_MAX_MAP_DIM 128 CACHE STRING "Largest map side in cells")

find_package(nlohmann_json 3.2 REQUIRED)

add_library(sim2d_core STATIC
    src/sim.cpp src/sim.hpp
    src/mgr.cpp src/mgr.hpp src/step_pool.hpp
    src/config.cpp src/config.hpp
    src/map.cpp src/map.hpp
    src/placement.cpp src/world_spec.hpp
    src/floor_plan.cpp src/floor_plan.hpp
    src/heat_map.cpp src/heat_map.hpp
    src/parcel_counter.cpp src/parcel_counter.hpp
    src/geometry.hpp
    src/profile.hpp
    src/types.hpp
)

target_include_directories(sim2d_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_compile_definitions(sim2d_core PUBLIC
    SIM2D_MAX_WAYPOINTS=${SIM2D_MAX_WAYPOINTS}
    SIM2D_MAX_MAP_DIM=${SIM2D_MAX_MAP_DIM})

target_link_libraries(sim2d_core
    PUBLIC
        madrona_mw_core
        madrona_mw_cpu
        nlohmann_json::nlohmann_json
)

# GPU version (src/gpu_sim.cu), if CUDA is installed: -DSIM2D_GPU=AUTO/ON/OFF
include(cmake/gpu.cmake)
sim2d_add_gpu(sim2d_core)

add_executable(sim2d_collision_test src/collision_test.cpp)
target_link_libraries(sim2d_collision_test PRIVATE sim2d_core)

add_executable(sim2d_backend_test src/backend_test.cpp)
target_link_libraries(sim2d_backend_test PRIVATE sim2d_core)

add_executable(sim2d_floor_plan_test src/floor_plan_test.cpp)
target_link_libraries(sim2d_floor_plan_test PRIVATE sim2d_core)

add_executable(sim2d_parcel_counter_test src/parcel_counter_test.cpp)
target_link_libraries(sim2d_parcel_counter_test PRIVATE sim2d_core)

add_executable(sim2d_heat_map_test src/heat_map_test.cpp)
target_link_libraries(sim2d_heat_map_test PRIVATE sim2d_core)

# ---- GUI app (top-down view, ZeroMQ) ----
find_package(glfw3 REQUIRED)
find_package(OpenGL REQUIRED)

set(IMGUI_DIR ${CMAKE_CURRENT_SOURCE_DIR}/external/madrona/external/imgui)
add_library(sim2d_imgui STATIC
    ${IMGUI_DIR}/imgui.cpp
    ${IMGUI_DIR}/imgui_draw.cpp
    ${IMGUI_DIR}/imgui_tables.cpp
    ${IMGUI_DIR}/imgui_widgets.cpp
    ${IMGUI_DIR}/backends/imgui_impl_glfw.cpp
    ${IMGUI_DIR}/backends/imgui_impl_opengl3.cpp
)
target_include_directories(sim2d_imgui PUBLIC ${IMGUI_DIR} ${IMGUI_DIR}/backends)
target_link_libraries(sim2d_imgui PUBLIC glfw OpenGL::GL)

#  libzmq: find it on Linux and on Homebrew (Apple Silicon and Intel).
find_path(ZMQ_INCLUDE_DIR zmq.h HINTS /opt/homebrew/include /usr/local/include /usr/include)
find_library(ZMQ_LIBRARY zmq HINTS /opt/homebrew/lib /usr/local/lib /usr/lib)
if(NOT ZMQ_INCLUDE_DIR OR NOT ZMQ_LIBRARY)
    message(FATAL_ERROR "libzmq not found. Install it (macOS: brew install zeromq; Ubuntu: apt install libzmq3-dev)")
endif()

# ---- Messages: protobuf wire format via nanopb (plain C, vendored) ----
# nanopb has no C++ library dependency, so it works with Madrona's own libc++.
# The generated code in gen/ comes from proto/sim2d_msgs.proto (see tools/gen_msgs.sh).
add_library(sim2d_msgs STATIC
    third_party/nanopb/pb_common.c
    third_party/nanopb/pb_encode.c
    third_party/nanopb/pb_decode.c
    gen/sim2d_msgs.pb.c
)
target_include_directories(sim2d_msgs PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/nanopb
    ${CMAKE_CURRENT_SOURCE_DIR}/gen
)

add_executable(parallelverse
    src/app.cpp
    src/bridge.cpp src/bridge.hpp
    src/window.cpp src/window.hpp
    src/map_view.cpp src/map_view.hpp
    src/floor_view.cpp src/floor_view.hpp
    src/heat_view.cpp src/heat_view.hpp
)
target_include_directories(parallelverse PRIVATE ${ZMQ_INCLUDE_DIR})
target_link_libraries(parallelverse PRIVATE sim2d_msgs sim2d_core sim2d_imgui ${ZMQ_LIBRARY})

add_executable(sim2d_map_check src/map_check.cpp)
target_link_libraries(sim2d_map_check PRIVATE sim2d_core)

add_executable(sim2d_bench src/bench.cpp)
target_link_libraries(sim2d_bench PRIVATE sim2d_core)

# ---- API reference (optional): cmake --build build --target api_docs ----
find_package(Doxygen)
if(DOXYGEN_FOUND)
    add_custom_target(api_docs
        COMMAND ${CMAKE_COMMAND} -E make_directory ${CMAKE_CURRENT_SOURCE_DIR}/build/docs
        COMMAND ${DOXYGEN_EXECUTABLE} docs/Doxyfile
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
        COMMENT "Building the API reference in build/docs/html"
        VERBATIM)
endif()
