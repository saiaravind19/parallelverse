# GPU support: compiles src/gpu_sim.cu with nvcc and adds it to a target.
# Used by the main CMakeLists.txt and by jetson/CMakeLists.txt:
#
#   include(cmake/gpu.cmake)          # looks for CUDA, sets SIM2D_GPU_ENABLED
#   sim2d_add_gpu(sim2d_core)         # does nothing when SIM2D_GPU_ENABLED is off
#
# nvcc is run as a plain command, not through CMake's CUDA language. Two reasons:
# - The compile sees only the flags written here. Madrona's clang and libc++
#   options cannot reach it (nvcc needs g++ and the system's C++ library).
# - With the CUDA language, CMake would also link the programs with g++ and
#   libstdc++, which does not match Madrona's libc++.
# So gpu_sim.hpp must stay a plain interface: C types and pointers only.
#
# Settings (cmake -D...):
#   SIM2D_GPU           AUTO (default), ON (stop if it cannot be built) or OFF
#   SIM2D_GPU_ARCHS     GPU types, for example "86" or "75;86;89". Empty: see below
#   SIM2D_GPU_HOST_CXX  g++ for nvcc to use. Empty: the first one that works
#   SIM2D_GPU_FLAGS     extra nvcc flags
#   SIM2D_NVCC          path of nvcc, if it is not found by itself

set(SIM2D_GPU AUTO CACHE STRING "GPU support: AUTO, ON or OFF")
set_property(CACHE SIM2D_GPU PROPERTY STRINGS AUTO ON OFF)
set(SIM2D_GPU_ARCHS "" CACHE STRING "GPU types to build for (75 = RTX 20, 86 = RTX 30, 89 = RTX 40, 120 = RTX 50, 72 = Xavier)")
set(SIM2D_GPU_HOST_CXX "" CACHE STRING "C++ compiler for nvcc to use (empty: choose one)")
set(SIM2D_GPU_FLAGS "" CACHE STRING "Extra nvcc flags")

set(SIM2D_REPO_DIR ${CMAKE_CURRENT_LIST_DIR}/..)
get_filename_component(SIM2D_REPO_DIR ${SIM2D_REPO_DIR} ABSOLUTE)

# No GPU: an error if the user asked for it, else one line of output.
macro(sim2d_no_gpu reason)
    if(SIM2D_GPU STREQUAL "AUTO")
        message(STATUS "GPU support: off (${reason})")
    else()
        message(FATAL_ERROR "SIM2D_GPU=${SIM2D_GPU}, but ${reason}")
    endif()
    return()
endmacro()

# Finds nvcc, a C++ compiler it accepts and the GPU types to build for.
# Sets SIM2D_GPU_ENABLED and SIM2D_NVCC_COMMAND (nvcc with all its flags).
function(sim2d_find_gpu)
    set(SIM2D_GPU_ENABLED OFF PARENT_SCOPE)
    string(TOUPPER "${SIM2D_GPU}" mode)
    if(mode STREQUAL "AUTO")
        set(SIM2D_GPU AUTO)
        if(APPLE)
            return()  # there is no CUDA for macOS
        endif()
    elseif(NOT SIM2D_GPU)
        return()
    endif()

    # ---- nvcc ----
    if(NOT SIM2D_NVCC AND DEFINED ENV{CUDACXX})
        set(SIM2D_NVCC $ENV{CUDACXX} CACHE FILEPATH "CUDA compiler")
    endif()
    find_program(SIM2D_NVCC nvcc
        HINTS ${CUDAToolkit_ROOT} ENV CUDA_HOME ENV CUDA_PATH
        PATHS /usr/local/cuda /opt/cuda
        PATH_SUFFIXES bin
        DOC "CUDA compiler")
    if(NOT SIM2D_NVCC)
        sim2d_no_gpu("no CUDA compiler found")
    endif()
    execute_process(COMMAND ${SIM2D_NVCC} --version
        OUTPUT_VARIABLE out ERROR_VARIABLE out RESULT_VARIABLE failed)
    if(failed OR NOT out MATCHES "release ([0-9]+\\.[0-9]+)")
        sim2d_no_gpu("${SIM2D_NVCC} does not run")
    endif()
    set(version ${CMAKE_MATCH_1})
    # Older versions lack C++17 or the RTX 30 cards. RTX 40 is known from 11.8.
    if(version VERSION_LESS 11.5)
        sim2d_no_gpu("CUDA ${version} is too old, 11.5 or newer is needed")
    endif()

    # ---- GPU types ----
    execute_process(COMMAND ${SIM2D_NVCC} --list-gpu-code
        OUTPUT_VARIABLE out ERROR_QUIET)
    string(REGEX MATCHALL "sm_[0-9]+" known "${out}")
    if(SIM2D_GPU_ARCHS)
        string(REGEX MATCHALL "[0-9]+" archs "${SIM2D_GPU_ARCHS}")
        foreach(a ${archs})
            if(NOT "sm_${a}" IN_LIST known)
                message(FATAL_ERROR "SIM2D_GPU_ARCHS: CUDA ${version} cannot build for sm_${a}")
            endif()
        endforeach()
    else()
        if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64|ARM64")
            set(wanted 72)            # AGX Xavier. Dropped by CUDA 13.
        else()
            set(wanted 75 86 89 120)  # RTX 20, 30, 40, 50 (50 needs CUDA 12.8)
        endif()
        set(archs)
        foreach(a ${wanted})
            if("sm_${a}" IN_LIST known)
                list(APPEND archs ${a})
            endif()
        endforeach()
    endif()
    if(NOT archs)
        sim2d_no_gpu("CUDA ${version} cannot build for the default GPU, set SIM2D_GPU_ARCHS")
    endif()

    # Machine code for every type, and PTX for the oldest one. The driver
    # compiles the PTX for newer GPUs that are not in the list.
    list(SORT archs COMPARE NATURAL)
    set(flags)
    foreach(a ${archs})
        list(APPEND flags "--generate-code=arch=compute_${a},code=sm_${a}")
    endforeach()
    list(GET archs 0 oldest)
    list(APPEND flags "--generate-code=arch=compute_${oldest},code=compute_${oldest}")

    # ---- Flags ----
    # C++17 works with every CUDA version from 11 to 13. The other option lets
    # GPU code call constexpr functions such as std::max.
    list(APPEND flags -std=c++17 --expt-relaxed-constexpr)
    if(WIN32)
        list(APPEND flags -Xcompiler=/MD$<$<CONFIG:Debug>:d>)
    else()
        # Keep the object free of libstdc++: no exceptions or RTTI, like Madrona,
        # and no sized delete, which Madrona's own operator delete does not have.
        list(APPEND flags -Xcompiler=-fPIC,-fno-exceptions,-fno-rtti,-fno-sized-deallocation)
    endif()
    separate_arguments(extra NATIVE_COMMAND "${SIM2D_GPU_FLAGS}")
    list(APPEND flags ${extra})

    # Keep NVCC_PREPEND_FLAGS from configure time, so that a later build from
    # another shell gives the same result.
    if(DEFINED ENV{NVCC_PREPEND_FLAGS})
        set(SIM2D_NVCC_PREPEND_FLAGS "$ENV{NVCC_PREPEND_FLAGS}" CACHE STRING
            "NVCC_PREPEND_FLAGS seen when configuring" FORCE)
    endif()
    set(nvcc ${SIM2D_NVCC})
    if(SIM2D_NVCC_PREPEND_FLAGS)
        set(nvcc ${CMAKE_COMMAND} -E env
            "NVCC_PREPEND_FLAGS=${SIM2D_NVCC_PREPEND_FLAGS}" ${SIM2D_NVCC})
    endif()

    # ---- C++ compiler ----
    # Each CUDA version accepts only some g++ versions, so try them on a small
    # file. "default" lets nvcc choose: g++ from PATH, or cl on Windows.
    if(SIM2D_GPU_HOST_CXX)
        set(candidates ${SIM2D_GPU_HOST_CXX})
    elseif("${SIM2D_NVCC_PREPEND_FLAGS} $ENV{NVCC_APPEND_FLAGS}" MATCHES "-ccbin|--compiler-bindir")
        set(candidates default)
    elseif(DEFINED ENV{CUDAHOSTCXX})
        set(candidates $ENV{CUDAHOSTCXX})
    elseif(WIN32)
        set(candidates default)
    else()
        set(candidates default g++-15 g++-14 g++-13 g++-12 g++-11 g++-10)
    endif()

    set(key "${nvcc};${version};${flags};${candidates}")
    if(NOT "${key}" STREQUAL "${SIM2D_GPU_CHECK_KEY}")
        set(dir ${CMAKE_BINARY_DIR}/gpu_check)
        file(MAKE_DIRECTORY ${dir})
        file(WRITE ${dir}/check.cu "
#include <cuda_runtime.h>
#include <cstdint>
#include <cstdlib>
template <typename T> __global__ void add(T *p) { atomicAdd(p, T(1)); }
int check(int32_t *p) { add<<<1, 1>>>(p); return (int)cudaGetLastError(); }
")
        # The check does not depend on the build type.
        string(GENEX_STRIP "${flags}" check_flags)
        set(found "")
        set(log "")
        foreach(cxx ${candidates})
            set(ccbin)
            if(NOT cxx STREQUAL "default")
                unset(SIM2D_GPU_TRY_CXX CACHE)
                find_program(SIM2D_GPU_TRY_CXX ${cxx})
                set(ccbin -ccbin ${SIM2D_GPU_TRY_CXX})
                if(NOT SIM2D_GPU_TRY_CXX)
                    string(APPEND log "${cxx}: not found\n")
                    continue()
                endif()
            endif()
            execute_process(
                COMMAND ${nvcc} ${ccbin} ${check_flags} -c check.cu -o check.o
                WORKING_DIRECTORY ${dir}
                OUTPUT_VARIABLE out ERROR_VARIABLE out RESULT_VARIABLE failed)
            if(NOT failed)
                set(found ${cxx})
                break()
            endif()
            string(APPEND log "${cxx}: ${out}\n")
        endforeach()
        unset(SIM2D_GPU_TRY_CXX CACHE)
        if(NOT found)
            file(WRITE ${dir}/check.log "${log}")
            sim2d_no_gpu("CUDA ${version} accepts none of the C++ compilers here, see ${dir}/check.log")
        endif()
        set(SIM2D_GPU_CHECK_CXX "${found}" CACHE INTERNAL "")
        set(SIM2D_GPU_CHECK_CCBIN "${ccbin}" CACHE INTERNAL "")
        set(SIM2D_GPU_CHECK_KEY "${key}" CACHE INTERNAL "")
    endif()

    # ---- CUDA runtime library ----
    if(NOT CUDAToolkit_ROOT)
        get_filename_component(CUDAToolkit_ROOT ${SIM2D_NVCC} DIRECTORY)
        get_filename_component(CUDAToolkit_ROOT ${CUDAToolkit_ROOT} DIRECTORY)
    endif()
    find_package(CUDAToolkit QUIET)
    if(NOT TARGET CUDA::cudart_static)
        sim2d_no_gpu("the static CUDA runtime library was not found")
    endif()

    string(REPLACE ";" ", " text "${archs}")
    message(STATUS "GPU support: on (CUDA ${version}, sm: ${text}, C++ compiler: ${SIM2D_GPU_CHECK_CXX})")
    set(SIM2D_NVCC_COMMAND ${nvcc} ${SIM2D_GPU_CHECK_CCBIN} ${flags} PARENT_SCOPE)
    set(SIM2D_GPU_ENABLED ON PARENT_SCOPE)
endfunction()

sim2d_find_gpu()

# Adds the GPU version to a static library target. Call it from the folder
# that creates the target.
function(sim2d_add_gpu target)
    if(NOT SIM2D_GPU_ENABLED)
        return()
    endif()
    set(src ${SIM2D_REPO_DIR}/src)
    set(obj ${CMAKE_CURRENT_BINARY_DIR}/gpu_sim${CMAKE_CXX_OUTPUT_EXTENSION})
    file(GLOB headers CONFIGURE_DEPENDS ${src}/*.hpp ${src}/*.h ${src}/*.inl ${src}/*.cuh)
    add_custom_command(OUTPUT ${obj}
        COMMAND ${SIM2D_NVCC_COMMAND}
            $<IF:$<CONFIG:Debug>,-g,-O3>
            $<$<CONFIG:Release>:-DNDEBUG>
            -I${src}
            -DSIM2D_GPU=1
            -DSIM2D_MAX_WAYPOINTS=${SIM2D_MAX_WAYPOINTS}
            -DSIM2D_MAX_MAP_DIM=${SIM2D_MAX_MAP_DIM}
            -c ${src}/gpu_sim.cu -o ${obj}
        DEPENDS ${src}/gpu_sim.cu ${headers}
        COMMENT "Compiling src/gpu_sim.cu with nvcc"
        COMMAND_EXPAND_LISTS VERBATIM)
    set_source_files_properties(${obj} PROPERTIES EXTERNAL_OBJECT ON GENERATED ON)
    target_sources(${target} PRIVATE ${obj} ${src}/gpu_backend.cpp)
    target_compile_definitions(${target} PUBLIC SIM2D_GPU=1)
    target_link_libraries(${target} PUBLIC CUDA::cudart_static)
endfunction()
