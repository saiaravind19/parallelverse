/**
 * @file gpu_fn.hpp
 * @brief `SIM2D_FN` marks functions that both the CPU code and gpu_sim.cu call.
 */
#pragma once

#ifdef __CUDACC__
#define SIM2D_FN __host__ __device__
#else
#define SIM2D_FN
#endif
