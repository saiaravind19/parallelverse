# GPU version

Parallelverse can run the simulation on an NVIDIA GPU. It follows the same
rules as the CPU version and gives the same results, apart from rounding.

```bash
./parallelverse ../scenes/sample.json --gpu     # the app
./sim2d_bench 1024 300 1000 300 --gpu           # speed test
./sim2d_bench 16 300 400 300 --compare          # CPU and GPU side by side
./sim2d_backend_test --gpu                      # correctness test
```

Use the GPU for many worlds or many robots. One world with a few robots is too
little work to keep a GPU busy.

## Building

`cmake` turns GPU support on by itself when it finds CUDA 11.5 or newer.

| Setting | Meaning |
|---|---|
| `-DSIM2D_GPU=AUTO` | the default. `ON` stops if it cannot be built, `OFF` leaves it out |
| `-DSIM2D_GPU_ARCHS="86;89"` | GPU types to build for: 72 Xavier, 75 RTX 20, 86 RTX 30, 89 RTX 40, 120 RTX 50 (needs CUDA 12.8) |
| `-DSIM2D_GPU_HOST_CXX=g++-12` | the C++ compiler `nvcc` uses |

The commands for each system are in the main [README](../README.md#build). An
RTX 50 runs best with CUDA 12.8 or newer from NVIDIA's website. If `cmake` finds
no C++ compiler that `nvcc` accepts, see `build/gpu_check/check.log`.

| Target | State |
|---|---|
| AGX Xavier, CUDA 12.2, Ubuntu 24.04 container | built and tested |
| x86 Linux with RTX 20, 30, 40 | the GPU code compiles for these cards; **not run yet** |
| RTX 50, Windows | not tried |

## How it works

- `src/gpu_sim.cu` holds all CUDA code. `src/gpu_sim.hpp` is its interface.
- `src/gpu_backend.cpp` collects the commands sent between two steps and
  uploads them together.
- `Manager` uses either the GPU or Madrona's CPU executor.

**One world per block.** Worlds do not affect each other. So each block of GPU
threads loads one world into on-chip memory, runs up to 32 steps there, and
writes the result back. This avoids most traffic to main memory, which is what
limits speed. It works for worlds of up to about 2000 robots on the Xavier,
which has 96 KB per block. Larger worlds use two ordinary kernels per step,
which is slower but follows the same rules. To test that path with any world,
set the environment variable `SIM2D_GPU_ONCHIP_LIMIT=0`.

**Robot grid.** Each step puts the robots into a grid, and each robot checks
only the grid cells near it, not every other robot.

**States are copied only when asked for.** `Manager::step()` returns at once.
Reading a robot state waits for the GPU and copies the states to the host.
That copy is most of the cost of a step, so:

- To advance several steps, call `step(n)` instead of `step()` `n` times.
- To control robots every step from the host, use `setVelocities()`, not one
  `setVelocity()` call per robot.
- For the highest speed, run the control code on the GPU too (below).

## Control code on the same GPU

`Manager::gpuArrays()` gives pointers to the robots' positions, headings,
speeds and flags in GPU memory, and to an array for new velocities. Nothing is
copied to the host.

```cpp
// policy.cu, compiled with nvcc
__global__ void policy(sim2d::GpuArrays a, uint32_t slots)
{
    uint32_t i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= slots) return;
    bool blocked = a.flags[i] & sim2d::kGpuStopped;
    a.velocities[i] = { blocked ? -1.f : 1.f, 0.2f };  // m/s, rad/s
}

// each step, with the robots in velocity mode:
policy<<<(slots + 255) / 256, 256, 0, (cudaStream_t)a.stream>>>(a, slots);
mgr.stepOnGpu();
```

Entry `i` is robot `i % maxRobots()` of world `i / maxRobots()`.

## Limits

- At most 65,534 robots per world.
- One GPU per process.
- After an unsupported call or a lack of GPU memory, the program stops with a
  message.
