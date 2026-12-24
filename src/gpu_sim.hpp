/**
 * @file gpu_sim.hpp
 * @brief Plain interface to the CUDA step kernels in gpu_sim.cu.
 *
 * nvcc and the rest of the app may use different C++ standard libraries, so
 * only plain structs and pointers cross this line. Use GpuBackend instead of
 * calling these directly; it does the bookkeeping.
 */
#pragma once

#include <cstdint>

#include "types.hpp"

namespace sim2d {

/// One world as the GPU sees it: its map, its robots, and its robot grid.
struct GpuWorld {
    int32_t width, height;   ///< map size in cells
    float originX, originY;  ///< bottom-left corner (m)
    uint32_t cells;          ///< where the map starts in the shared map arrays
    uint32_t robots;         ///< slots in use: 0..robots-1
    float maxRadius;         ///< largest robot radius in this world (m)
    /**
     * The robot grid is a hash table: cell (x, y) uses entry
     * `(y & maskY) * (maskX + 1) + (x & maskX)`. Far-away cells may share an
     * entry. That is fine, because distances are checked anyway.
     */
    float invCell;           ///< 1 / robot grid cell side (1/m)
    int32_t maskX, maskY;    ///< grid size minus 1, in entries; sizes are powers of 2
    uint32_t heads;          ///< large worlds only: where the grid starts in GPU memory
};

/// A set of small worlds that are stepped by the same kernel launch.
struct GpuBatch {
    uint32_t first, count;   ///< range in the world list
    uint32_t threads;        ///< threads per world
    uint32_t sharedBytes;    ///< on-chip memory per world
};

/// Everything needed to build the simulation. The arrays are copied.
struct GpuSimDesc {
    float dt;                ///< seconds per step
    uint32_t numWorlds;
    uint32_t maxRobots;      ///< slots per world, below 65535
    const uint8_t *cells;    ///< all maps: 1 = wall
    const uint16_t *near;    ///< per map cell: bit per wall (or map edge) in its 3x3 block
    uint32_t numCells;
};

/// How the worlds are laid out now. Send again whenever robots are added.
struct GpuLayout {
    const GpuWorld *worlds;     ///< every world
    const uint32_t *active;     ///< slots in use, world by world
    uint32_t numActive;
    const uint32_t *smallWorlds; ///< worlds stepped in on-chip memory, by batch
    const GpuBatch *batches;
    uint32_t numBatches;
    const uint32_t *large;      ///< slots in use of worlds too large for that
    uint32_t numLarge;
    uint32_t numHeads;          ///< grid entries of the large worlds together
};

/// Limits shared by many robots.
struct GpuParams {
    float radius, vMax, aMax, omegaMax;
};

/// A robot to add. `params` is an index into the table of limits.
struct GpuSpawn {
    uint32_t slot, params, active;
    float x, y, theta;
};

/// Where one waypoint list goes. `path` picks its place in the path pool.
struct GpuPathCmd {
    uint32_t slot, path, first, count;
};

/// On-chip memory one world needs.
inline uint32_t gpuSharedBytes(uint32_t robots, uint32_t gridEntries)
{
    return robots * 44 + gridEntries * 4;
}

/**
 * Arrays in GPU memory, one entry per slot (`world * maxRobots + robot`), for
 * control code that runs on the same GPU.
 */
struct GpuArrays {
    Vec2 *velocities;        ///< write here: (linear m/s, angular rad/s)
    const Vec2 *positions;   ///< (x, y) in metres
    const Vec2 *motion;      ///< (heading in radians, speed in m/s)
    const uint32_t *flags;   ///< GpuFlag bits; ignore the other bits
    void *stream;            ///< the simulation's cudaStream_t
};

/// Bits of GpuArrays::flags. Same meaning as in RobotState.
enum GpuFlag : uint32_t {
    kGpuStopped = 1,
    kGpuCollided = 2,
    kGpuHitRobot = 4,
};

struct GpuSim;

/// True if an NVIDIA GPU can be used. Otherwise `why` says what is wrong.
bool gpuSimAvailable(const char **why);
/// Name of the GPU in use.
const char *gpuSimDevice();

/// Most on-chip memory a small world may use on this GPU (bytes).
uint32_t gpuSimMaxShared();

GpuSim *gpuSimCreate(const GpuSimDesc &desc);
void gpuSimDestroy(GpuSim *sim);

void gpuSimSetLayout(GpuSim *sim, const GpuLayout &layout);
void gpuSimSetParams(GpuSim *sim, const GpuParams *params, uint32_t n);

// Commands. Each slot may appear only once per call. The arrays may be
// reused as soon as the call returns.
void gpuSimSpawn(GpuSim *sim, const GpuSpawn *spawns, uint32_t n);
void gpuSimControl(GpuSim *sim, const uint32_t *slots, const ControlCmd *cmds, uint32_t n);
void gpuSimPaths(GpuSim *sim, const GpuPathCmd *cmds, uint32_t n,
                 const Vec2 *pts, uint32_t numPts, uint32_t numPaths);
/// Pinned host array for new (linear, angular) setpoints, one entry per slot.
/// Waits until the GPU has read the previous ones, so it is safe to fill.
Vec2 *gpuSimHostVelocities(GpuSim *sim);
/// Send that array. The next step applies it to every robot in velocity mode,
/// after all other commands. `used` lists the `n` slots in use.
void gpuSimSendVelocities(GpuSim *sim, const uint32_t *used, uint32_t n);
GpuArrays gpuSimArrays(GpuSim *sim);
/// The next step applies what gpuSimArrays().velocities holds by then.
void gpuSimUseDeviceVelocities(GpuSim *sim);

// Queue `n` steps. These return before the steps are done.
void gpuSimStep(GpuSim *sim, uint32_t n);
/// The same, and write all states to gpuSimStates() after the last one.
void gpuSimStepHostStates(GpuSim *sim, uint32_t n);

/// Wait for all queued work.
void gpuSimSync(GpuSim *sim);
/// Host array of every slot's state.
const RobotState *gpuSimStates(GpuSim *sim);
/// Queue an update of gpuSimStates(), for steps that did not write it.
void gpuSimFetch(GpuSim *sim);

}
