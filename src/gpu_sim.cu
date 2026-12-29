/**
 * @file gpu_sim.cu
 * @brief The simulation step as CUDA kernels.
 *
 * Same rules as the CPU systems in sim.cpp, arranged for the GPU. One step
 * has two phases:
 *
 * 1. Move each robot, then link it into the robot grid of its world.
 * 2. Check each robot against the robots in nearby grid cells. Without
 *    contact it takes its new position. With contact it keeps the old one
 *    and stops.
 *
 * Every robot writes only its own data, so the order in which robots run does
 * not matter.
 *
 * Worlds do not affect each other. worldKernel uses that: one block of
 * threads loads one world into on-chip memory, runs several steps there, and
 * writes the result back. Worlds too large for on-chip memory use moveKernel
 * and contactKernel instead, one launch of each per step. Both ways call the
 * same functions, so they give the same results.
 */
#include "gpu_sim.hpp"

#include <math.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cuda_runtime.h>

#include "geometry.hpp"
#include "profile.hpp"

namespace sim2d {

#define CHECK(call) check((call), __FILE__, __LINE__)
static void check(cudaError_t err, const char *file, int line)
{
    if (err == cudaSuccess) return;
    fprintf(stderr, "GPU error at %s:%d: %s\n", file, line, cudaGetErrorString(err));
    exit(1);
}

// Per robot: these bits, plus the index of its limits from bit kParamShift up.
enum : uint32_t {
    kStopped = kGpuStopped, kCollided = kGpuCollided, kHitRobot = kGpuHitRobot,
    kVelocity = 8,
    kHasGoal = 16,   ///< waypoint mode: `target` is the current waypoint
    kInactive = 32,
    kParamShift = 8,
};

/// Progress along a path. Only touched when a waypoint is reached.
struct alignas(16) PathState {
    int32_t next, count;
    uint32_t path;  ///< which path of the pool this robot uses
    uint32_t pad;
};

/// A robot after its move, linked to the next robot in the same grid entry.
struct alignas(16) Node {
    float x, y, radius;
    uint32_t next;
};

constexpr uint32_t kNone = 0xFFFF;

/// Arrays on the GPU, passed to every kernel. All per slot unless noted.
struct View {
    float2 *pos;         ///< x, y
    float2 *motion;      ///< theta, v
    float2 *target;      ///< current waypoint, or (linear, angular) setpoint
    uint32_t *flags;
    PathState *paths;
    float2 *points;      ///< path pool, limits::maxWaypoints per path
    float4 *params;      ///< table: radius, vMax, aMax, omegaMax
    GpuWorld *worlds;    ///< per world
    uint32_t *active;    ///< slots in use
    uint32_t *smallWorlds; ///< worlds stepped by worldKernel
    uint32_t *large;     ///< slots stepped by moveKernel and contactKernel
    Node *nodes;         ///< large worlds only
    uint32_t *heads;     ///< large worlds only: grid entries
    uint8_t *cells;      ///< per map cell
    uint16_t *near;      ///< per map cell
    float dt;
    uint32_t maxRobots;
};

/// Wrap an angle to (-pi, pi], as in sim.cpp.
__device__ __forceinline__ float wrapAngle(float a)
{
    const float pi = 3.14159265358979f;
    while (a > pi) a -= 2.f * pi;
    while (a < -pi) a += 2.f * pi;
    return a;
}

/// circleHitsCells(), with a one-read answer for the common case of no wall nearby.
__device__ __forceinline__ bool hitsWall(const View &s, const GpuWorld &w,
                                         float x, float y, float r)
{
    int32_t cx = (int32_t)floorf(x - w.originX);
    int32_t cy = (int32_t)floorf(y - w.originY);
    if (r < 0.99f && cx >= 0 && cy >= 0 && cx < w.width && cy < w.height &&
        s.near[w.cells + cy * w.width + cx] == 0) {
        return false;
    }
    return circleHitsCells(w.width, w.height, w.originX, w.originY,
                           s.cells + w.cells, x, y, r);
}

/// Phase 1 for one robot, up to its new position. `p` moves unless a wall is in the way.
__device__ __forceinline__ void moveRobot(const View &s, const GpuWorld &w,
                                          uint32_t slot, const float4 &lim,
                                          float2 &p, float2 &m, float2 &target,
                                          uint32_t &flags)
{
    const float dt = s.dt;
    flags &= ~kCollided;

    if (flags & kStopped) {
        m.y = 0.f;
        return;
    }
    if (flags & kVelocity) {
        // Ramp the speed toward the setpoint, then move.
        float v = fminf(fmaxf(target.x, -lim.y), lim.y);
        float dv = lim.z * dt;
        m.y += fminf(fmaxf(v - m.y, -dv), dv);
        float turn = fminf(fmaxf(target.y, -lim.w), lim.w);
        m.x = wrapAngle(m.x + turn * dt);
    } else if (flags & kHasGoal) {
        float dx = target.x - p.x, dy = target.y - p.y;
        float dist = sqrtf(dx * dx + dy * dy);
        bool reached = dist < 0.05f;
        if (isTurn(target.x)) {
            float left = wrapAngle(target.y - m.x);
            float most = lim.w * dt;
            m.x = wrapAngle(m.x + fminf(fmaxf(left, -most), most));
            m.y = 0.f;
            reached = fabsf(left) <= most;
            if (!reached) return;
        }
        if (reached) {
            // Reached. Fetch the next waypoint, if there is one.
            m.y = 0.f;
            PathState path = s.paths[slot];
            s.paths[slot].next = ++path.next;
            if (path.next < path.count) {
                target = s.points[(size_t)path.path * limits::maxWaypoints + path.next];
                s.target[slot] = target;
            } else {
                flags &= ~kHasGoal;
            }
            return;
        }
        // Turn toward the goal, and drive once roughly facing it.
        float err = wrapAngle(atan2f(dy, dx) - m.x);
        float max_turn = lim.w * dt;
        m.x = wrapAngle(m.x + fminf(fmaxf(err, -max_turn), max_turn));
        float speed = bs2d::trapezoidSpeed(dist, m.y, lim.y, lim.z, dt);
        m.y = fabsf(err) > 0.5f ? 0.f : speed;
    } else {
        m.y = 0.f;
        return;
    }

    float sn, cs;
    sincosf(m.x, &sn, &cs);
    float nx = p.x + cs * m.y * dt;
    float ny = p.y + sn * m.y * dt;
    if (hitsWall(s, w, nx, ny, lim.x)) {
        flags |= kStopped;
        m.y = 0.f;
    } else {
        p.x = nx;
        p.y = ny;
    }
}

__device__ __forceinline__ int32_t gridCell(float d, float inv)
{
    return (int32_t)floorf(d * inv);
}

/// Link a robot into its world's grid. Entries hold `stamp << 16 | robot`.
/// Entries from older steps are ignored by their stamp, so the grid never has
/// to be cleared between steps.
__device__ __forceinline__ void linkRobot(const GpuWorld &w, uint32_t *heads,
                                          uint32_t stamp, uint32_t robot,
                                          const float2 &p, float radius, Node &out)
{
    int32_t gx = gridCell(p.x - w.originX, w.invCell) & w.maskX;
    int32_t gy = gridCell(p.y - w.originY, w.invCell) & w.maskY;
    uint32_t old = atomicExch(&heads[gy * (w.maskX + 1) + gx], stamp << 16 | robot);
    out = Node { p.x, p.y, radius, (old >> 16) == stamp ? (old & 0xFFFF) : kNone };
}

/// Phase 2 for one robot: does it touch any other robot of its world?
__device__ __forceinline__ bool touchesRobot(const GpuWorld &w, const uint32_t *heads,
                                             const Node *nodes, uint32_t stamp,
                                             uint32_t robot, const Node &me)
{
    // Every robot that could touch this one has its centre within `reach`.
    // The margin covers rounding.
    float reach = (me.radius + w.maxRadius) * 1.0001f + 1e-3f +
                  (fabsf(me.x) + fabsf(me.y)) * 1e-6f;
    int32_t x0 = gridCell(me.x - reach - w.originX, w.invCell);
    int32_t x1 = gridCell(me.x + reach - w.originX, w.invCell);
    int32_t y0 = gridCell(me.y - reach - w.originY, w.invCell);
    int32_t y1 = gridCell(me.y + reach - w.originY, w.invCell);

    for (int32_t gy = y0; gy <= y1; gy++) {
        for (int32_t gx = x0; gx <= x1; gx++) {
            uint32_t head = heads[(gy & w.maskY) * (w.maskX + 1) + (gx & w.maskX)];
            uint32_t r = (head >> 16) == stamp ? (head & 0xFFFF) : kNone;
            while (r != kNone) {
                const Node &o = nodes[r];
                float dx = me.x - o.x, dy = me.y - o.y;
                float rr = me.radius + o.radius;
                if (dx * dx + dy * dy < rr * rr && r != robot) return true;
                r = o.next;
            }
        }
    }
    return false;
}

/// The state of one robot as the host sees it.
__device__ __forceinline__ RobotState makeState(const View &s, uint32_t slot,
                                                const float2 &p, const float2 &m,
                                                uint32_t f)
{
    PathState path = s.paths[slot];
    RobotState r;
    r.x = p.x;
    r.y = p.y;
    r.theta = m.x;
    r.v = m.y;
    r.next = (uint16_t)path.next;
    r.count = (uint16_t)path.count;
    r.stopped = (f & kStopped) != 0;
    r.collided = (f & kCollided) != 0;
    r.hitRobot = (f & kHitRobot) != 0;
    r.active = (f & kInactive) == 0;
    r.mode = (f & kVelocity) ? kModeVelocity : kModeWaypoint;
    r.pad[0] = r.pad[1] = r.pad[2] = 0;
    return r;
}

/**
 * Run `steps` steps of one small world per block, in on-chip memory.
 *
 * @param velocities  if not null: new setpoints, per slot, applied first
 * @param out         if not null: where to write the states, per slot
 */
__global__ void worldKernel(View s, uint32_t firstWorld, uint32_t steps,
                            const float2 *velocities, RobotState *out)
{
    const uint32_t world = s.smallWorlds[firstWorld + blockIdx.x];
    const GpuWorld w = s.worlds[world];
    const uint32_t base = world * s.maxRobots;
    const uint32_t n = w.robots;
    const uint32_t entries = (uint32_t)((w.maskX + 1) * (w.maskY + 1));
    const uint32_t me = threadIdx.x, threads = blockDim.x;

    // Size: gpuSharedBytes().
    extern __shared__ Node shared[];
    Node *nodes = shared;
    float2 *pos = (float2 *)(nodes + n);
    float2 *motion = pos + n;
    float2 *target = motion + n;
    uint32_t *flags = (uint32_t *)(target + n);
    uint32_t *heads = flags + n;

    for (uint32_t r = me; r < n; r += threads) {
        pos[r] = s.pos[base + r];
        motion[r] = s.motion[base + r];
        target[r] = s.target[base + r];
        uint32_t f = s.flags[base + r];
        if (velocities && (f & kVelocity)) {
            target[r] = velocities[base + r];
            s.target[base + r] = target[r];
            f &= ~(kStopped | kCollided | kHitRobot);
        }
        flags[r] = f;
    }
    for (uint32_t i = me; i < entries; i += threads) heads[i] = 0;
    __syncthreads();

    for (uint32_t stamp = 1; stamp <= steps; stamp++) {
        for (uint32_t r = me; r < n; r += threads) {
            uint32_t f = flags[r];
            if (f & kInactive) continue;
            const float4 lim = s.params[f >> kParamShift];
            float2 p = pos[r], m = motion[r], t = target[r];
            moveRobot(s, w, base + r, lim, p, m, t, f);
            motion[r] = m;
            target[r] = t;
            flags[r] = f;
            linkRobot(w, heads, stamp, r, p, lim.x, nodes[r]);
        }
        __syncthreads();
        for (uint32_t r = me; r < n; r += threads) {
            if (flags[r] & kInactive) continue;
            const Node node = nodes[r];
            if (touchesRobot(w, heads, nodes, stamp, r, node)) {
                motion[r].y = 0.f;
                flags[r] |= kStopped | kCollided | kHitRobot;
            } else {
                pos[r] = make_float2(node.x, node.y);
            }
        }
        __syncthreads();
    }

    for (uint32_t r = me; r < n; r += threads) {
        s.pos[base + r] = pos[r];
        s.motion[base + r] = motion[r];
        s.flags[base + r] = flags[r];
        if (out) out[base + r] = makeState(s, base + r, pos[r], motion[r], flags[r]);
    }
}

/// Phase 1 for the robots of large worlds.
__global__ void moveKernel(View s, uint32_t n, uint32_t stamp)
{
    uint32_t i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    uint32_t slot = s.large[i];
    uint32_t world = slot / s.maxRobots;
    const GpuWorld w = s.worlds[world];
    uint32_t f = s.flags[slot];
    if (f & kInactive) return;
    const uint32_t before = f;
    const float4 lim = s.params[f >> kParamShift];
    float2 p = s.pos[slot], m = s.motion[slot], t = s.target[slot];
    moveRobot(s, w, slot, lim, p, m, t, f);
    s.motion[slot] = m;
    if (f != before) s.flags[slot] = f;
    linkRobot(w, s.heads + w.heads, stamp, slot - world * s.maxRobots, p, lim.x,
              s.nodes[slot]);
}

/// Phase 2 for the robots of large worlds.
__global__ void contactKernel(View s, uint32_t n, uint32_t stamp)
{
    uint32_t i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    uint32_t slot = s.large[i];
    uint32_t world = slot / s.maxRobots;
    uint32_t base = world * s.maxRobots;
    if (s.flags[slot] & kInactive) return;
    const Node node = s.nodes[slot];
    const GpuWorld w = s.worlds[world];
    if (touchesRobot(w, s.heads + w.heads, s.nodes + base, stamp, slot - base, node)) {
        s.motion[slot].y = 0.f;
        s.flags[slot] |= kStopped | kCollided | kHitRobot;
    } else {
        s.pos[slot] = make_float2(node.x, node.y);
    }
}

/// Collect the states of `n` robots.
__global__ void stateKernel(View s, const uint32_t *slots, uint32_t n, RobotState *out)
{
    uint32_t i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    uint32_t slot = slots[i];
    out[slot] = makeState(s, slot, s.pos[slot], s.motion[slot], s.flags[slot]);
}

__global__ void spawnKernel(View s, const GpuSpawn *spawns, uint32_t n)
{
    uint32_t i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    GpuSpawn c = spawns[i];
    s.pos[c.slot] = make_float2(c.x, c.y);
    s.motion[c.slot] = make_float2(c.theta, 0.f);
    s.target[c.slot] = make_float2(0.f, 0.f);
    s.paths[c.slot] = PathState { 0, 0, 0, 0 };
    s.flags[c.slot] = c.params << kParamShift | (c.active ? 0 : (uint32_t)kInactive);
}

__global__ void controlKernel(View s, const uint32_t *slots, const ControlCmd *cmds,
                              uint32_t n)
{
    uint32_t i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    uint32_t slot = slots[i];
    ControlCmd c = cmds[i];
    uint32_t f = s.flags[slot];
    uint32_t mode = c.mode == kModeVelocity ? (uint32_t)kVelocity : 0;
    if (mode != (f & kVelocity)) {
        // A new mode drops the path and stops the robot.
        s.motion[slot].y = 0.f;
        s.paths[slot].next = s.paths[slot].count = 0;
        f = (f & ~(kVelocity | kHasGoal)) | mode;
    }
    if (mode) s.target[slot] = make_float2(c.linear, c.angular);
    s.flags[slot] = f & ~(kStopped | kCollided | kHitRobot);
}

/// New setpoints for the robots of large worlds.
__global__ void velocityKernel(View s, const float2 *perSlot, uint32_t n)
{
    uint32_t i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    uint32_t slot = s.large[i];
    uint32_t f = s.flags[slot];
    if (!(f & kVelocity)) return;
    s.target[slot] = perSlot[slot];
    s.flags[slot] = f & ~(kStopped | kCollided | kHitRobot);
}

__global__ void pathKernel(View s, const GpuPathCmd *cmds, const Vec2 *pts,
                           uint32_t n)
{
    uint32_t i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    GpuPathCmd c = cmds[i];
    for (uint32_t k = 0; k < c.count; k++) {
        Vec2 v = pts[c.first + k];
        s.points[(size_t)c.path * limits::maxWaypoints + k] = make_float2(v.x, v.y);
    }
    s.paths[c.slot] = PathState { 0, (int32_t)c.count, c.path, 0 };
    uint32_t f = s.flags[c.slot] & ~(kStopped | kCollided | kHitRobot | kHasGoal);
    // In velocity mode `target` holds the setpoint, so leave it alone.
    if (c.count && !(f & kVelocity)) {
        f |= kHasGoal;
        s.target[c.slot] = make_float2(pts[c.first].x, pts[c.first].y);
    }
    s.flags[c.slot] = f;
}

// ---------- host side ----------

constexpr uint32_t kBlock = 256;       ///< threads per block, except in worldKernel
constexpr uint32_t kStepsPerLaunch = 32; ///< keeps one launch short enough for desktops
static uint32_t blocks(uint32_t n) { return (n + kBlock - 1) / kBlock; }

struct GpuSim {
    View v {};
    cudaStream_t stream {};
    uint32_t numWorlds = 0, numHeads = 0, numActive = 0, numLarge = 0;
    uint32_t numPaths = 0, numParams = 0;
    size_t slots = 0;
    uint32_t stamp = 0;            ///< step number in the grid of the large worlds
    GpuBatch *batches = nullptr;
    uint32_t numBatches = 0;
    RobotState *states = nullptr;  ///< pinned host memory
    RobotState *statesDev = nullptr;
    Vec2 *velHost = nullptr;       ///< pinned: new setpoints, per slot
    Vec2 *velDev = nullptr;
    bool velPending = false;       ///< the next step starts by applying velDev
    // Pinned buffer that commands pass through on their way to the GPU.
    char *staging = nullptr;
    char *stagingDev = nullptr;
    size_t stagingBytes = 0;
};

template <typename T>
static T *allocGpu(size_t n)
{
    void *p = nullptr;
    size_t bytes = (n ? n : 1) * sizeof(T);
    cudaError_t err = cudaMalloc(&p, bytes);
    if (err != cudaSuccess) {
        fprintf(stderr, "Not enough GPU memory for %zu MB (%s). Use fewer worlds "
                "or robot slots.\n", bytes >> 20, cudaGetErrorString(err));
        exit(1);
    }
    CHECK(cudaMemset(p, 0, bytes));
    return (T *)p;
}

template <typename T>
static void upload(T *dst, const T *src, size_t n)
{
    if (n) CHECK(cudaMemcpy(dst, src, n * sizeof(T), cudaMemcpyHostToDevice));
}

/// Copy up to two arrays to the GPU and return where they are.
static void stage(GpuSim *g, const void *a, size_t na, const void *b, size_t nb,
                  const void **devA, const void **devB)
{
    gpuSimSync(g);  // the previous commands may still be read
    size_t offset = (na + 15) & ~(size_t)15, need = offset + nb;
    if (need > g->stagingBytes) {
        if (g->staging) {
            CHECK(cudaFreeHost(g->staging));
            CHECK(cudaFree(g->stagingDev));
        }
        g->stagingBytes = need * 3 / 2;
        CHECK(cudaHostAlloc((void **)&g->staging, g->stagingBytes, 0));
        g->stagingDev = allocGpu<char>(g->stagingBytes);
    }
    memcpy(g->staging, a, na);
    if (nb) memcpy(g->staging + offset, b, nb);
    CHECK(cudaMemcpyAsync(g->stagingDev, g->staging, need, cudaMemcpyHostToDevice,
                          g->stream));
    *devA = g->stagingDev;
    *devB = g->stagingDev + offset;
}

bool gpuSimAvailable(const char **why)
{
    int count = 0;
    cudaError_t err = cudaGetDeviceCount(&count);
    if (err == cudaSuccess && count > 0) return true;
    if (why) *why = err == cudaSuccess ? "no NVIDIA GPU found" : cudaGetErrorString(err);
    return false;
}

const char *gpuSimDevice()
{
    static cudaDeviceProp prop;
    int dev = 0;
    CHECK(cudaGetDevice(&dev));
    CHECK(cudaGetDeviceProperties(&prop, dev));
    return prop.name;
}

uint32_t gpuSimMaxShared()
{
    // Every GPU allows 48 KB per block. Most allow more if a kernel asks.
    static uint32_t bytes = 0;
    if (!bytes) {
        int dev = 0, most = 0;
        CHECK(cudaGetDevice(&dev));
        CHECK(cudaDeviceGetAttribute(&most, cudaDevAttrMaxSharedMemoryPerBlockOptin, dev));
        if (cudaFuncSetAttribute(worldKernel, cudaFuncAttributeMaxDynamicSharedMemorySize,
                                 most) != cudaSuccess) {
            cudaGetLastError();  // clear it
            CHECK(cudaDeviceGetAttribute(&most, cudaDevAttrMaxSharedMemoryPerBlock, dev));
        }
        bytes = (uint32_t)most;
    }
    return bytes;
}

GpuSim *gpuSimCreate(const GpuSimDesc &d)
{
    GpuSim *g = new GpuSim;
    g->numWorlds = d.numWorlds;
    g->slots = (size_t)d.numWorlds * d.maxRobots;
    CHECK(cudaStreamCreate(&g->stream));

    View &v = g->v;
    v.dt = d.dt;
    v.maxRobots = d.maxRobots;
    v.pos = allocGpu<float2>(g->slots);
    v.motion = allocGpu<float2>(g->slots);
    v.target = allocGpu<float2>(g->slots);
    v.flags = allocGpu<uint32_t>(g->slots);
    v.paths = allocGpu<PathState>(g->slots);
    v.active = allocGpu<uint32_t>(g->slots);
    v.smallWorlds = allocGpu<uint32_t>(d.numWorlds);
    v.worlds = allocGpu<GpuWorld>(d.numWorlds);
    v.cells = allocGpu<uint8_t>(d.numCells);
    v.near = allocGpu<uint16_t>(d.numCells);
    upload(v.cells, d.cells, d.numCells);
    upload(v.near, d.near, d.numCells);

    size_t bytes = (g->slots ? g->slots : 1) * sizeof(RobotState);
    CHECK(cudaHostAlloc((void **)&g->states, bytes, cudaHostAllocMapped));
    memset((void *)g->states, 0, bytes);
    return g;
}

void gpuSimDestroy(GpuSim *g)
{
    if (!g) return;
    gpuSimSync(g);
    View &v = g->v;
    void *arrays[] = { v.pos, v.motion, v.target, v.flags, v.paths, v.points,
                       v.params, v.worlds, v.active, v.smallWorlds, v.large,
                       v.nodes, v.heads, v.cells, v.near, g->statesDev,
                       g->velDev, g->stagingDev };
    for (void *p : arrays) CHECK(cudaFree(p));
    CHECK(cudaFreeHost(g->states));
    if (g->staging) CHECK(cudaFreeHost(g->staging));
    if (g->velHost) CHECK(cudaFreeHost(g->velHost));
    CHECK(cudaStreamDestroy(g->stream));
    free(g->batches);
    delete g;
}

void gpuSimSetLayout(GpuSim *g, const GpuLayout &l)
{
    gpuSimSync(g);
    View &v = g->v;
    upload(v.worlds, l.worlds, g->numWorlds);
    upload(v.active, l.active, l.numActive);
    g->numActive = l.numActive;

    uint32_t small = 0;
    for (uint32_t i = 0; i < l.numBatches; i++) small += l.batches[i].count;
    upload(v.smallWorlds, l.smallWorlds, small);
    g->batches = (GpuBatch *)realloc(g->batches, (l.numBatches + 1) * sizeof(GpuBatch));
    memcpy(g->batches, l.batches, l.numBatches * sizeof(GpuBatch));
    g->numBatches = l.numBatches;

    // Memory that only large worlds need.
    if (l.numLarge && !v.large) {
        v.large = allocGpu<uint32_t>(g->slots);
        v.nodes = allocGpu<Node>(g->slots);
    }
    upload(v.large, l.large, l.numLarge);
    g->numLarge = l.numLarge;
    if (l.numHeads > g->numHeads) {
        CHECK(cudaFree(v.heads));
        v.heads = allocGpu<uint32_t>(l.numHeads);
        g->numHeads = l.numHeads;
    }
}

void gpuSimSetParams(GpuSim *g, const GpuParams *params, uint32_t n)
{
    gpuSimSync(g);
    if (n > g->numParams) {
        CHECK(cudaFree(g->v.params));
        g->numParams = n * 2;
        g->v.params = allocGpu<float4>(g->numParams);
    }
    static_assert(sizeof(GpuParams) == sizeof(float4), "same layout");
    upload((GpuParams *)g->v.params, params, n);
}

void gpuSimSpawn(GpuSim *g, const GpuSpawn *spawns, uint32_t n)
{
    if (!n) return;
    const void *a, *b;
    stage(g, spawns, n * sizeof(*spawns), nullptr, 0, &a, &b);
    spawnKernel<<<blocks(n), kBlock, 0, g->stream>>>(g->v, (const GpuSpawn *)a, n);
    CHECK(cudaGetLastError());
}

void gpuSimControl(GpuSim *g, const uint32_t *slots, const ControlCmd *cmds, uint32_t n)
{
    if (!n) return;
    const void *a, *b;
    stage(g, slots, n * sizeof(*slots), cmds, n * sizeof(*cmds), &a, &b);
    controlKernel<<<blocks(n), kBlock, 0, g->stream>>>(
        g->v, (const uint32_t *)a, (const ControlCmd *)b, n);
    CHECK(cudaGetLastError());
}

static Vec2 *deviceVelocities(GpuSim *g)
{
    if (!g->velDev) g->velDev = allocGpu<Vec2>(g->slots);
    return g->velDev;
}

GpuArrays gpuSimArrays(GpuSim *g)
{
    return GpuArrays { deviceVelocities(g), (const Vec2 *)g->v.pos,
                       (const Vec2 *)g->v.motion, g->v.flags, g->stream };
}

static RobotState *deviceStates(GpuSim *g)
{
    if (!g->statesDev) g->statesDev = allocGpu<RobotState>(g->slots);
    return g->statesDev;
}

void gpuSimUseDeviceVelocities(GpuSim *g)
{
    deviceVelocities(g);
    g->velPending = true;
}

Vec2 *gpuSimHostVelocities(GpuSim *g)
{
    if (!g->velHost) {
        CHECK(cudaHostAlloc((void **)&g->velHost, (g->slots ? g->slots : 1) * sizeof(Vec2),
                            cudaHostAllocMapped));
    }
    gpuSimSync(g);
    return g->velHost;
}

void gpuSimSendVelocities(GpuSim *g, const uint32_t *used, uint32_t n)
{
    Vec2 *dev = deviceVelocities(g);
    auto send = [&](size_t first, size_t count) {
        CHECK(cudaMemcpyAsync(dev + first, g->velHost + first, count * sizeof(Vec2),
                              cudaMemcpyHostToDevice, g->stream));
    };
    if (n >= g->slots / 4) {
        send(0, g->slots);
    } else {
        // Few slots are in use: send each run of neighbouring ones.
        for (uint32_t i = 0, j; i < n; i = j) {
            for (j = i + 1; j < n && used[j] == used[j - 1] + 1;) j++;
            send(used[i], j - i);
        }
    }
    g->velPending = true;
}

void gpuSimPaths(GpuSim *g, const GpuPathCmd *cmds, uint32_t n,
                 const Vec2 *pts, uint32_t numPts, uint32_t numPaths)
{
    if (!n) return;
    if (numPaths > g->numPaths) {
        // Grow the path pool, keeping the paths already in it.
        uint32_t want = numPaths + numPaths / 2;
        if (want > g->slots) want = (uint32_t)g->slots;
        gpuSimSync(g);
        float2 *bigger = allocGpu<float2>((size_t)want * limits::maxWaypoints);
        if (g->numPaths) {
            CHECK(cudaMemcpy(bigger, g->v.points,
                             (size_t)g->numPaths * limits::maxWaypoints * sizeof(float2),
                             cudaMemcpyDeviceToDevice));
        }
        CHECK(cudaFree(g->v.points));
        g->v.points = bigger;
        g->numPaths = want;
    }
    const void *a, *b;
    stage(g, cmds, n * sizeof(*cmds), pts, numPts * sizeof(*pts), &a, &b);
    pathKernel<<<blocks(n), kBlock, 0, g->stream>>>(
        g->v, (const GpuPathCmd *)a, (const Vec2 *)b, n);
    CHECK(cudaGetLastError());
}

/// Queue `n` steps. If `out` is not null, the last one also writes all states there.
static void launchSteps(GpuSim *g, uint32_t n, RobotState *out)
{
    const float2 *vel = g->velPending ? (const float2 *)g->velDev : nullptr;
    g->velPending = false;
    for (uint32_t i = 0; i < g->numBatches; i++) {
        const GpuBatch &b = g->batches[i];
        for (uint32_t done = 0; done < n; done += kStepsPerLaunch) {
            uint32_t steps = n - done < kStepsPerLaunch ? n - done : kStepsPerLaunch;
            worldKernel<<<b.count, b.threads, b.sharedBytes, g->stream>>>(
                g->v, b.first, steps, done == 0 ? vel : nullptr,
                done + steps == n ? out : nullptr);
        }
    }
    if (g->numLarge) {
        uint32_t grid = blocks(g->numLarge);
        if (vel) {
            velocityKernel<<<grid, kBlock, 0, g->stream>>>(g->v, vel, g->numLarge);
        }
        for (uint32_t i = 0; i < n; i++) {
            // Stamps are 16 bits. When they run out, clear the grid and restart.
            if (++g->stamp > 0xFFFF) {
                CHECK(cudaMemsetAsync(g->v.heads, 0, g->numHeads * sizeof(uint32_t),
                                      g->stream));
                g->stamp = 1;
            }
            moveKernel<<<grid, kBlock, 0, g->stream>>>(g->v, g->numLarge, g->stamp);
            contactKernel<<<grid, kBlock, 0, g->stream>>>(g->v, g->numLarge, g->stamp);
        }
        if (out) {
            stateKernel<<<grid, kBlock, 0, g->stream>>>(g->v, g->v.large, g->numLarge, out);
        }
    }
    CHECK(cudaGetLastError());
}

void gpuSimStep(GpuSim *g, uint32_t n) { launchSteps(g, n, nullptr); }

/// True if copying the state array whole beats writing only the used slots.
static bool copyWhole(const GpuSim *g) { return g->numActive >= g->slots / 4; }

static void copyStates(GpuSim *g)
{
    CHECK(cudaMemcpyAsync(g->states, g->statesDev, g->slots * sizeof(RobotState),
                          cudaMemcpyDeviceToHost, g->stream));
}

static RobotState *mappedStates(GpuSim *g)
{
    RobotState *p = nullptr;
    CHECK(cudaHostGetDevicePointer((void **)&p, g->states, 0));
    return p;
}

void gpuSimStepHostStates(GpuSim *g, uint32_t n)
{
    if (copyWhole(g)) {
        launchSteps(g, n, deviceStates(g));
        copyStates(g);
    } else {
        launchSteps(g, n, mappedStates(g));
    }
}

void gpuSimSync(GpuSim *g) { CHECK(cudaStreamSynchronize(g->stream)); }

const RobotState *gpuSimStates(GpuSim *g) { return g->states; }

void gpuSimFetch(GpuSim *g)
{
    if (!g->numActive) return;
    bool whole = copyWhole(g);
    stateKernel<<<blocks(g->numActive), kBlock, 0, g->stream>>>(
        g->v, g->v.active, g->numActive,
        whole ? deviceStates(g) : mappedStates(g));
    CHECK(cudaGetLastError());
    if (whole) copyStates(g);
}

}
