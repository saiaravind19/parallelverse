/**
 * @file gpu_backend.hpp
 * @brief Runs the batch simulation on an NVIDIA GPU, for sim2d::Manager.
 *
 * Collects the commands sent between two steps, uploads them in bulk, and
 * launches the kernels in gpu_sim.cu. Robot states are copied back only when
 * the host asks for them.
 */
#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <vector>

#include "gpu_sim.hpp"
#include "world_spec.hpp"

namespace sim2d {

/// The simulation on the GPU. One per process is enough: it holds every world.
class GpuBackend {
public:
    /**
     * @param dt        seconds per step
     * @param maxRobots robot slots per world
     * @param worlds    maps and starting robots
     *
     * Stops the program with a message if there is no usable GPU.
     */
    GpuBackend(float dt, int32_t maxRobots, const std::vector<WorldSpec> &worlds);
    ~GpuBackend();
    GpuBackend(const GpuBackend &) = delete;
    GpuBackend &operator=(const GpuBackend &) = delete;

    // Commands for the next step. A newer command for the same robot
    // replaces the older one. They are applied in this order: spawns,
    // controls, waypoints.
    void spawn(size_t slot, const SpawnCmd &cmd, bool active = true);
    void setControl(size_t slot, const ControlCmd &cmd);
    void setWaypoints(size_t slot, const std::vector<Vec2> &pts);

    /// Setpoint for every robot in velocity mode, for the next step. One entry
    /// per slot. Commands sent before and after it keep their order.
    void setVelocities(const Vec2 *perSlot);

    /// Arrays in GPU memory for control code on the same GPU. See stepOnGpu().
    GpuArrays arrays() { return gpuSimArrays(sim_); }

    /// Queue `n` steps. The commands above apply to the first one.
    void step(uint32_t n);
    /// Queue `n` steps. The first applies the setpoints in arrays().velocities.
    void stepOnGpu(uint32_t n);
    /// Wait until every queued step is done.
    void sync();
    /// State of every slot after the last step. Waits for it if needed.
    const RobotState *states();

private:
    void flushCommands();
    /// Size the robot grids and decide how each world is stepped.
    void updateLayout();
    /// Index of these limits in the shared table, which grows if they are new.
    uint32_t paramsId(const GpuParams &p);

    GpuSim *sim_ = nullptr;
    int32_t maxRobots_;
    std::vector<GpuWorld> worlds_;
    std::vector<uint32_t> pathOf_;     ///< per slot: its place in the path pool
    uint32_t numPaths_ = 0;
    std::vector<GpuParams> params_;
    std::map<std::array<float, 4>, uint32_t> paramsIds_;
    bool paramsChanged_ = false, layoutChanged_ = true;
    std::vector<uint32_t> active_;     ///< slots in use
    /// How far the host copy of the states is.
    enum class HostStates { Old, OnTheWay, Ready } hostStates_ = HostStates::Ready;
    bool readEveryStep_ = false;       ///< the host read the states after the last step

    /// Queued commands, at most one per slot.
    template <typename T> struct Queue {
        std::vector<uint32_t> slots;
        std::vector<T> cmds;
        std::vector<uint32_t> where;   ///< per slot: 1 + index in cmds, or 0

        T &at(size_t slot)
        {
            uint32_t &w = where[slot];
            if (!w) {
                slots.push_back((uint32_t)slot);
                cmds.emplace_back();
                w = (uint32_t)cmds.size();
            }
            return cmds[w - 1];
        }
        void clear()
        {
            for (uint32_t s : slots) where[s] = 0;
            slots.clear();
            cmds.clear();
        }
    };
    Queue<GpuSpawn> spawns_;
    Queue<ControlCmd> controls_;
    Queue<GpuPathCmd> paths_;
    Vec2 *velocities_ = nullptr;       ///< waiting setVelocities(), or null
    std::vector<Vec2> points_;         ///< waypoints of the queued paths
};

}
