/**
 * @file mgr.hpp
 * @brief sim2d::Manager: the host-side interface to the batch simulation.
 *
 * Front ends (the GUI app, the bench, the tests) only use this class. It is
 * the only code that reads or writes the command and state arrays.
 *
 * @see docs/design_decisions.md (D3, D5, D6, D7)
 * @see docs/architecture.md, sections 5 and 7
 */
#pragma once

#include <madrona/heap_array.hpp>
#include <madrona/mw_cpu.hpp>

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "gpu_sim.hpp"
#include "sim.hpp"
#include "step_pool.hpp"
#include "types.hpp"
#include "world_spec.hpp"

namespace sim2d {

class GpuBackend;

/**
 * @brief Host-side interface to the batch simulation.
 *
 * On the CPU it owns the Madrona worlds, the threads that step them, and the
 * command and state arrays. With Config::gpu it uses GpuBackend instead. Every command
 * is checked here first. The sim applies it on the next step().
 *
 * **Threading.** Not thread-safe. Call every method from one thread, and
 * never at the same time as step().
 *
 * **Robot ids.** Robot `r` of world `w` is slot `w * maxRobots() + r`. Ids
 * run from 0 to `robotCount(w) - 1`, in the order robots were added, and are
 * never reused.
 *
 * @code
 * std::vector<WorldSpec> worlds; float dt; std::vector<std::string> names; std::string err;
 * loadScene("scenes/demo.json", dt, worlds, names, err);
 * Manager mgr({ .dt = dt }, worlds);
 * mgr.setWaypoints(0, 0, { {2.5f, 9.5f}, {5.5f, 9.5f} });
 * for (int i = 0; i < 100; i++) mgr.step();
 * RobotState s = mgr.robotState(0, 0);
 * @endcode
 */
class Manager {
public:
    /// Launch-time settings.
    struct Config {
        float dt; ///< seconds per step, for every world
        /**
         * Robot slots per world. 0 means every movable cell of the largest
         * world. The value is always raised to at least the most robots any
         * world starts with, and lowered to at most the most movable cells.
         */
        int32_t maxRobots = 0;
        /**
         * Run the simulation on the NVIDIA GPU instead of the CPU. Only
         * allowed when gpuSupported() is true; otherwise the program stops.
         */
        bool gpu = false;
    };

    /// True if this build includes the GPU backend (see docs/gpu.md).
    static bool gpuSupported();

    /**
     * @brief Build the executor and every world.
     * @param cfg    time step and slot count
     * @param worlds one WorldSpec per world; world ids follow this order.
     *               Each spawn list must fit within the world's movable cells
     *               (loadScene checks this).
     */
    Manager(const Config &cfg, const std::vector<WorldSpec> &worlds);
    ~Manager();

    /// Number of worlds.
    uint32_t numWorlds() const { return numWorlds_; }

    /// Robot slots per world (fixed at construction).
    int32_t maxRobots() const { return maxRobots_; }
    /// Robots in a world now (active slots; ids are 0..robotCount-1).
    int32_t robotCount(uint32_t world) const { return count_[world]; }
    /// Most robots a world can ever hold: its movable cells (see countMovableCells).
    int32_t movableCells(uint32_t world) const { return movable_[world]; }

    /**
     * @brief Slot count suggested for a given starting robot count.
     * @return `max(2 * initial, initial + 64)`
     * @note Not used by the constructor, which defaults to the movable cells.
     */
    static int32_t defaultCapacity(int32_t initial);

    /// Advance every world by one step of Config::dt.
    void step() { step(1); }
    /**
     * @brief Advance every world by `n` steps.
     *
     * Same result as calling step() `n` times. On the GPU the call may return
     * before the steps are done. Reading a robot state waits for them, and
     * only then copies the states to the host, so read them as rarely as
     * your use allows.
     */
    void step(uint32_t n);
    /// Wait until every step asked for is done.
    void sync();

    /**
     * @brief Robot data in GPU memory, for control code on the same GPU.
     *
     * With these, robots are controlled without copying anything to the host.
     * All pointers are null unless Config::gpu is set. They stay valid for
     * the life of the Manager. Run your kernels on GpuArrays::stream, or call
     * sync() between yours and the simulation's.
     */
    GpuArrays gpuArrays();
    /**
     * @brief Advance every world by `n` steps, controlled from the GPU.
     *
     * Robots in velocity mode take their setpoint from
     * GpuArrays::velocities, as if by setVelocities(). Only with Config::gpu.
     */
    void stepOnGpu(uint32_t n = 1);

    /**
     * @brief Send a new waypoint list to one robot.
     *
     * Takes effect on the next step(). It replaces any current path and
     * clears the stopped / collided flags. An empty list clears the path.
     *
     * @param world world id
     * @param robot robot id in that world
     * @param pts   waypoints in the world frame (m), turnTo() for a turn on the
     *              spot; at most limits::maxWaypoints
     * @param[out] err reason if the call returns false
     * @return false if the robot does not exist, the path is too long, or
     *         the robot is in velocity mode
     */
    bool setWaypoints(uint32_t world, uint32_t robot,
                      const std::vector<Vec2> &pts, std::string &err);
    /// Same as setWaypoints(world, robot, pts, err), without the reason.
    bool setWaypoints(uint32_t world, uint32_t robot,
                      const std::vector<Vec2> &pts);

    /**
     * @brief Drive a robot in velocity mode.
     *
     * Takes effect on the next step() and stays in effect until the next
     * command. Send zeros to stop. Clears the stopped / collided flags. The
     * sim clamps `linear` to vMax and `angular` to omegaMax, and ramps the
     * speed at aMax.
     *
     * @param world   world id
     * @param robot   robot id
     * @param linear  forward speed (m/s); negative drives backwards
     * @param angular turn rate (rad/s); positive turns left
     * @param[out] err reason if the call returns false
     * @return false if the robot does not exist or is not in velocity mode
     */
    bool setVelocity(uint32_t world, uint32_t robot, float linear,
                     float angular, std::string &err);

    /**
     * @brief Drive every robot that is in velocity mode, in one call.
     *
     * Same as calling setVelocity() for each of them, but much faster with
     * many robots. Robots in waypoint mode are left alone.
     *
     * @param linAng (linear m/s, angular rad/s) as (x, y) per slot, indexed
     *               like robotStates(): `numWorlds() * maxRobots()` entries
     */
    void setVelocities(const std::vector<Vec2> &linAng);

    /**
     * @brief Current control mode of a robot, as seen by the host.
     * @return kModeWaypoint, kModeVelocity, or -1 if the robot does not exist
     */
    int32_t controlMode(uint32_t world, uint32_t robot) const;

    /**
     * @brief Switch a robot between waypoint and velocity mode.
     *
     * The host-side mode changes at once, so setVelocity() can be called
     * straight after. On the next step the sim drops the path, sets the
     * speed to 0 and clears the setpoint. Setting the mode the robot is
     * already in does nothing and returns true.
     *
     * @param world world id
     * @param robot robot id
     * @param mode kModeWaypoint or kModeVelocity
     * @param[out] err reason if the call returns false
     * @return false if the robot does not exist or the mode is unknown
     */
    bool setControlMode(uint32_t world, uint32_t robot, int32_t mode,
                        std::string &err);

    /**
     * @brief Add one robot at run time.
     *
     * The robot appears on the next step(), in waypoint mode, with the next
     * free id.
     *
     * @param world world id
     * @param spawn pose and limits; every limit must be > 0
     * @param[out] err reason if the call fails
     * @return the new robot id, or -1 if the world is full (slots or movable
     *         cells), a limit is not positive, the circle touches a wall, or
     *         it overlaps another robot
     */
    int32_t addRobot(uint32_t world, const Sim::RobotSpawn &spawn,
                     std::string &err);

    /**
     * @brief Pick start poses for up to `count` new robots in a world.
     *
     * Limits `count` to the free capacity, then calls placeRobots() with the
     * robots already there. Does not add anything; pass each result to
     * addRobot().
     *
     * @return start poses, possibly fewer than `count`
     */
    std::vector<Sim::RobotSpawn> autoPlace(uint32_t world, int count,
                                           const RobotDefaults &def) const;

    /**
     * @brief Robot state for every slot of every world, after the last step().
     *
     * Index with `world * maxRobots() + robot`. The array has
     * `numWorlds() * maxRobots()` entries. Slots of robots added since the
     * last step still hold old data.
     */
    const RobotState *robotStates() const;
    /// State of one robot after the last step(). See robotStates().
    RobotState robotState(uint32_t world, uint32_t robot) const;

    /// Radius of a robot, from its spawn (kept on the host).
    float robotRadius(uint32_t world, uint32_t robot) const;

private:
    /// Pass a control command to the sim, with its next sequence number.
    void sendControl(size_t slot, ControlCmd cmd);

    /// Madrona CPU executor type for this sim.
    using TaskGraphT = madrona::TaskGraphExecutor<Engine, Sim,
        Sim::Config, Sim::WorldInit>;

    uint32_t numWorlds_;                 ///< number of worlds
    int32_t maxRobots_;                  ///< robot slots per world
    uint64_t steps_ = 0;                 ///< step() calls so far
    std::vector<WorldSpec> specs_;       ///< kept for placement and checks
    std::vector<int32_t> count_;         ///< robots per world
    std::vector<int32_t> movable_;       ///< movable cells per world
    std::vector<int32_t> cmdSeq_;        ///< per slot: waypoint command number
    std::vector<int32_t> spawnSeq_;      ///< per slot: spawn command number
    std::vector<int32_t> ctrlSeq_;       ///< per slot: control command number
    std::vector<int32_t> mode_;          ///< per slot: ControlModeId
    std::vector<Occupant> slotPose_;     ///< per slot: pose and radius at spawn
    std::vector<uint64_t> slotStep_;     ///< per slot: steps_ when it was spawned
    std::unique_ptr<TaskGraphT> exec_;   ///< the Madrona CPU executor (null with the GPU)
    std::unique_ptr<StepPool> pool_;     ///< steps the worlds (null with the GPU)
    std::vector<WaypointCmd> waypointCmds_; ///< CPU: per slot
    std::vector<SpawnCmd> spawnCmds_;       ///< CPU: per slot
    std::vector<ControlCmd> controlCmds_;   ///< CPU: per slot
    std::vector<RobotState> states_;        ///< CPU: per slot
    std::vector<uint32_t> commandCount_;    ///< CPU: per world, +1 for each command written
    std::unique_ptr<GpuBackend> gpu_;    ///< the GPU version (null with the CPU)
    // Exported buffers of the CPU version. Null with the GPU.
    WaypointCmd *cmdBuf_ = nullptr;      ///< host writes, sim reads
    SpawnCmd *spawnBuf_ = nullptr;       ///< host writes, sim reads
    ControlCmd *ctrlBuf_ = nullptr;      ///< host writes, sim reads
    const RobotState *stateBuf_ = nullptr; ///< sim writes, host reads

    /// Where robot `r` of `world` is now: the spawn pose until it has stepped, then RobotState.
    Occupant currentPose(uint32_t world, uint32_t r) const;
    /// currentPose() of every robot in a world.
    void occupants(uint32_t world, std::vector<Occupant> &out) const;
};

}
