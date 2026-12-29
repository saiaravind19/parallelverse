/**
 * @file sim.hpp
 * @brief Per-world simulation state, the Madrona Engine context, and the step graph id.
 *
 * The systems themselves are in sim.cpp. Host code does not use Sim
 * directly; it goes through Manager.
 *
 * @see docs/architecture.md, section "One simulation step"
 */
#pragma once

#include <madrona/taskgraph_builder.hpp>
#include <madrona/custom_context.hpp>
#include <madrona/heap_array.hpp>

#include "types.hpp"

namespace sim2d {

class Engine;

/// Task graphs this sim registers.
enum class TaskGraphID : uint32_t {
    Step,          ///< one step of every robot (see sim.cpp)
    NumTaskGraphs, ///< count; not a graph
};

/**
 * @brief Per-world simulation data. Systems reach it with `ctx.data()`.
 *
 * Madrona constructs one Sim per world. The constructor fills the MapGrid
 * singleton and creates Config::maxRobots Robot entities, the first
 * WorldInit::numSpawns of them active.
 */
struct Sim : public madrona::WorldBase {
    /**
     * @brief Command and state arrays owned by the host, `numWorlds * maxRobots` entries each.
     *
     * If set, the sim reads and writes them directly. If null, it uses
     * Madrona's exported columns, which Madrona copies in full before and
     * after every step (over 600 bytes per slot, empty slots included).
     * Set all four or none, zero-filled, and keep them alive with the sim.
     */
    struct HostArrays {
        const WaypointCmd *waypoint = nullptr;
        const SpawnCmd *spawn = nullptr;
        const ControlCmd *control = nullptr;
        RobotState *state = nullptr;
        /**
         * Optional, one entry per world, starting at 0: the host adds 1
         * whenever it writes a command for that world. Worlds whose number
         * did not change do not read their command arrays at all.
         */
        const uint32_t *commandCount = nullptr;
    };

    /// Settings shared by every world.
    struct Config {
        float dt;           ///< seconds per step
        int32_t maxRobots;  ///< robot slots per world (chosen at launch)
        HostArrays host {}; ///< optional
    };

    /// Start pose and limits of one robot.
    struct RobotSpawn {
        float x;        ///< start x (m)
        float y;        ///< start y (m)
        float theta;    ///< start heading (rad)
        float radius;   ///< footprint radius (m)
        float vMax;     ///< top speed (m/s)
        float aMax;     ///< acceleration limit (m/s^2)
        float omegaMax; ///< turn-rate limit (rad/s)
        int32_t active;  ///< 1 to start active
    };

    /**
     * @brief Initial data for one world, built on the host.
     *
     * `spawns` must stay valid while the executor is being built.
     */
    struct WorldInit {
        MapGrid map;               ///< copied into the MapGrid singleton
        const RobotSpawn *spawns;  ///< first numSpawns slots
        int32_t numSpawns;         ///< must be <= Config::maxRobots
    };

    /// First row of each component column of this world's robots.
    struct Columns {
        RobotPose *pose;
        RobotParams *params;
        RobotMotion *motion;
        Path *path;
        RobotState *state;
        const WaypointCmd *waypoint;
        const SpawnCmd *spawn;
        const ControlCmd *control;
    };

    /// One robot in the collision grid, rebuilt every step.
    struct GridRobot {
        float x;       ///< centre x after the move (m)
        float y;       ///< centre y after the move (m)
        float radius;  ///< footprint radius (m)
        int32_t next;  ///< next robot in the same cell (slot + 1; 0 = none)
        int32_t cell;  ///< cell the robot is in, or -1 if the slot is inactive
        int32_t hit;   ///< 1 = overlaps another robot
    };

    /**
     * @brief Last sine, cosine and arctangent worked out for one robot.
     *
     * A robot that turns on the spot or drives straight asks for the same
     * values every step. The starting values are correct for angle 0.
     */
    struct Trig {
        float theta = 0.f; ///< heading that cos and sin are for (rad)
        float cos = 1.f;   ///< cosine of theta
        float sin = 0.f;   ///< sine of theta
        float dx = 0.f;    ///< direction that angle is for, x part (m)
        float dy = 0.f;    ///< direction that angle is for, y part (m)
        float angle = 0.f; ///< atan2(dy, dx) (rad)
    };

    /// Register components, the MapGrid singleton, the Robot archetype and the exported columns.
    static void registerTypes(madrona::ECSRegistry &registry,
                              const Config &cfg);
    /// Build the TaskGraphID::Step graph (see sim.cpp).
    static void setupTasks(madrona::TaskGraphManager &mgr,
                           const Config &cfg);

    /// Build one world: set the map and create every robot slot.
    Sim(Engine &ctx, const Config &cfg, const WorldInit &init);

    /**
     * @brief Step one world `n` times on the calling thread, without the executor.
     *
     * Different worlds can be stepped at the same time by different threads.
     * Commands are read once, before the first step. Needs Config::host,
     * because the exported columns are only copied by the executor.
     */
    static void step(Engine &ctx, uint32_t n);

    float dt;               ///< seconds per step (from Config)
    int32_t maxRobots;      ///< robot slots (from Config)
    int32_t numUsed;        ///< slots 0..numUsed-1 have held a robot; the rest are empty
    float maxRadius = 0.f;  ///< largest radius of any robot so far (m)
    const uint32_t *commandCount = nullptr; ///< this world's HostArrays::commandCount
    uint32_t commandsSeen = 0;              ///< its value at the last step
    Columns columns {};     ///< the robots' components
    madrona::HeapArray<GridRobot> gridRobots; ///< scratch for the collision grid, one per slot
    madrona::HeapArray<Trig> trig;            ///< one per slot
};

/// Madrona context type passed to every system.
class Engine : public ::madrona::CustomContext<Engine, Sim> {
public:
    using CustomContext::CustomContext;
};

}
