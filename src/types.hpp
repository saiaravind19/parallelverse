/**
 * @file types.hpp
 * @brief ECS components, command and state structs and build-time limits.
 *
 * Everything the Madrona simulation stores per world or per robot is
 * declared here. Structs fall into three groups:
 *
 * - **Internal components** (only systems touch them): RobotPose,
 *   RobotParams, RobotMotion, Path, and the MapGrid singleton.
 * - **Exported commands** (the host writes them, systems read them):
 *   WaypointCmd, ControlCmd, SpawnCmd. Each carries a `seq` field; a system
 *   applies the command only when `seq` changes (see design decision D6).
 * - **Exported state** (systems write it, the host reads it): RobotState.
 *
 * Exported columns are flat arrays of `numWorlds * maxRobots` entries,
 * indexed `world * maxRobots + robot`.
 *
 * @see docs/design_decisions.md (D3, D4, D5, D6)
 * @see docs/architecture.md, section "Data layout"
 */
#pragma once

#ifndef __CUDACC__  // gpu_sim.cu only needs the plain structs
#include "gpu_fn.hpp"
#include <madrona/components.hpp>
#include <madrona/types.hpp>
#endif

#include <cstdint>

namespace sim2d {

#ifndef __CUDACC__
using madrona::Entity;
using madrona::CountT;
#endif

/**
 * @brief Capacities fixed at compile time.
 *
 * Madrona needs every world to have the same table shape, so array sizes
 * inside components are constants. They come from the CMake cache variables
 * `SIM2D_MAX_WAYPOINTS` and `SIM2D_MAX_MAP_DIM`. The number of robots is not
 * here: it is chosen when the app is launched (see Manager::Config).
 */
namespace limits {
#ifndef SIM2D_MAX_WAYPOINTS
#error "Build settings are missing: configure with CMake (see CMakeLists.txt)"
#endif
/// Longest path a robot can hold (Path::pts, WaypointCmd::pts).
inline constexpr int32_t maxWaypoints = SIM2D_MAX_WAYPOINTS;
/// Largest map side, in cells (MapGrid::cells is maxMapDim * maxMapDim).
inline constexpr int32_t maxMapDim = SIM2D_MAX_MAP_DIM;
}

/**
 * @brief How a robot takes commands.
 *
 * Matches `ControlMode` in `proto/sim2d_msgs.proto`, without UNSPECIFIED.
 * A robot is in exactly one mode. Commands for the other mode are rejected
 * by Manager.
 */
enum ControlModeId : int32_t {
    kModeWaypoint = 0, ///< Follow a waypoint list (WaypointCmd). The default.
    kModeVelocity = 1, ///< Follow a (linear, angular) setpoint (ControlCmd).
};

/// A 2D point in the world frame, in metres.
struct Vec2 {
    float x; ///< metres, +x to the right
    float y; ///< metres, +y up
};

/// Marks a waypoint that is a turn. Far outside every map.
inline constexpr float kTurnMark = 1e30f;

/// A waypoint of a path that is a turn on the spot to `theta` (rad) instead of a point to drive to.
SIM2D_FN inline Vec2 turnTo(float theta) { return Vec2 { kTurnMark, theta }; }
/// Is this waypoint a turn? Then its `y` is the heading.
SIM2D_FN inline bool isTurn(float x) { return x == kTurnMark; }

/**
 * @brief Per-world singleton: the occupancy grid, 1 m per cell.
 *
 * Row-major, with row 0 at the bottom (y grows upward). Cell `(cx, cy)`
 * covers `[originX + cx, originX + cx + 1) x [originY + cy, originY + cy + 1)`.
 * Only the first `width * height` entries are used.
 */
struct MapGrid {
    int32_t width;   ///< cells in x
    int32_t height;  ///< cells in y
    float originX;   ///< world x of the grid's bottom-left corner (m)
    float originY;   ///< world y of the grid's bottom-left corner (m)
    uint8_t cells[limits::maxMapDim * limits::maxMapDim]; ///< 1 = wall, 0 = free
};

// ---- Per-robot components ----

/// Robot pose in the world frame.
struct RobotPose {
    float x;     ///< metres
    float y;     ///< metres
    float theta; ///< heading in radians, counter-clockwise from +x, in (-pi, pi]
};

/// Physical and control limits of one robot. Set when it spawns.
struct RobotParams {
    float radius;    ///< circular footprint (m)
    float vMax;      ///< top linear speed (m/s), > 0
    float aMax;      ///< linear acceleration limit (m/s^2)
    float omegaMax;  ///< turn-rate limit (rad/s)
};

/**
 * @brief Motion bookkeeping owned by the sim.
 *
 * Holds the current speed, the pose before this step (so a collision can
 * undo the move), the status flags, the control mode, and the last sequence
 * number applied from each command column.
 */
struct RobotMotion {
    float v;         ///< current linear speed (m/s)
    float prevX;     ///< x before this step (for collision revert)
    float prevY;     ///< y before this step (for collision revert)
    int32_t active;  ///< 0 = unused slot in this world
    int32_t stopped; ///< 1 = halted (collision or wall); cleared by a new command
    int32_t collided;///< set by collision detection for this step only
    int32_t hitRobot;///< 1 = stopped by contact with another robot; cleared by a new command
    int32_t cmdSeq;  ///< last WaypointCmd::seq applied
    int32_t spawnSeq;///< last SpawnCmd::seq applied
    int32_t mode;    ///< current ControlModeId
    int32_t ctrlSeq; ///< last ControlCmd::seq applied
    float cmdLin;    ///< velocity-mode linear setpoint (m/s)
    float cmdAng;    ///< velocity-mode angular setpoint (rad/s)
};

/// Path being followed in waypoint mode (copied from WaypointCmd).
struct Path {
    Vec2 pts[limits::maxWaypoints]; ///< waypoints, in order
    int32_t count;   ///< number of valid entries in pts
    int32_t next;    ///< index of the current target; `next >= count` means done
};

/**
 * @brief Exported command: a new waypoint list for one robot.
 *
 * The host writes `count` and `pts`, then increments `seq`.
 * applyCommand() copies it into Path when `seq` changes.
 * Written only by Manager::setWaypoints.
 */
struct WaypointCmd {
    int32_t seq;   ///< bumped by the host for each new command
    int32_t count; ///< number of valid entries in pts (0 clears the path)
    Vec2 pts[limits::maxWaypoints]; ///< waypoints, in order
};

/**
 * @brief Exported command: control mode and velocity setpoint for one robot.
 *
 * applyControl() applies it when `seq` changes. If the mode is
 * different, the path is cleared and the robot stops. Written only by
 * Manager::setControlMode and Manager::setVelocity.
 */
struct ControlCmd {
    int32_t seq;     ///< bumped by the host for each new command
    int32_t mode;    ///< ControlModeId
    float linear;    ///< m/s (velocity mode), clamped to RobotParams::vMax in the sim
    float angular;   ///< rad/s (velocity mode), clamped to RobotParams::omegaMax in the sim
};

/**
 * @brief Exported command: put a robot into a free slot at run time.
 *
 * applySpawn() applies it when `seq` changes: it sets the pose and
 * limits, marks the slot active and resets it to waypoint mode. Written only
 * by Manager::addRobot.
 */
struct SpawnCmd {
    int32_t seq;                       ///< bumped by the host for each spawn
    float x;        ///< start x (m)
    float y;        ///< start y (m)
    float theta;    ///< start heading (rad)
    float radius;   ///< footprint radius (m)
    float vMax;     ///< top speed (m/s)
    float aMax;     ///< acceleration limit (m/s^2)
    float omegaMax; ///< turn-rate limit (rad/s)
};

/**
 * @brief Exported state: what the host reads after each step.
 *
 * Written at the end of every step. Read through Manager::robotState or
 * Manager::robotStates.
 */
struct RobotState {
    float x;          ///< metres
    float y;          ///< metres
    float theta;      ///< radians
    float v;          ///< current linear speed (m/s)
    // Small types: with many robots, copying this struct is much of the work.
    uint16_t next;    ///< Path::next
    uint16_t count;   ///< Path::count; finished when `count > 0 && next >= count`
    uint8_t stopped;  ///< halted by a wall or a robot
    uint8_t collided; ///< in contact with a robot this step
    uint8_t hitRobot; ///< halted by robot contact (as opposed to a wall)
    uint8_t active;   ///< 0 = empty slot
    uint8_t mode;     ///< ControlModeId
    uint8_t pad[3];   ///< always 0
};

static_assert(limits::maxWaypoints <= 65535, "RobotState::next is 16 bits");
static_assert(sizeof(RobotState) == 28, "no hidden padding");

/// Ids of the exported columns, passed to `exportColumn` and `getExported`.
enum class ExportID : uint32_t {
    WaypointCmd, ///< host -> sim
    RobotState,  ///< sim -> host
    SpawnCmd,    ///< host -> sim
    ControlCmd,  ///< host -> sim
    NumExports,  ///< count; not a column
};

#ifndef __CUDACC__
/**
 * @brief The robot archetype: every robot slot has all of these components.
 *
 * Sim::Sim creates `maxRobots` of these per world. Unused slots have
 * `RobotMotion::active == 0`.
 */
struct Robot : public madrona::Archetype<
    RobotPose,
    RobotParams,
    RobotMotion,
    Path,
    WaypointCmd,
    RobotState,
    SpawnCmd,
    ControlCmd
> {};
#endif

}
