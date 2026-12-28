/**
 * @file world_spec.hpp
 * @brief Host-side world description, robot defaults, and automatic placement.
 *
 * @see docs/design_decisions.md (D14, D15)
 */
#pragma once

#include <vector>

#include "floor_plan.hpp"
#include "sim.hpp"

namespace sim2d {

/**
 * @brief Host-side description of one world.
 *
 * Holds the map, the direction rules and the robots to start with. Built by
 * loadScene(). Manager copies what the sim needs into Sim::WorldInit and
 * keeps its own copy for placement and checks.
 */
struct WorldSpec {
    MapGrid map; ///< occupancy grid
    /**
     * Direction rule per cell (row-major, width * height): bit 0 '^' (+y),
     * bit 1 'v' (-y), bit 2 '>' (+x), bit 3 '<' (-x). 0 = no rule. May be
     * empty (no rules).
     */
    std::vector<uint8_t> dirs;
    FloorPlan plan;                      ///< what the cells are for, for the window
    std::vector<Sim::RobotSpawn> spawns; ///< robots present at start
};

/// Size and limits used for robots that do not give their own.
struct RobotDefaults {
    float radius = 0.3f;  ///< m
    float vMax = 2.f;     ///< m/s
    float aMax = 1.f;     ///< m/s^2
    float omegaMax = 1.f; ///< rad/s
};

/// A circle already in the world (used to avoid overlaps when placing).
struct Occupant {
    float x; ///< centre x (m)
    float y; ///< centre y (m)
    float r; ///< radius (m)
};

/**
 * @brief Number of cells a robot can occupy.
 *
 * If the layout has any direction rules, this counts the free cells that have
 * at least one arrow. Otherwise it counts every free cell. No world can hold
 * more robots than this.
 */
int countMovableCells(const WorldSpec &spec);

/**
 * @brief Choose up to `count` start poses for new robots, spread over the layout.
 *
 * Robots go at cell centres where their circle fits and does not overlap an
 * entry of `occupied`.
 * - Layouts with direction rules: lane cells (exactly one allowed direction)
 *   first, facing that direction, then cells with several directions.
 * - Other layouts: cells whose 8 neighbours are all free first, then the
 *   other free cells.
 *
 * Picks are kept at least 3 cells apart (Chebyshev distance), then 2, then 1
 * if there is not enough room, and are taken evenly through the list. The
 * result is deterministic.
 *
 * @param spec     world to place in
 * @param occupied robots already there
 * @param count    how many to place
 * @param def      radius and limits for the new robots
 * @return up to `count` spawns (fewer if the layout does not have room)
 */
std::vector<Sim::RobotSpawn> placeRobots(const WorldSpec &spec,
                                         const std::vector<Occupant> &occupied,
                                         int count,
                                         const RobotDefaults &def);

}
