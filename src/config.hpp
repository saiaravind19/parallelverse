/**
 * @file config.hpp
 * @brief Scene file (JSON) loader.
 */
#pragma once

#include <string>
#include <vector>

#include "world_spec.hpp"

namespace sim2d {

/**
 * @brief Load a scene file and every layout it names.
 *
 * Format:
 * @code{.json}
 * {
 *   "dt": 0.04,
 *   "worlds": [
 *     {
 *       "name": "open room",            // optional; default = map file name
 *       "map": "maps/open_10x10.csv",   // relative to the scene file's folder
 *       "robots": [                     // a list of robots ...
 *         {"x": 1.5, "y": 1.5, "theta": 0.0,
 *          "radius": 0.3, "vmax": 2.0, "amax": 1.0, "omegamax": 1.0}
 *       ]
 *       // ... or a number:  "robots": 40            (placed automatically)
 *       // ... or an object: {"count": 40, "radius": 0.3, "vmax": 2.0, ...}
 *     }
 *   ]
 * }
 * @endcode
 *
 * Each world's map is loaded with bs2d::loadMapCSV() and must be at most
 * limits::maxMapDim cells per side. Automatic counts are placed with
 * placeRobots(). Every world must start with no more robots than its
 * movable cells.
 *
 * @param path           scene file
 * @param[out] dt        seconds per step (default 0.04; must be > 0)
 * @param[out] worlds    one WorldSpec per entry, in order (world ids)
 * @param[out] names     display name per world (GUI tab, service lookup)
 * @param[out] err       reason if it returns false
 * @param robotsOverride if >= 0, every world starts with this many robots
 *                       placed automatically, whatever the scene says
 * @return false on any error (file, JSON, map, limits, or not enough room)
 */
bool loadScene(const std::string &path, float &dt,
               std::vector<WorldSpec> &worlds,
               std::vector<std::string> &names, std::string &err,
               int robotsOverride = -1);

}
