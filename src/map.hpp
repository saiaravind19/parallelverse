/**
 * @file map.hpp
 * @brief Layout CSV loader (bs2d::Map). Does not depend on Madrona.
 *
 * @see docs/layout_rules.md for the file format.
 */
#pragma once
#include <cstdint>
#include <string>
#include <vector>

/// Code from the first prototype that does not depend on Madrona (see design decision D23).
namespace bs2d {

/**
 * @brief Occupancy grid loaded from a layout CSV.
 *
 * Each cell is 1 m x 1 m. Cell (0,0) is the bottom-left corner of the map,
 * at world position (originX, originY). Arrays are row-major with row 0 at
 * the bottom.
 */
struct Map {
    int32_t width = 0;   ///< cells in x
    int32_t height = 0;  ///< cells in y
    float originX = 0.f; ///< world x of the bottom-left corner (always 0 when loaded)
    float originY = 0.f; ///< world y of the bottom-left corner (always 0 when loaded)
    std::vector<uint8_t> occupied; ///< 1 = wall, 0 = free; width * height
    /**
     * Direction rules from "(a,b,c,d)" cells, laid out like `occupied`:
     * bit 0 '^' (+y), bit 1 'v' (-y), bit 2 '>' (+x), bit 3 '<' (-x).
     * 0 for cells without arrows.
     */
    std::vector<uint8_t> dirs;
    /// Zone letter from the fifth part of a cell, laid out like `occupied`; 0 = none.
    std::vector<char> zones;

    /**
     * @brief Is cell (cx, cy) a wall?
     * @return true for walls and for any cell outside the map
     */
    bool isOccupied(int32_t cx, int32_t cy) const
    {
        if (cx < 0 || cy < 0 || cx >= width || cy >= height) {
            return true; // outside the map counts as wall
        }
        return occupied[cy * width + cx] != 0;
    }
};

/**
 * @brief Load a layout CSV.
 *
 * A tuple like `"(-,v,>,-)"` or `0` is a drivable cell; `1` or an empty
 * field is a wall. Text outside the grid is ignored. Rows are listed top to
 * bottom in the file and flipped so that y grows upward.
 *
 * @param path      CSV file
 * @param[out] out  the loaded map (origin 0, 0)
 * @param[out] err  reason if it returns false
 * @return false if the file cannot be read, has no drivable cells, or has
 *         an unknown token inside the grid
 */
bool loadMapCSV(const std::string &path, Map &out, std::string &err);

} // namespace bs2d
