/**
 * @file geometry.hpp
 * @brief Circle-against-grid collision test, shared by the sim and the host.
 */
#pragma once

#include <math.h>  // plain fminf() etc.: the GPU compiler has no std::fmin
#include <cmath>

#include "gpu_fn.hpp"
#include "types.hpp"

namespace sim2d {

/**
 * @brief Does a circle overlap a wall cell or leave the map?
 *
 * Checks only the cells under the circle's bounding box, and for each wall
 * cell finds the closest point of the cell to the centre.
 *
 * @param width,height     map size in cells
 * @param originX,originY  world position of the map's bottom-left corner (m)
 * @param cells            row-major grid, 1 = wall
 * @param x,y              centre (m)
 * @param r                radius (m)
 * @return true if the circle touches a wall (strictly overlaps) or any part
 *         of its bounding box is outside the map
 */
SIM2D_FN inline bool circleHitsCells(int32_t width, int32_t height,
                                     float originX, float originY,
                                     const uint8_t *cells,
                                     float x, float y, float r)
{
    int32_t x0 = (int32_t)floorf(x - r - originX);
    int32_t x1 = (int32_t)floorf(x + r - originX);
    int32_t y0 = (int32_t)floorf(y - r - originY);
    int32_t y1 = (int32_t)floorf(y + r - originY);

    if (x0 < 0 || y0 < 0 || x1 >= width || y1 >= height) {
        return true;
    }

    for (int32_t cy = y0; cy <= y1; cy++) {
        for (int32_t cx = x0; cx <= x1; cx++) {
            if (!cells[cy * width + cx]) continue;

            float minx = originX + cx, maxx = minx + 1.f;
            float miny = originY + cy, maxy = miny + 1.f;
            float qx = fminf(fmaxf(x, minx), maxx);
            float qy = fminf(fmaxf(y, miny), maxy);
            float dx = x - qx, dy = y - qy;
            if (dx * dx + dy * dy < r * r) return true;
        }
    }
    return false;
}

/// circleHitsCells() on a MapGrid.
inline bool circleHitsWall(const MapGrid &map, float x, float y, float r)
{
    return circleHitsCells(map.width, map.height, map.originX, map.originY,
                           map.cells, x, y, r);
}

}
