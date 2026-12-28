/**
 * @file watch_view.hpp
 * @brief WatchView: shows what a FloorWatch found, in the window.
 */
#pragma once

#include <functional>
#include <vector>

#include <imgui.h>

#include "floor_watch.hpp"

namespace sim2d {

/// Turns metres into a point in the window.
using ToScreen = std::function<ImVec2(float, float)>;

/// The heat map button, the deadlock list and the marks on the map. One for all worlds.
class WatchView {
public:
    /// Buttons, legend and list for the controls window. Returns the robot to bring into view, or -1.
    int32_t controls(FloorWatch &watch, double now);

    /// Colour the cells x0..x1, y0..y1 by heat. Draw it before the robots. `walls`: row-major, not 0 = wall.
    void drawHeat(ImDrawList *dl, const FloorWatch &watch, const uint8_t *walls, int32_t width,
                  int32_t x0, int32_t y0, int32_t x1, int32_t y1, const ToScreen &toScreen) const;

    /// Mark held-up robots, and join the robots of each deadlock. Draw it after the robots.
    void drawMarks(ImDrawList *dl, const FloorWatch &watch, const std::vector<WatchedRobot> &robots,
                   float scale, const ToScreen &toScreen) const;

private:
    bool showHeat_ = false;  ///< the heat map is on
    bool showMarks_ = true;  ///< the marks for held-up robots and deadlocks are on
};

}
