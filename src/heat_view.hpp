/**
 * @file heat_view.hpp
 * @brief HeatView: shows a HeatMap in the window.
 */
#pragma once

#include <imgui.h>

#include "floor_view.hpp"
#include "heat_map.hpp"

namespace sim2d {

/// The heat map button and the colours on the map. One for all worlds.
class HeatView {
public:
    /// Buttons and scale for the controls window.
    void controls(HeatMap &map);

    /// The heat map is on.
    bool shown() const { return shown_; }

    /// Colour the cells x0..x1, y0..y1 by heat. Draw it before the robots. `walls`: row-major, not 0 = wall.
    void draw(ImDrawList *dl, const HeatMap &map, const uint8_t *walls, int32_t width,
              int32_t x0, int32_t y0, int32_t x1, int32_t y1, const ToScreen &toScreen) const;

private:
    bool shown_ = false;
};

}
