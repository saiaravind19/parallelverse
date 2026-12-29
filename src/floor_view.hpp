/**
 * @file floor_view.hpp
 * @brief The colours of the floor (bins, stations, queues ...) and their legend.
 */
#pragma once

#include <functional>

#include <imgui.h>

#include "floor_plan.hpp"

namespace sim2d {

/// Turns metres into a point in the window.
using ToScreen = std::function<ImVec2(float, float)>;

/// Colour of the small square on a robot that carries a parcel.
constexpr ImU32 kParcelColour = IM_COL32(240, 200, 130, 255);

/// Legend for the controls window. It has only what is on this floor.
void floorLegend(const FloorPlan &plan);

/// Draw the cells x0..x1, y0..y1. `width`: of the layout. `quiet`: leave the lanes uncoloured, for the heat map.
void drawFloor(ImDrawList *dl, const FloorPlan &plan, int32_t width, int32_t x0, int32_t y0, int32_t x1, int32_t y1,
               bool quiet, const ToScreen &toScreen);

}
