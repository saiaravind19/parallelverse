/**
 * @file map_view.hpp
 * @brief MapView: draws one world, with zoom and pan.
 */
#pragma once

#include <vector>

#include <imgui.h>

#include "floor_view.hpp"
#include "heat_view.hpp"
#include "mgr.hpp"
#include "parcel_counter.hpp"

namespace sim2d {

/// Everything MapView draws of one world. Only borrowed for the call.
struct MapContent {
    const Manager &mgr;                           ///< robot states
    uint32_t world;                               ///< world id
    const MapGrid &map;                           ///< walls
    const FloorPlan &plan;                        ///< what the cells are for
    const std::vector<std::vector<Vec2>> &paths;  ///< waypoints per robot
    bool showPaths;                               ///< draw them
    const HeatMap &heat;                          ///< where the robots spend their time
    const HeatView &heatView;                     ///< whether and how it is shown
    const ParcelCounter &parcels;                 ///< who carries one
};

/// The view of one world. The wheel zooms around the cursor, dragging moves the map.
class MapView {
public:
    /// Zoom around the corner of the map. 1.25 = a quarter larger.
    void zoomBy(float factor);

    /// Show the whole map.
    void fit();

    /// Zoom now; 1 = the whole map fits.
    float zoom() const { return zoom_; }

    /// Bring this point (m) into the middle with the next draw().
    void show(float x, float y);

    /// Fill the rest of the current ImGui window with the map and read the mouse.
    void draw(const MapContent &what);

private:
    static constexpr float kLeastZoom = 0.2f;    ///< smallest zoom()
    static constexpr float kMostZoom = 60.f;     ///< largest zoom()
    static constexpr float kShowScale = 40.f;    ///< show() zooms in to at least so many px per metre
    static constexpr float kGridFrom = 4.f;      ///< px per metre from which the grid is drawn
    static constexpr float kLabelsFrom = 5.f;    ///< robot radius (px) from which the numbers are drawn
    static constexpr float kParcelSize = 0.65f;   ///< half the side of the parcel square, as a share of the robot's radius
    static constexpr float kHeadingWide = 0.2f;   ///< width of the line that shows the heading, as a share of the robot's radius

    /// The cells that can be seen: x0..x1, y0..y1.
    struct Cells { int32_t x0, y0, x1, y1; };

    void readMouse();
    void centre(const MapGrid &map);
    ImVec2 toScreen(float x, float y) const;
    float cellX(float sx) const { return (sx - (corner_.x + panX_)) / scale_; }
    float cellY(float sy) const { return ((corner_.y + size_.y + panY_) - sy) / scale_; }
    Cells visible(const MapGrid &map) const;
    void drawGrid(ImDrawList *dl, const MapGrid &map, const Cells &cells) const;
    void drawWay(ImDrawList *dl, const std::vector<Vec2> &line) const;
    void drawRobot(ImDrawList *dl, const RobotState &state, float radius, uint32_t id, bool parcel) const;

    float zoom_ = 1.f;                 ///< 1 = the whole map fits
    float panX_ = 0.f, panY_ = 0.f;    ///< px
    bool fitNext_ = true;              ///< fit() was called, or nothing drawn yet
    bool showNext_ = false;            ///< show() was called
    float showX_ = 0.f, showY_ = 0.f;  ///< m
    ImVec2 corner_, size_;             ///< top left corner and size of the map area in this frame (px)
    float fitScale_ = 1.f;             ///< px per metre at zoom 1
    float scale_ = 1.f;                ///< px per metre now
};

}
