/**
 * @file map_view.cpp
 * @brief Implementation of MapView.
 */
#include "map_view.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace sim2d {

void MapView::zoomBy(float factor) { zoom_ = std::clamp(zoom_ * factor, kLeastZoom, kMostZoom); }

void MapView::fit() { fitNext_ = true; }

// The whole map, in the middle.
void MapView::centre(const MapGrid &map)
{
    zoom_ = 1.f;
    panX_ = (size_.x - map.width * fitScale_) * 0.5f;
    panY_ = -(size_.y - map.height * fitScale_) * 0.5f;
    fitNext_ = false;
}

void MapView::show(float x, float y)
{
    showNext_ = true;
    showX_ = x;
    showY_ = y;
}

ImVec2 MapView::toScreen(float x, float y) const
{
    return ImVec2(corner_.x + panX_ + x * scale_, corner_.y + size_.y + panY_ - y * scale_);
}

// The canvas catches the mouse: wheel zooms around the cursor, drag pans.
void MapView::readMouse()
{
    ImGui::InvisibleButton("canvas", size_, ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_MouseButtonMiddle);
    const ImGuiIO &io = ImGui::GetIO();
    if (ImGui::IsItemHovered() && io.MouseWheel != 0.f) {
        scale_ = fitScale_ * zoom_;
        const float wx = cellX(io.MousePos.x), wy = cellY(io.MousePos.y);
        zoomBy(std::pow(1.15f, io.MouseWheel));
        const float now = fitScale_ * zoom_;
        panX_ = io.MousePos.x - corner_.x - wx * now;
        panY_ = io.MousePos.y - corner_.y - size_.y + wy * now;
    }
    if (ImGui::IsItemActive() && (ImGui::IsMouseDragging(ImGuiMouseButton_Left, 0.f) ||
                                  ImGui::IsMouseDragging(ImGuiMouseButton_Middle, 0.f))) {
        panX_ += io.MouseDelta.x;
        panY_ += io.MouseDelta.y;
    }
    if (showNext_) {
        zoom_ = std::fmax(zoom_, kShowScale / fitScale_);
        panX_ = size_.x * 0.5f - showX_ * fitScale_ * zoom_;
        panY_ = showY_ * fitScale_ * zoom_ - size_.y * 0.5f;
        showNext_ = false;
    }
    scale_ = fitScale_ * zoom_;
}

MapView::Cells MapView::visible(const MapGrid &map) const
{
    return { std::max(0, (int32_t)std::floor(cellX(corner_.x))),
             std::max(0, (int32_t)std::floor(cellY(corner_.y + size_.y))),
             std::min(map.width - 1, (int32_t)std::floor(cellX(corner_.x + size_.x))),
             std::min(map.height - 1, (int32_t)std::floor(cellY(corner_.y))) };
}

/// The line from the robot through the waypoints it has not reached yet. Empty if there is none, as after a switch to speeds.
static std::vector<Vec2> waypointsLeft(const std::vector<Vec2> &path, const RobotState &s)
{
    std::vector<Vec2> line;
    const size_t end = std::min(path.size(), (size_t)std::max<int32_t>(0, s.count));
    for (size_t i = (size_t)std::max<int32_t>(0, s.next); i < end; i++) {
        if (line.empty()) line.push_back(Vec2 { s.x, s.y });
        if (!isTurn(path[i].x)) line.push_back(path[i]);
    }
    if (line.size() == 1) line.clear();        // only turns
    return line;
}

void MapView::draw(const MapContent &what)
{
    corner_ = ImGui::GetCursorScreenPos();
    const ImVec2 before = size_;
    size_ = ImGui::GetContentRegionAvail();
    fitScale_ = std::fmin(size_.x / what.map.width, size_.y / what.map.height) * 0.95f;
    const bool resized = size_.x != before.x || size_.y != before.y;
    if (fitNext_ || (resized && zoom_ == 1.f)) centre(what.map);
    readMouse();
    const Cells cells = visible(what.map);
    const ToScreen place = [this](float x, float y) { return toScreen(x, y); };

    ImDrawList *dl = ImGui::GetWindowDrawList();
    const ImVec2 end(corner_.x + size_.x, corner_.y + size_.y);
    dl->PushClipRect(corner_, end, true);
    dl->AddRectFilled(corner_, end, IM_COL32(25, 25, 30, 255));
    drawFloor(dl, what.plan, what.map.width, cells.x0, cells.y0, cells.x1, cells.y1,
              what.heatView.shown(), place);
    what.heatView.draw(dl, what.heat, what.map.cells, what.map.width,
                       cells.x0, cells.y0, cells.x1, cells.y1, place);
    drawGrid(dl, what.map, cells);
    const uint32_t robots = (uint32_t)what.mgr.robotCount(what.world);
    for (uint32_t r = 0; what.showPaths && r < robots; r++) {     // all lines first, so that no robot is hidden behind one
        const RobotState s = what.mgr.robotState(what.world, r);
        drawWay(dl, waypointsLeft(what.paths[r], s));
    }
    for (uint32_t r = 0; r < robots; r++) {
        drawRobot(dl, what.mgr.robotState(what.world, r), what.mgr.robotRadius(what.world, r), r,
                  what.parcels.carries(r));
    }
    dl->PopClipRect();
}

// One line per cell edge, so every CSV cell is visible.
void MapView::drawGrid(ImDrawList *dl, const MapGrid &map, const Cells &cells) const
{
    if (scale_ < kGridFrom) return;
    const ImU32 colour = IM_COL32(60, 60, 70, 255);
    for (int32_t x = cells.x0; x <= cells.x1 + 1; x++) {
        dl->AddLine(toScreen((float)x, 0), toScreen((float)x, (float)map.height), colour);
    }
    for (int32_t y = cells.y0; y <= cells.y1 + 1; y++) {
        dl->AddLine(toScreen(0, (float)y), toScreen((float)map.width, (float)y), colour);
    }
}

// From the robot through its waypoints, with a dot at each of them.
void MapView::drawWay(ImDrawList *dl, const std::vector<Vec2> &line) const
{
    const float dot = std::fmin(4.f, std::fmax(1.5f, scale_ * 0.1f));
    for (size_t i = 1; i < line.size(); i++) {
        const ImVec2 p = toScreen(line[i].x, line[i].y);
        dl->AddLine(toScreen(line[i - 1].x, line[i - 1].y), p, IM_COL32(120, 200, 120, 255), 1.5f);
        dl->AddCircleFilled(p, dot, IM_COL32(120, 200, 120, 255));
    }
}

void MapView::drawRobot(ImDrawList *dl, const RobotState &s, float radius, uint32_t id, bool parcel) const
{
    const ImVec2 c = toScreen(s.x, s.y);
    const float rad = std::fmax(radius * scale_, 1.5f);
    if (c.x + rad < corner_.x || c.x - rad > corner_.x + size_.x ||
        c.y + rad < corner_.y || c.y - rad > corner_.y + size_.y) return;

    ImU32 colour = IM_COL32(80, 160, 240, 255);                                 // moving / idle
    if (s.count > 0 && s.next >= s.count) colour = IM_COL32(80, 200, 200, 255); // finished
    if (s.stopped) colour = IM_COL32(240, 160, 40, 255);                        // wall stop
    if (s.hitRobot) colour = IM_COL32(255, 110, 230, 255);                      // robot contact: not red, that is the heat map
    dl->AddCircleFilled(c, rad, colour);
    dl->AddLine(c, toScreen(s.x + std::cos(s.theta) * 0.3f, s.y + std::sin(s.theta) * 0.3f),
                IM_COL32(255, 255, 255, 255), std::clamp(rad * kHeadingWide, 1.f, 2.f));
    if (parcel) {   // on top of the line, or it would hide the square in a small view
        const float half = rad * kParcelSize;
        dl->AddRectFilled(ImVec2(c.x - half, c.y - half), ImVec2(c.x + half, c.y + half), kParcelColour);
    }
    if (rad < kLabelsFrom) return;
    char label[12];
    std::snprintf(label, sizeof(label), "%u", id);
    const ImVec2 text = ImGui::CalcTextSize(label);
    dl->AddText(ImVec2(c.x - text.x * 0.5f, c.y - rad - text.y - 2.f), IM_COL32(255, 255, 255, 255), label);
}

}
