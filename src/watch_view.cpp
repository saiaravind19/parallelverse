/**
 * @file watch_view.cpp
 * @brief Implementation of WatchView.
 */
#include "watch_view.hpp"

#include <algorithm>
#include <cmath>
#include <string>

namespace sim2d {

namespace {

constexpr float kLeastHeat = 0.02f;                          ///< share of the time below which a cell stays uncoloured
constexpr float kLeastTop = 0.10f;                           ///< the strongest colour never stands for less than this share
constexpr size_t kListed = 5;                                ///< deadlocks listed by name
constexpr ImU32 kHeldUp = IM_COL32(255, 225, 90, 255);       ///< ring around a held-up robot
constexpr ImU32 kDeadlock = IM_COL32(255, 255, 255, 255);    ///< ring and lines of a deadlock

/// From dark red (light traffic) to bright red (heavy traffic). `part` = 0 to 1.
ImU32 heatColour(float part)
{
    const float t = std::sqrt(std::clamp(part, 0.f, 1.f));   // so that light traffic is visible too
    return IM_COL32((int)(45 + 205 * t), (int)(22 + 18 * t), (int)(26 + 8 * t), 255);
}

float strongest(const FloorWatch &watch) { return std::max(watch.heatTop(), kLeastTop); }

void legend(const FloorWatch &watch)
{
    const ImVec2 p = ImGui::GetCursorScreenPos();
    const float wide = ImGui::GetContentRegionAvail().x, high = 10.f;
    constexpr int steps = 32;
    for (int i = 0; i < steps; i++) {
        ImGui::GetWindowDrawList()->AddRectFilled(ImVec2(p.x + wide * i / steps, p.y),
            ImVec2(p.x + wide * (i + 1) / steps, p.y + high), heatColour((float)i / (steps - 1)));
    }
    ImGui::Dummy(ImVec2(wide, high));
    ImGui::TextWrapped("A robot is in the cell 0 %% to %.0f %% of the time", 100.f * strongest(watch));
}

std::string names(const std::vector<int32_t> &circle)
{
    std::string text;
    for (size_t i = 0; i < circle.size() && i < 6; i++) text += (i ? ", " : "") + std::to_string(circle[i]);
    return circle.size() > 6 ? text + " ..." : text;
}

}

int32_t WatchView::controls(FloorWatch &watch, double now)
{
    if (ImGui::Button(showHeat_ ? "Hide heat map" : "Show heat map")) showHeat_ = !showHeat_;
    if (showHeat_) {
        ImGui::SameLine();
        if (ImGui::Button("Clear")) watch.clearHeat();
        legend(watch);
    }
    ImGui::Checkbox("Mark held-up robots and deadlocks", &showMarks_);
    ImGui::Text("Held up: %d   Deadlocks: %d", watch.heldUpCount(), (int)watch.deadlocks().size());
    if (watch.deadlocks().empty()) return -1;

    int32_t show = -1;
    ImGui::Text("Deadlocked for %.0f s", now - watch.deadlockSince());
    for (size_t i = 0; i < watch.deadlocks().size() && i < kListed; i++) {
        ImGui::PushID((int)i);
        if (ImGui::SmallButton("Show")) show = watch.deadlocks()[i][0];
        ImGui::PopID();
        ImGui::SameLine();
        ImGui::Text("robots %s", names(watch.deadlocks()[i]).c_str());
    }
    return show;
}

void WatchView::drawHeat(ImDrawList *dl, const FloorWatch &watch, const uint8_t *walls, int32_t width,
                         int32_t x0, int32_t y0, int32_t x1, int32_t y1, const ToScreen &toScreen) const
{
    if (!showHeat_) return;
    const float top = strongest(watch);
    for (int32_t y = y0; y <= y1; y++) {
        for (int32_t x = x0; x <= x1; x++) {
            const float heat = watch.heat(x, y);
            if (heat < kLeastHeat || walls[(size_t)y * width + x]) continue;
            dl->AddRectFilled(toScreen((float)x, (float)y + 1), toScreen((float)x + 1, (float)y), heatColour(heat / top));
        }
    }
}

void WatchView::drawMarks(ImDrawList *dl, const FloorWatch &watch, const std::vector<WatchedRobot> &robots,
                          float scale, const ToScreen &toScreen) const
{
    if (!showMarks_) return;
    const float ring = std::max(0.42f * scale, 4.f);
    for (size_t r = 0; r < robots.size(); r++) {
        if (watch.heldUp(r)) dl->AddCircle(toScreen(robots[r].x, robots[r].y), ring, kHeldUp, 0, 2.f);
    }
    for (const std::vector<int32_t> &circle : watch.deadlocks()) {
        for (size_t i = 0; i < circle.size(); i++) {
            const size_t a = (size_t)circle[i], b = (size_t)circle[(i + 1) % circle.size()];
            if (a >= robots.size() || b >= robots.size()) continue;
            const ImVec2 from = toScreen(robots[a].x, robots[a].y);
            dl->AddCircle(from, ring, kDeadlock, 0, 3.f);
            dl->AddLine(from, toScreen(robots[b].x, robots[b].y), kDeadlock, 2.f);
        }
    }
}

}
