/**
 * @file heat_view.cpp
 * @brief Implementation of HeatView.
 */
#include "heat_view.hpp"

#include <algorithm>
#include <cmath>

namespace sim2d {

namespace {

constexpr float kLeastHeat = 0.02f;   ///< share of the time below which a cell stays uncoloured
constexpr float kLeastTop = 0.10f;    ///< the strongest colour never stands for less than this share

/// From dark red (light traffic) to bright red (heavy traffic). `part` = 0 to 1.
ImU32 heatColour(float part)
{
    const float t = std::sqrt(std::clamp(part, 0.f, 1.f));   // so that light traffic is visible too
    return IM_COL32((int)(45 + 205 * t), (int)(22 + 18 * t), (int)(26 + 8 * t), 255);
}

float strongest(const HeatMap &map) { return std::max(map.top(), kLeastTop); }

void scale(const HeatMap &map)
{
    const ImVec2 p = ImGui::GetCursorScreenPos();
    const float wide = ImGui::GetContentRegionAvail().x, high = 10.f;
    constexpr int steps = 32;
    for (int i = 0; i < steps; i++) {
        ImGui::GetWindowDrawList()->AddRectFilled(ImVec2(p.x + wide * i / steps, p.y),
            ImVec2(p.x + wide * (i + 1) / steps, p.y + high), heatColour((float)i / (steps - 1)));
    }
    ImGui::Dummy(ImVec2(wide, high));
    ImGui::Text("0 %% to %.0f %% of the time", 100.f * strongest(map));
}

} // namespace

void HeatView::controls(HeatMap &map)
{
    if (ImGui::Button(shown_ ? "Hide heat map" : "Show heat map")) shown_ = !shown_;
    if (!shown_) return;
    ImGui::SameLine();
    if (ImGui::Button("Clear")) map.clear();
    scale(map);
}

void HeatView::draw(ImDrawList *dl, const HeatMap &map, const uint8_t *walls, int32_t width,
                    int32_t x0, int32_t y0, int32_t x1, int32_t y1, const ToScreen &toScreen) const
{
    if (!shown_) return;
    const float top = strongest(map);
    for (int32_t y = y0; y <= y1; y++) {
        for (int32_t x = x0; x <= x1; x++) {
            const float heat = map.heat(x, y);
            if (heat < kLeastHeat || walls[(size_t)y * width + x]) continue;
            dl->AddRectFilled(toScreen((float)x, (float)y + 1), toScreen((float)x + 1, (float)y), heatColour(heat / top));
        }
    }
}

}
