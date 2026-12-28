/**
 * @file floor_view.cpp
 * @brief Implementation of floorLegend() and drawFloor(). All colours of the floor are in the table below.
 */
#include "floor_view.hpp"

#include <string>

namespace sim2d {

namespace {

constexpr ImU32 kWall = IM_COL32(90, 90, 100, 255);
constexpr ImU32 kWallBesideBins = IM_COL32(52, 52, 62, 255);  ///< darker, so that the bins stand out
constexpr ImU32 kChute = IM_COL32(8, 8, 10, 255);             ///< the opening of a bin
constexpr ImU32 kShelf = IM_COL32(20, 20, 20, 255);           ///< lines between the levels of a rack
constexpr float kOpening = 0.12f;                             ///< rim around the opening (m)
constexpr float kGap = 0.03f;                                 ///< between coloured lane cells (m)

/// Colour and name of one use.
struct Look { ImU32 colour; const char *name; };

/// In the order of CellUse.
constexpr Look kLooks[(size_t)CellUse::Count] = {
    { 0, "Lane" },
    { kWall, "Wall" },
    { IM_COL32(40, 150, 70, 170), "Loading" },
    { IM_COL32(150, 130, 40, 130), "Queue" },
    { IM_COL32(110, 85, 175, 130), "Waiting" },
    { IM_COL32(170, 60, 50, 170), "Dropping" },
    { IM_COL32(95, 135, 200, 120), "Turning" },
    { IM_COL32(150, 150, 165, 255), "Bin" },
    { IM_COL32(150, 105, 60, 255), "Rack" },
    { IM_COL32(20, 180, 190, 255), "Feeder" },
    { IM_COL32(185, 185, 170, 255), "Walkway" },
};

bool drivable(CellUse use)
{
    return use == CellUse::Lane || use == CellUse::Feed || use == CellUse::Queue || use == CellUse::Waiting ||
           use == CellUse::Dump || use == CellUse::Turn;
}

ImU32 colourOf(const FloorPlan &plan, CellUse use)
{
    return use == CellUse::Wall && plan.binsKnown() ? kWallBesideBins : kLooks[(size_t)use].colour;
}

/// A filled rectangle from (x0, y0) to (x1, y1), in metres.
void box(ImDrawList *dl, const ToScreen &toScreen, float x0, float y0, float x1, float y1, ImU32 colour)
{
    dl->AddRectFilled(toScreen(x0, y1), toScreen(x1, y0), colour);
}

/// One entry of the legend. Two fit beside each other.
void entry(ImU32 colour, const std::string &name, int &count)
{
    if (count++ % 2 == 1) ImGui::SameLine(ImGui::GetContentRegionAvail().x * 0.5f);
    const ImVec2 at = ImGui::GetCursorScreenPos();
    const float side = ImGui::GetTextLineHeight();
    ImGui::GetWindowDrawList()->AddRectFilled(ImVec2(at.x + 1, at.y + 1), ImVec2(at.x + side - 1, at.y + side - 1), colour);
    ImGui::Dummy(ImVec2(side, side));
    ImGui::SameLine();
    ImGui::TextUnformatted(name.c_str());
}

void drawCell(ImDrawList *dl, const FloorPlan &plan, int32_t cell, float x, float y, bool quiet, const ToScreen &toScreen)
{
    const CellUse use = plan.use(cell);
    if (use == CellUse::Lane) return;
    const ImU32 colour = colourOf(plan, use);
    if (drivable(use)) {
        if (!quiet) box(dl, toScreen, x + kGap, y + kGap, x + 1 - kGap, y + 1 - kGap, colour);
        return;
    }
    box(dl, toScreen, x, y, x + 1, y + 1, colour);
    if (use == CellUse::Bin) box(dl, toScreen, x + kOpening, y + kOpening, x + 1 - kOpening, y + 1 - kOpening, kChute);
    for (int32_t k = 1; k < plan.levels(cell); k++) {
        const float shelf = y + (float)k / (float)plan.levels(cell);
        dl->AddLine(toScreen(x + 0.1f, shelf), toScreen(x + 0.9f, shelf), kShelf);
    }
}

} // namespace

void floorLegend(const FloorPlan &plan)
{
    int count = 0;
    for (size_t i = 0; i < (size_t)CellUse::Count; i++) {
        const CellUse use = (CellUse)i;
        if (use == CellUse::Lane || !plan.has(use)) continue;
        std::string name = kLooks[i].name;
        if (use == CellUse::Rack) name += " (" + std::to_string(plan.mostLevels()) + " bins)";
        entry(colourOf(plan, use), name, count);
    }
    if (plan.has(CellUse::Feed)) entry(kParcelColour, "Parcel", count);
}

void drawFloor(ImDrawList *dl, const FloorPlan &plan, int32_t width, int32_t x0, int32_t y0, int32_t x1, int32_t y1,
               bool quiet, const ToScreen &toScreen)
{
    for (int32_t y = y0; y <= y1; y++) {
        for (int32_t x = x0; x <= x1; x++) drawCell(dl, plan, y * width + x, (float)x, (float)y, quiet, toScreen);
    }
    for (const FloorPlan::Outside &s : plan.outside()) {
        box(dl, toScreen, (float)s.x + 0.15f, (float)s.y + 0.15f, (float)s.x + 0.85f, (float)s.y + 0.85f,
            colourOf(plan, CellUse::Station));
    }
}

}
