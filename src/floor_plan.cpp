/**
 * @file floor_plan.cpp
 * @brief Implementation of FloorPlan.
 */
#include "floor_plan.hpp"

#include <algorithm>
#include <fstream>
#include <sstream>

namespace sim2d {

namespace {

CellUse useOfZone(char zone)
{
    switch (zone) {
    case 'F': return CellUse::Feed;
    case 'Q': case 'P': return CellUse::Queue;
    case 'W': return CellUse::Waiting;
    case 'D': return CellUse::Dump;
    default: return zone >= '1' && zone <= '9' ? CellUse::Turn : CellUse::Lane;
    }
}

} // namespace

FloorPlan::FloorPlan(const bs2d::Map &map, const std::string &layoutPath)
{
    const size_t cells = map.occupied.size();
    uses_.resize(cells);
    levels_.assign(cells, 0);
    for (size_t c = 0; c < cells; c++) uses_[c] = map.occupied[c] ? CellUse::Wall : useOfZone(map.zones[c]);

    const size_t dot = layoutPath.rfind(".csv");
    if (dot != std::string::npos) readBins(layoutPath.substr(0, dot) + ".bins.csv", map);

    for (CellUse u : uses_) has_[(size_t)u] = true;
    if (!outside_.empty()) has_[(size_t)CellUse::Station] = true;
    for (uint8_t n : levels_) mostLevels_ = std::max(mostLevels_, (int32_t)n);
}

// Same grid as the layout, top row first. Entries beyond the grid are ignored.
void FloorPlan::readBins(const std::string &path, const bs2d::Map &map)
{
    std::ifstream file(path);
    if (!file) return;
    binsKnown_ = true;
    std::string line, entry;
    for (int32_t y = map.height - 1; y >= 0 && std::getline(file, line); y--) {
        std::istringstream row(line);
        for (int32_t x = 0; x < map.width && std::getline(row, entry, ','); x++) {
            if (!entry.empty()) setBin(entry, map, x, y);
        }
    }
}

void FloorPlan::setBin(const std::string &entry, const bs2d::Map &map, int32_t x, int32_t y)
{
    const size_t cell = (size_t)(y * map.width + x);
    const bool wall = map.occupied[cell] != 0;
    if (entry[0] == 'S' && !wall) {
        // The feeding cell itself is at the edge, so the station is beside the floor.
        if (x == 0) outside_.push_back({ -1, y });
        else if (x == map.width - 1) outside_.push_back({ map.width, y });
    }
    if (!wall) return;
    if (entry[0] == 'S') uses_[cell] = CellUse::Station;
    if (entry[0] == 'W') uses_[cell] = CellUse::Walkway;
    if (entry[0] < '0' || entry[0] > '9') return;
    const auto above = std::count(entry.begin(), entry.end(), '/');
    uses_[cell] = above ? CellUse::Rack : CellUse::Bin;
    if (above) levels_[cell] = (uint8_t)std::min<long>(above + 1, 255);
}

}
