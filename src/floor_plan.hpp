/**
 * @file floor_plan.hpp
 * @brief FloorPlan: what every cell of a layout is for. Only for the window; the simulation does not use it.
 *
 * @see docs/layout_rules.md, "Zones" and "Bins"
 */
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "map.hpp"

namespace sim2d {

/// What a cell is for.
enum class CellUse : uint8_t {
    Lane,      ///< robots drive here
    Wall,      ///< anything robots cannot enter and that is nothing of the below
    Feed,      ///< a robot gets its parcel here (zone F)
    Queue,     ///< in front of a feeder (zone Q or P)
    Waiting,   ///< waiting area (zone W)
    Dump,      ///< a robot drops its parcel here (zone D)
    Turn,      ///< link for turning round (zones 1 to 9)
    Bin,       ///< one bin beside a dumping cell
    Rack,      ///< several bins above each other, see FloorPlan::levels()
    Station,   ///< a person or machine that feeds the robots
    Walkway,   ///< for people
    Count      ///< number of uses, not a use
};

/// The uses of all cells of one layout.
class FloorPlan {
public:
    /// A station beside the grid, for layouts whose feeders stand off the floor.
    struct Outside { int32_t x, y; };  ///< cell; x is -1 or the width

    FloorPlan() = default;

    /// Zones come from `map`, bins from "NAME.bins.csv" beside the layout "NAME.csv" if there is such a file.
    FloorPlan(const bs2d::Map &map, const std::string &layoutPath);

    /// What the cell is for. `cell` = y * width + x.
    CellUse use(int32_t cell) const { return uses_[(size_t)cell]; }

    /// Bins above each other in the cell; 0 if it is no rack.
    int32_t levels(int32_t cell) const { return levels_[(size_t)cell]; }

    /// Most levels of any rack; 0 without racks.
    int32_t mostLevels() const { return mostLevels_; }

    /// Is there a cell (or a station beside the grid) with this use?
    bool has(CellUse use) const { return has_[(size_t)use]; }

    /// The layout has a bins file, so walls that are no bins are known to be plain walls.
    bool binsKnown() const { return binsKnown_; }

    /// Stations beside the grid.
    const std::vector<Outside> &outside() const { return outside_; }

private:
    void readBins(const std::string &path, const bs2d::Map &map);
    void setBin(const std::string &entry, const bs2d::Map &map, int32_t x, int32_t y);

    std::vector<CellUse> uses_;
    std::vector<uint8_t> levels_;
    std::vector<Outside> outside_;
    bool has_[(size_t)CellUse::Count] = {};
    bool binsKnown_ = false;
    int32_t mostLevels_ = 0;
};

}
