/**
 * @file parcel_counter.hpp
 * @brief ParcelCounter: which robots carry a parcel, and how many parcels were delivered in one world.
 *
 * Nobody tells it. It goes by what the robots do: one that stood in a loading
 * cell carries a parcel, and one that then stood in a dropping cell has
 * delivered it. A robot held up in a dropping cell on its way is counted a
 * little early, but every parcel counts only once.
 */
#pragma once

#include <cstdint>
#include <deque>
#include <vector>

#include "floor_plan.hpp"

namespace sim2d {

/// Numbers to change. All times are simulated seconds.
struct ParcelSettings {
    float still = 0.05f;   ///< m/s below which a robot counts as standing
    float stand = 0.6f;    ///< s it must stand in the cell. Must be shorter than loading and dropping take
    float span = 60.f;     ///< s over which the parcels per hour are counted. Larger is steadier, but slower to follow
};

/// The parcels of one world.
class ParcelCounter {
public:
    /// What it needs to know about one robot: position (m) and speed (m/s).
    struct Robot { float x, y, v; };

    /// `plan` must outlive the counter. `width`: cells of the layout in x.
    ParcelCounter(const FloorPlan &plan, int32_t width, ParcelSettings settings = {});

    /// Does this floor have cells for loading and for dropping?
    bool useful() const { return useful_; }

    /// Look at all robots at simulated time `now` (s), several times a second. Robot ids are the indexes.
    void look(double now, const std::vector<Robot> &robots);

    /// Does this robot carry a parcel?
    bool carries(size_t robot) const { return robot < states_.size() && states_[robot].loaded; }

    /// Parcels delivered so far.
    int64_t total() const { return total_; }

    /// Parcels per hour, from the last `span` seconds (or since the first look, if that is less).
    float perHour() const;

private:
    /// Since when a robot has been standing in which cell, and whether it is loaded.
    struct State { int32_t cell = -1; double since = 0; bool loaded = false; };

    const FloorPlan &plan_;
    int32_t width_;
    ParcelSettings settings_;
    bool useful_;
    std::vector<State> states_;
    std::deque<double> delivered_;   ///< times (s) of the parcels within the span
    int64_t total_ = 0;
    double first_ = -1, now_ = 0;    ///< time of the first and the last look
};

}
