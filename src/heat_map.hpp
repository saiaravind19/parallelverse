/**
 * @file heat_map.hpp
 * @brief HeatMap: how much of the time a robot was in each cell of one world.
 *
 * It only needs the positions, and has no dependency on the simulator, so it
 * can be tested alone (heat_map_test.cpp).
 */
#pragma once

#include <cstdint>
#include <vector>

namespace sim2d {

/// Numbers to change. All times are simulated seconds.
struct HeatSettings {
    float every = 0.2f;    ///< s between two looks at the floor. Smaller costs more computing time
    float memory = 60.f;   ///< s the heat map remembers. Smaller follows the traffic faster
};

/// The heat map of one world.
class HeatMap {
public:
    /// A robot's position (m).
    struct Point { float x, y; };

    /// For a floor of `width` x `height` cells of 1 m.
    HeatMap(int32_t width, int32_t height, HeatSettings settings = {});

    /// True if the next look is due at simulated time `now` (s).
    bool due(double now) const { return now >= next_; }

    /// Look at all robots at simulated time `now` (s).
    void look(double now, const std::vector<Point> &robots);

    /// Forget everything.
    void clear();

    /// Share of the time a robot was in the cell, 0 to 1.
    float heat(int32_t x, int32_t y) const;

    /// Heat for the strongest colour: only 1 in 100 used cells is hotter, so one hot cell does not hide the rest.
    float top() const { return top_; }

private:
    HeatSettings settings_;
    int32_t width_, height_;
    double next_ = 0;              ///< time of the next look
    double last_ = -1;             ///< time of the last look; -1 = none yet
    float weight_ = 0;             ///< how full the memory is, 0 to 1
    float top_ = 0;
    std::vector<float> heat_;      ///< per cell, still to be divided by weight_
    std::vector<uint8_t> taken_;   ///< per cell: 1 = a robot is in it now
};

}
