/**
 * @file floor_watch.hpp
 * @brief FloorWatch: heat map, held-up robots and deadlocks of one world.
 *
 * Works from what a robot does and what it was told, not from any planner.
 * It has no dependency on the simulator, so it can be tested alone
 * (floor_watch_test.cpp).
 */
#pragma once

#include <cstdint>
#include <vector>

namespace sim2d {

/// Numbers to change. All times are simulated seconds.
struct WatchSettings {
    float every = 0.2f;        ///< s between two looks at the floor. Smaller costs more computing time
    float heatMemory = 60.f;   ///< s the heat map remembers. Smaller follows the traffic faster
    float heldUpAfter = 10.f;  ///< s a robot that wants to drive must stand still to count as held up
    float moved = 0.3f;        ///< m a robot must move to count as driving
    float turned = 0.3f;       ///< rad a robot must turn to count as driving
    float reach = 1.5f;        ///< m ahead in which another robot counts as in the way
    float ahead = 0.7f;        ///< cosine of the half angle that counts as ahead (0.7 = 45 degrees)
};

/// What FloorWatch needs to know about one robot.
struct WatchedRobot {
    float x = 0;            ///< m
    float y = 0;            ///< m
    float theta = 0;        ///< rad
    bool wants = false;     ///< has somewhere to go
    float dirX = 0;         ///< direction it wants to go in, any length; (0, 0) = not known
    float dirY = 0;         ///< see dirX
    int32_t waitsFor = -1;  ///< robot it waits for, as told by the planner; -1 = not told
};

/**
 * @brief Watches one world.
 *
 * - **Heat**: the share of the last minute or so in which a robot was in the cell.
 * - **Held up**: the robot wants to drive but stood still for `heldUpAfter`.
 * - **Deadlock**: held-up robots that wait for each other in a circle.
 */
class FloorWatch {
public:
    /// Watch a floor of `width` x `height` cells of 1 m.
    FloorWatch(int32_t width, int32_t height, WatchSettings settings = {});

    /// True if the next look is due at simulated time `now` (s).
    bool due(double now) const { return now >= next_; }

    /// Look at all robots at simulated time `now` (s). Robot ids are the indexes.
    void look(double now, const std::vector<WatchedRobot> &robots);

    /// Forget the heat map.
    void clearHeat();

    /// Share of the time a robot was in the cell, 0 to 1.
    float heat(int32_t x, int32_t y) const;

    /// Heat for the strongest colour: only 1 in 100 used cells is hotter, so one hot cell does not hide the rest.
    float heatTop() const { return heatTop_; }

    /// Seconds this robot has been standing although it wants to drive; 0 if it drives or has nothing to do.
    float standing(size_t robot) const { return robot < standing_.size() ? standing_[robot] : 0.f; }

    /// True if this robot is held up.
    bool heldUp(size_t robot) const { return standing(robot) >= settings_.heldUpAfter; }

    /// Number of held-up robots.
    int32_t heldUpCount() const { return heldUpCount_; }

    /// Circles of robots that wait for each other. Every robot waits for the next one, the last for the first.
    const std::vector<std::vector<int32_t>> &deadlocks() const { return deadlocks_; }

    /// Simulated time (s) since when there has been a deadlock without a break; -1 = none now.
    double deadlockSince() const { return deadlockSince_; }

private:
    /// Where a robot last moved.
    struct Anchor { float x, y, theta; double since; bool wants; };

    void updateHeat(double now);
    void updateStanding(double now, const std::vector<WatchedRobot> &robots);
    void updateDeadlocks(double now, const std::vector<WatchedRobot> &robots);
    void sortIntoCells(const std::vector<WatchedRobot> &robots);
    int32_t inTheWay(size_t robot, const std::vector<WatchedRobot> &robots) const;
    int32_t cellOf(float x, float y) const; ///< -1 = outside

    WatchSettings settings_;
    int32_t width_, height_;
    double next_ = 0;                  ///< time of the next look
    double last_ = -1;                 ///< time of the last look; -1 = none yet
    float weight_ = 0;                 ///< how full the memory of the heat map is, 0 to 1
    float heatTop_ = 0;
    std::vector<float> heat_;          ///< per cell, still to be divided by weight_
    std::vector<int32_t> firstIn_;     ///< per cell: a robot in it, or -1
    std::vector<int32_t> nextIn_;      ///< per robot: the next one in the same cell, or -1
    std::vector<Anchor> anchors_;      ///< per robot
    std::vector<float> standing_;      ///< per robot, s
    int32_t heldUpCount_ = 0;
    std::vector<std::vector<int32_t>> deadlocks_;
    double deadlockSince_ = -1;
};

}
