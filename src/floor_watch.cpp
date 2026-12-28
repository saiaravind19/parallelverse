/**
 * @file floor_watch.cpp
 * @brief Implementation of FloorWatch.
 */
#include "floor_watch.hpp"

#include <algorithm>
#include <cmath>

namespace sim2d {

FloorWatch::FloorWatch(int32_t width, int32_t height, WatchSettings settings)
    : settings_(settings), width_(width), height_(height),
      heat_((size_t)width * height, 0.f), firstIn_((size_t)width * height, -1)
{}

int32_t FloorWatch::cellOf(float x, float y) const
{
    const int32_t cx = (int32_t)std::floor(x), cy = (int32_t)std::floor(y);
    return cx < 0 || cy < 0 || cx >= width_ || cy >= height_ ? -1 : cy * width_ + cx;
}

void FloorWatch::look(double now, const std::vector<WatchedRobot> &robots)
{
    sortIntoCells(robots);
    updateHeat(now);
    updateStanding(now, robots);
    updateDeadlocks(now, robots);
    last_ = now;
    next_ = now + settings_.every;
}

void FloorWatch::sortIntoCells(const std::vector<WatchedRobot> &robots)
{
    std::fill(firstIn_.begin(), firstIn_.end(), -1);
    nextIn_.assign(robots.size(), -1);
    for (size_t r = 0; r < robots.size(); r++) {
        const int32_t c = cellOf(robots[r].x, robots[r].y);
        if (c < 0) continue;
        nextIn_[r] = firstIn_[(size_t)c];
        firstIn_[(size_t)c] = (int32_t)r;
    }
}

// A mean that slowly forgets: every look counts a little, older ones less and less.
void FloorWatch::updateHeat(double now)
{
    const double passed = last_ < 0 ? settings_.every : now - last_;
    const float part = 1.f - std::exp(-(float)passed / settings_.heatMemory);
    weight_ += (1.f - weight_) * part;
    std::vector<float> used;
    for (size_t c = 0; c < heat_.size(); c++) {
        heat_[c] += ((firstIn_[c] >= 0 ? 1.f : 0.f) - heat_[c]) * part;
        if (heat_[c] > 0.001f * weight_) used.push_back(heat_[c]);
    }
    heatTop_ = 0;
    if (used.empty() || weight_ <= 0) return;
    auto top = used.begin() + (std::ptrdiff_t)((used.size() - 1) * 99 / 100);
    std::nth_element(used.begin(), top, used.end());
    heatTop_ = *top / weight_;
}

float FloorWatch::heat(int32_t x, int32_t y) const
{
    if (x < 0 || y < 0 || x >= width_ || y >= height_ || weight_ <= 0) return 0.f;
    return heat_[(size_t)y * width_ + x] / weight_;
}

void FloorWatch::clearHeat()
{
    std::fill(heat_.begin(), heat_.end(), 0.f);
    weight_ = heatTop_ = 0;
}

void FloorWatch::updateStanding(double now, const std::vector<WatchedRobot> &robots)
{
    for (size_t r = anchors_.size(); r < robots.size(); r++) {
        anchors_.push_back({ robots[r].x, robots[r].y, robots[r].theta, now, robots[r].wants });
    }
    anchors_.resize(robots.size());
    standing_.assign(robots.size(), 0.f);
    heldUpCount_ = 0;
    for (size_t r = 0; r < robots.size(); r++) {
        const WatchedRobot &me = robots[r];
        Anchor &a = anchors_[r];
        const float turn = std::fabs(std::remainder(me.theta - a.theta, 2.f * (float)M_PI));
        const bool drove = std::hypot(me.x - a.x, me.y - a.y) > settings_.moved || turn > settings_.turned;
        // Waiting starts when the robot stops or, if it had nothing to do, when it gets a new goal.
        if (drove || !me.wants || !a.wants) a = { me.x, me.y, me.theta, now, me.wants };
        standing_[r] = (float)(now - a.since);
        if (heldUp(r)) heldUpCount_++;
    }
}

int32_t FloorWatch::inTheWay(size_t robot, const std::vector<WatchedRobot> &robots) const
{
    const WatchedRobot &me = robots[robot];
    if (me.waitsFor >= 0) return me.waitsFor;
    const float length = std::hypot(me.dirX, me.dirY);
    if (length <= 0) return -1;
    const int32_t around = (int32_t)std::ceil(settings_.reach);
    int32_t nearest = -1;
    float best = settings_.reach;
    for (int32_t dy = -around; dy <= around; dy++) {
        for (int32_t dx = -around; dx <= around; dx++) {
            const int32_t c = cellOf(me.x + (float)dx, me.y + (float)dy);
            for (int32_t o = c < 0 ? -1 : firstIn_[(size_t)c]; o >= 0; o = nextIn_[(size_t)o]) {
                const float ox = robots[(size_t)o].x - me.x, oy = robots[(size_t)o].y - me.y;
                const float distance = std::hypot(ox, oy);
                if ((size_t)o == robot || distance > best) continue;
                if (ox * me.dirX + oy * me.dirY < settings_.ahead * distance * length) continue;
                best = distance;
                nearest = o;
            }
        }
    }
    return nearest;
}

// Every held-up robot waits for at most one other. Follow that chain; if it comes back, it is a circle.
void FloorWatch::updateDeadlocks(double now, const std::vector<WatchedRobot> &robots)
{
    const size_t n = robots.size();
    std::vector<int32_t> waitsFor(n, -1), seenBy(n, -1);
    for (size_t r = 0; r < n; r++) {
        if (!heldUp(r)) continue;
        const int32_t o = inTheWay(r, robots);
        if (o >= 0 && (size_t)o < n && (size_t)o != r && heldUp((size_t)o)) waitsFor[r] = o;
    }
    deadlocks_.clear();
    for (size_t start = 0; start < n; start++) {
        int32_t r = (int32_t)start;
        while (r >= 0 && seenBy[(size_t)r] < 0) {
            seenBy[(size_t)r] = (int32_t)start;
            r = waitsFor[(size_t)r];
        }
        if (r < 0 || seenBy[(size_t)r] != (int32_t)start) continue; // ends, or joins a chain seen before
        std::vector<int32_t> circle { r };
        for (int32_t o = waitsFor[(size_t)r]; o != r; o = waitsFor[(size_t)o]) circle.push_back(o);
        deadlocks_.push_back(std::move(circle));
    }
    if (deadlocks_.empty()) deadlockSince_ = -1;
    else if (deadlockSince_ < 0) deadlockSince_ = now;
}

}
