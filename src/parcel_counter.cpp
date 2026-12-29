/**
 * @file parcel_counter.cpp
 * @brief Implementation of ParcelCounter.
 */
#include "parcel_counter.hpp"

#include <algorithm>
#include <cmath>

namespace sim2d {

ParcelCounter::ParcelCounter(const FloorPlan &plan, int32_t width, ParcelSettings settings)
    : plan_(plan), width_(width), settings_(settings),
      useful_(plan.has(CellUse::Feed) && plan.has(CellUse::Dump))
{}

void ParcelCounter::look(double now, const std::vector<Robot> &robots)
{
    if (!useful_) return;
    if (first_ < 0) first_ = now;
    now_ = now;
    states_.resize(robots.size());
    for (size_t r = 0; r < robots.size(); r++) {
        State &s = states_[r];
        const int32_t cell = (int32_t)robots[r].y * width_ + (int32_t)robots[r].x;
        if (std::fabs(robots[r].v) > settings_.still || cell != s.cell) {
            s.cell = cell;
            s.since = now;
            continue;
        }
        if (now - s.since < settings_.stand) continue;
        const CellUse use = plan_.use(cell);
        if (use == CellUse::Feed) s.loaded = true;
        if (use != CellUse::Dump || !s.loaded) continue;
        s.loaded = false;
        total_++;
        delivered_.push_back(now);
    }
    while (!delivered_.empty() && delivered_.front() <= now - settings_.span) delivered_.pop_front();
}

float ParcelCounter::perHour() const
{
    const double span = std::min<double>(settings_.span, now_ - first_);
    return span <= 0 ? 0.f : (float)((double)delivered_.size() * 3600 / span);
}

}
