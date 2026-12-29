/**
 * @file heat_map.cpp
 * @brief Implementation of HeatMap.
 */
#include "heat_map.hpp"

#include <algorithm>
#include <cmath>

namespace sim2d {

HeatMap::HeatMap(int32_t width, int32_t height, HeatSettings settings)
    : settings_(settings), width_(width), height_(height),
      heat_((size_t)width * height, 0.f), taken_((size_t)width * height, 0)
{}

// A mean that slowly forgets: every look counts a little, older ones less and less.
void HeatMap::look(double now, const std::vector<Point> &robots)
{
    std::fill(taken_.begin(), taken_.end(), 0);
    for (const Point &p : robots) {
        const int32_t x = (int32_t)std::floor(p.x), y = (int32_t)std::floor(p.y);
        if (x >= 0 && y >= 0 && x < width_ && y < height_) taken_[(size_t)y * width_ + x] = 1;
    }
    const double passed = last_ < 0 ? settings_.every : now - last_;
    const float part = 1.f - std::exp(-(float)passed / settings_.memory);
    weight_ += (1.f - weight_) * part;
    std::vector<float> used;
    for (size_t c = 0; c < heat_.size(); c++) {
        heat_[c] += ((float)taken_[c] - heat_[c]) * part;
        if (heat_[c] > 0.001f * weight_) used.push_back(heat_[c]);
    }
    last_ = now;
    next_ = now + settings_.every;
    top_ = 0;
    if (used.empty() || weight_ <= 0) return;
    auto top = used.begin() + (std::ptrdiff_t)((used.size() - 1) * 99 / 100);
    std::nth_element(used.begin(), top, used.end());
    top_ = *top / weight_;
}

float HeatMap::heat(int32_t x, int32_t y) const
{
    if (x < 0 || y < 0 || x >= width_ || y >= height_ || weight_ <= 0) return 0.f;
    return heat_[(size_t)y * width_ + x] / weight_;
}

void HeatMap::clear()
{
    std::fill(heat_.begin(), heat_.end(), 0.f);
    weight_ = top_ = 0;
}

}
