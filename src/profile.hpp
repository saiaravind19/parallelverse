/**
 * @file profile.hpp
 * @brief Trapezoidal speed profile used in waypoint mode.
 */
#pragma once
#include <algorithm>
#include <cmath>

#include "gpu_fn.hpp"

namespace bs2d {

/**
 * @brief Speed for the next step of a trapezoidal profile along a straight segment.
 *
 * Starts at 0, accelerates at aMax up to vMax, cruises, then slows down so
 * the robot arrives at the goal with speed 0. If the segment is too short to
 * reach vMax, the profile is triangular. The speed is never above
 * `sqrt(2 * aMax * s)`, so the robot can always stop in time.
 *
 * @param s    remaining distance to the goal (m)
 * @param v    current speed (m/s)
 * @param vMax top speed (m/s)
 * @param aMax acceleration limit (m/s^2)
 * @param dt   step length (s)
 * @return speed to use for this step, in [0, vMax]
 */
SIM2D_FN inline float trapezoidSpeed(float s, float v, float vMax, float aMax, float dt)
{
    if (s <= 1e-4f) {
        return 0.f;
    }
    // Speed from which we can still stop exactly at the goal.
    float v_stop = std::sqrt(2.f * aMax * s);
    float target = std::min(vMax, v_stop);
    // Accelerate or decelerate toward target, limited by aMax per step.
    float dv = std::clamp(target - v, -aMax * dt, aMax * dt);
    return std::clamp(v + dv, 0.f, vMax);
}

} // namespace bs2d
