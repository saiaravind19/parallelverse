/**
 * @file floor_watch_test.cpp
 * @brief `sim2d_floor_watch_test`: heat map, held-up robots and deadlocks, with robots placed by hand.
 */
#include <cmath>
#include <cstdio>
#include <vector>

#include "floor_watch.hpp"

using namespace sim2d;

static int failures = 0; ///< number of failed checks

/// Print PASS or FAIL for one check, and count failures.
static void check(bool ok, const char *what)
{
    printf("  [%s] %s\n", ok ? "PASS" : "FAIL", what);
    if (!ok) failures++;
}

/// A robot at (x, y) that wants to go in the direction (dx, dy).
static WatchedRobot robot(float x, float y, float dx, float dy, int32_t waitsFor = -1)
{
    return { x, y, std::atan2(dy, dx), true, dx, dy, waitsFor };
}

/// Show the same picture for some seconds.
static void hold(FloorWatch &w, double from, double to, const std::vector<WatchedRobot> &robots)
{
    for (double t = from; t < to; t += 0.04) if (w.due(t)) w.look(t, robots);
}

/// Run all checks. Returns 1 on any failure.
int main()
{
    printf("deadlocks\n");
    const std::vector<WatchedRobot> ring { robot(2.5f, 2.5f, 1, 0), robot(3.5f, 2.5f, 0, 1),
                                           robot(3.5f, 3.5f, -1, 0), robot(2.5f, 3.5f, 0, -1) };
    {
        FloorWatch w(10, 10);
        hold(w, 0, 9, ring);
        check(w.deadlocks().empty() && w.heldUpCount() == 0, "9 s are not enough");
        hold(w, 9, 12, ring);
        check(w.deadlocks().size() == 1 && w.deadlocks()[0].size() == 4, "four robots in a circle are one deadlock");
        check(w.deadlockSince() > 9.9 && w.deadlockSince() < 10.5, "it knows since when");
        std::vector<WatchedRobot> freed = ring;
        freed[0].x += 1.f;
        hold(w, 12, 13, freed);
        check(w.deadlocks().empty() && w.heldUpCount() == 3 && w.deadlockSince() < 0, "gone when one drives away");
    }
    {
        FloorWatch w(10, 10);
        hold(w, 0, 12, { robot(2.5f, 2.5f, 1, 0), robot(3.5f, 2.5f, -1, 0), robot(1.5f, 2.5f, 1, 0) });
        check(w.deadlocks().size() == 1 && w.deadlocks()[0].size() == 2 && w.heldUpCount() == 3,
              "two head on are a deadlock, the one behind is only held up");
    }
    {
        FloorWatch w(10, 10);
        hold(w, 0, 12, { robot(2.5f, 2.5f, 1, 0), robot(3.5f, 2.5f, 1, 0), robot(4.5f, 2.5f, 1, 0) });
        check(w.deadlocks().empty() && w.heldUpCount() == 3, "a queue is no deadlock");
    }
    {
        FloorWatch w(10, 10);
        hold(w, 0, 12, { robot(1.5f, 1.5f, 1, 0, 1), robot(8.5f, 8.5f, 1, 0, 0) });
        check(w.deadlocks().size() == 1, "what the planner tells counts more than what is near");
        hold(w, 12, 13, { robot(1.5f, 1.5f, 1, 0, 99), robot(8.5f, 8.5f, 1, 0, 1) });
        check(w.deadlocks().empty(), "a robot that does not exist, or the robot itself, is ignored");
    }
    {
        std::vector<WatchedRobot> idle = ring;
        for (WatchedRobot &r : idle) r.wants = false;
        FloorWatch w(10, 10);
        hold(w, 0, 60, idle);
        check(w.heldUpCount() == 0, "robots with nothing to do are not held up");
        hold(w, 60, 65, ring);
        check(w.heldUpCount() == 0, "waiting starts with the new goal, not before");
    }

    printf("heat map\n");
    {
        FloorWatch w(10, 10);
        for (double t = 0; t < 300; t += 0.2) {
            const bool there = std::fmod(t, 4.0) < 1.0;   // in the cell a quarter of the time
            w.look(t, { robot(5.5f, 5.5f, 1, 0), robot(there ? 2.5f : 7.5f, 2.5f, 1, 0) });
        }
        check(std::fabs(w.heat(5, 5) - 1.f) < 0.01f, "always occupied: 100 %");
        check(std::fabs(w.heat(2, 2) - 0.25f) < 0.03f, "a quarter of the time: 25 %");
        check(w.heat(0, 0) == 0.f && w.heat(-1, 50) == 0.f, "never used, or outside: 0 %");
        hold(w, 300, 600, {});
        check(w.heat(5, 5) < 0.02f, "forgotten after five minutes");
        w.clearHeat();
        check(w.heat(5, 5) == 0.f && w.heatTop() == 0.f, "cleared");
        hold(w, 600, 601, { robot(-3.f, 2.f, 1, 0), robot(1e9f, 2.f, 1, 0) });
        check(true, "robots outside the floor do no harm");
    }
    printf(failures ? "%d FAILED\n" : "all passed\n", failures);
    return failures ? 1 : 0;
}
