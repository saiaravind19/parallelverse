/**
 * @file parcel_counter_test.cpp
 * @brief Checks ParcelCounter with robots moved by hand. Prints PASS or FAIL per check.
 */
#include <cmath>
#include <cstdio>

#include "parcel_counter.hpp"

using namespace sim2d;

static int failed = 0;

static void check(bool ok, const char *what)
{
    printf("%s  %s\n", ok ? "PASS" : "FAIL", what);
    failed += !ok;
}

/// Look at robots that do this for `seconds`, five times a second.
static void keep(ParcelCounter &c, double &t, double seconds, const std::vector<ParcelCounter::Robot> &robots)
{
    for (const double end = t + seconds; t < end - 1e-6; t += 0.2) c.look(t, robots);
}

int main()
{
    // One row: loading, lane, dropping, dropping.
    bs2d::Map map;
    map.width = 4;
    map.height = 1;
    map.occupied = { 0, 0, 0, 0 };
    map.zones = { 'F', 0, 'D', 'D' };
    const FloorPlan plan(map, "");
    ParcelCounter c(plan, 4);
    double t = 0;
    check(c.useful() && c.total() == 0 && c.perHour() == 0, "it starts empty");

    keep(c, t, 2, { { 2.5f, 0.5f, 0.f } });
    check(c.total() == 0, "standing at a bin without a parcel is no delivery");
    keep(c, t, 1, { { 0.5f, 0.5f, 1.f } });
    check(!c.carries(0), "driving through the loading cell loads nothing");
    keep(c, t, 1, { { 0.5f, 0.5f, 0.f } });
    check(c.carries(0), "standing there loads a parcel");
    keep(c, t, 1, { { 2.5f, 0.5f, 1.f } });
    check(c.carries(0) && c.total() == 0, "driving past a bin keeps it");
    keep(c, t, 3, { { 3.5f, 0.5f, 0.f } });
    check(!c.carries(0) && c.total() == 1, "standing at the bin delivers it, once");
    check(std::fabs(c.perHour() - 3600.f / 7.8f) < 1.f, "one parcel in the 7.8 s between the first and the last look");
    keep(c, t, 61, { { 1.5f, 0.5f, 1.f } });
    check(c.perHour() == 0 && c.total() == 1, "a minute later the rate is 0 and the total stays");

    map.zones = { 0, 0, 0, 0 };
    const FloorPlan bare(map, "");
    check(!ParcelCounter(bare, 4).useful(), "a floor without such cells has no parcels to count");
    printf("%d checks failed\n", failed);
    return failed ? 1 : 0;
}
