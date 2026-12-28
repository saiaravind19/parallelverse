/**
 * @file heat_map_test.cpp
 * @brief Checks HeatMap with robots placed by hand. Prints PASS or FAIL per check.
 */
#include <cmath>
#include <cstdio>

#include "heat_map.hpp"

using namespace sim2d;

static int failed = 0;

static void check(bool ok, const char *what)
{
    printf("%s  %s\n", ok ? "PASS" : "FAIL", what);
    failed += !ok;
}

int main()
{
    HeatMap map(5, 4);
    check(map.heat(1, 1) == 0 && map.top() == 0, "nothing before the first look");
    check(map.due(0), "the first look is due at once");

    // One robot stays in (1, 1), one is in (3, 2) half of the time, one is outside the floor.
    double t = 0;
    for (int i = 0; i < 1500; i++, t += 0.2) {
        map.look(t, { { 1.5f, 1.5f }, { i % 2 ? 3.5f : 2.5f, 2.5f }, { -1.f, 9.f } });
    }
    check(!map.due(t - 0.1) && map.due(t + 0.01), "the next look is due 0.2 s later");
    check(std::fabs(map.heat(1, 1) - 1.f) < 0.01f, "always there: 100 %");
    check(std::fabs(map.heat(3, 2) - 0.5f) < 0.01f, "half of the time there: 50 %");
    check(map.heat(0, 0) == 0 && map.heat(-1, 9) == 0, "never there, or outside: 0 %");
    check(std::fabs(map.top() - 0.5f) < 0.01f || std::fabs(map.top() - 1.f) < 0.01f, "the top is one of the used cells");

    for (int i = 0; i < 300; i++, t += 0.2) map.look(t, {});
    check(std::fabs(map.heat(1, 1) - std::exp(-1.f)) < 0.02f, "a minute later about a third is left");

    map.clear();
    check(map.heat(1, 1) == 0 && map.top() == 0, "clear forgets everything");
    printf("%d checks failed\n", failed);
    return failed ? 1 : 0;
}
