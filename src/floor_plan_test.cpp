/**
 * @file floor_plan_test.cpp
 * @brief Checks FloorPlan: zones from the layout, bins from the file beside it. Prints PASS or FAIL per check.
 */
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>

#include "floor_plan.hpp"

using namespace sim2d;

static int failed = 0;

static void check(bool ok, const char *what)
{
    printf("%s  %s\n", ok ? "PASS" : "FAIL", what);
    failed += !ok;
}

static FloorPlan load(const std::string &path, bs2d::Map &map)
{
    std::string err;
    check(bs2d::loadMapCSV(path, map, err), "the layout loads");
    return FloorPlan(map, path);
}

int main()
{
    const auto folder = std::filesystem::temp_directory_path() / "sim2d_floor_plan_test";
    std::filesystem::create_directories(folder);
    const std::string layout = (folder / "floor.csv").string(), bins = (folder / "floor.bins.csv").string();
    // Top row first: walls, then feeding, queue, waiting; below dumping, turning, a lane with a zone X, a lane without.
    std::ofstream(layout) << ",,,\n"
                             "\"(-,-,>,-,F)\",\"(-,-,>,-,Q)\",\"(-,-,>,-,W)\",1\n"
                             "\"(-,-,>,-,D)\",\"(-,-,>,-,1)\",\"(-,-,>,-,X)\",\"(-,-,>,-)\"\n";
    std::filesystem::remove(bins);

    bs2d::Map map;
    const FloorPlan bare = load(layout, map);
    check(map.width == 4 && map.height == 3, "4 x 3 cells");
    check(!bare.binsKnown() && bare.use(8) == CellUse::Wall, "without a bins file a wall is a wall");
    check(bare.use(4) == CellUse::Feed && bare.use(5) == CellUse::Queue && bare.use(6) == CellUse::Waiting, "zones F, Q, W");
    check(bare.use(0) == CellUse::Dump && bare.use(1) == CellUse::Turn, "zones D and 1");
    check(bare.use(2) == CellUse::Lane && bare.use(3) == CellUse::Lane, "a crossing and a plain cell are lanes");

    std::ofstream(bins) << "7,1/2/3,S,W\nS,,,\n,,,\nextra,row\n";
    const FloorPlan full = load(layout, map);
    check(full.use(8) == CellUse::Bin && full.levels(8) == 0, "a number is a bin");
    check(full.use(9) == CellUse::Rack && full.levels(9) == 3 && full.mostLevels() == 3, "1/2/3 is a rack of three");
    check(full.use(10) == CellUse::Station && full.use(11) == CellUse::Walkway, "S and W");
    check(full.use(4) == CellUse::Feed && full.outside().size() == 1 && full.outside()[0].x == -1 && full.outside()[0].y == 1,
          "S on a lane at the edge is a station beside the floor");
    check(full.has(CellUse::Rack) && full.has(CellUse::Station) && !bare.has(CellUse::Rack), "it knows what the floor has");

    std::filesystem::remove_all(folder);
    printf("%d checks failed\n", failed);
    return failed ? 1 : 0;
}
