/**
 * @file bench.cpp
 * @brief `sim2d_bench`: headless speed test of Manager::step().
 *
 * Usage: `sim2d_bench <worlds> <robots_per_world> <steps> [robot_slots] [extra_added_at_run_time] [--gpu] [--compare]`
 *
 * Builds copies of an open 100 x 100 map with robots on a 2 m lattice, sends
 * each robot round a small square, and reports steps/s and robot-steps/s.
 *
 * `--gpu` times the GPU instead of the CPU. These cases are timed:
 * - states read: every robot's state is available to the host after each step
 * - no reading (GPU only): the states stay on the GPU
 * - control loop: like reinforcement learning. Before each step every robot
 *   gets a new random velocity, and after it the host reads every state.
 * - control loop on GPU: the same, with velocities and states in GPU memory
 *
 * A few steps run before the clock starts, so one-off start-up costs are not
 * counted.
 * `--compare` runs the CPU and the GPU side by side, without timing them, and
 * reports how far apart the robots end up. It fails if they disagree.
 */
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "mgr.hpp"

using namespace sim2d;

/// The path of robot `r`: round a small square, as many times as a path can hold.
static std::vector<Vec2> squarePath(int r)
{
    float x = 2.5f + 2.f * (r % 45), y = 2.5f + 2.f * (r / 45);
    std::vector<Vec2> path;
    while (path.size() + 4 <= (size_t)limits::maxWaypoints) {
        path.insert(path.end(), { {x + 1.f, y}, {x + 1.f, y + 1.f},
                                  {x, y + 1.f}, {x, y} });
    }
    return path;
}

/// Step the CPU and GPU backends together and compare every robot. Returns 1 if they disagree.
static int compareBackends(const std::vector<WorldSpec> &worlds, int nr,
                           int steps, int cap)
{
    Manager cpu(Manager::Config { 0.04f, cap, false }, worlds);
    Manager gpu(Manager::Config { 0.04f, cap, true }, worlds);
    // Must end up exactly like `gpu`, although it runs all its steps at once.
    Manager batch(Manager::Config { 0.04f, cap, true }, worlds);
    int nw = (int)worlds.size();
    for (int wi = 0; wi < nw; wi++)
        for (int r = 0; r < nr; r++) {
            cpu.setWaypoints(wi, r, squarePath(r));
            gpu.setWaypoints(wi, r, squarePath(r));
            batch.setWaypoints(wi, r, squarePath(r));
        }

    // Rounding differs slightly between the two, so a robot may reach a
    // waypoint one step earlier on one side. Allow for that much movement.
    const float limit = 0.1f;
    float worst = 0.f, travelled = 0.f;
    long flags = 0, far = 0;
    for (int i = 0; i < steps; i++) {
        cpu.step();
        gpu.step();
        for (int wi = 0; wi < nw; wi++)
            for (int r = 0; r < nr; r++) {
                RobotState a = cpu.robotState(wi, r), b = gpu.robotState(wi, r);
                float d = std::hypot(a.x - b.x, a.y - b.y);
                if (!(d <= limit)) far++;  // also counts NaN
                worst = std::fmax(worst, d);
                flags += a.active != b.active || a.stopped != b.stopped ||
                         a.hitRobot != b.hitRobot || a.count != b.count;
                travelled = std::fmax(travelled,
                    std::hypot(a.x - worlds[wi].spawns[r].x,
                               a.y - worlds[wi].spawns[r].y));
            }
    }
    batch.step((uint32_t)steps);
    long batch_diff = 0;
    for (int wi = 0; wi < nw; wi++)
        for (int r = 0; r < nr; r++) {
            RobotState a = gpu.robotState(wi, r), b = batch.robotState(wi, r);
            batch_diff += memcmp(&a, &b, sizeof(a)) != 0;
        }
    bool ok = batch_diff == 0 && far == 0 && flags == 0 && travelled > 0.5f;
    printf("compare: worlds=%d robots/world=%d steps=%d | largest position "
           "difference %.6f m | %ld over %.2f m | %ld flag mismatches | "
           "%ld robots differ when steps run together | "
           "furthest travel %.2f m | %s\n", nw, nr, steps, worst, far, limit,
           flags, batch_diff, travelled, ok ? "MATCH" : "MISMATCH");
    return ok ? 0 : 1;
}

/// Run the benchmark described in the file comment.
int main(int argc, char **argv)
{
    bool gpu = false, compare = false;
    int n = 1;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--gpu") == 0) gpu = true;
        else if (strcmp(argv[i], "--compare") == 0) compare = true;
        else argv[n++] = argv[i];
    }
    argc = n;
    if ((gpu || compare) && !Manager::gpuSupported()) {
        printf("this build has no GPU support\n");
        return 1;
    }

    int nw = argc > 1 ? atoi(argv[1]) : 1;
    int nr = argc > 2 ? atoi(argv[2]) : 100;
    int steps = argc > 3 ? atoi(argv[3]) : 500;
    int cap = argc > 4 ? atoi(argv[4]) : 0;  // robot slots per world (0 = default)
    int extra = argc > 5 ? atoi(argv[5]) : 0; // robots added to every world after launch
    // Open 100 x 100 map with a wall border; robots on a 2 m lattice.
    WorldSpec w {};
    w.map.width = w.map.height = 100;
    for (int y = 0; y < 100; y++)
        for (int x = 0; x < 100; x++)
            w.map.cells[y * 100 + x] = (x == 0 || y == 0 || x == 99 || y == 99);
    for (int i = 0; i < nr; i++) {
        Sim::RobotSpawn s {};
        s.x = 2.5f + 2.f * (i % 45);
        s.y = 2.5f + 2.f * (i / 45);
        s.radius = 0.3f; s.vMax = 2.f; s.aMax = 1.f; s.omegaMax = 1.f;
        s.active = 1;
        w.spawns.push_back(s);
    }
    std::vector<WorldSpec> worlds(nw, w);

    if (compare) return compareBackends(worlds, nr, steps, cap);

    auto t0 = std::chrono::steady_clock::now();
    Manager mgr(Manager::Config { 0.04f, cap, gpu }, worlds);
    auto t1 = std::chrono::steady_clock::now();

    for (int wi = 0; wi < nw; wi++)
        for (int r = 0; r < nr; r++) mgr.setWaypoints(wi, r, squarePath(r));

    // Robots added while the sim runs (same path as the GUI button).
    auto ta = std::chrono::steady_clock::now();
    int added = 0;
    for (int wi = 0; wi < nw && extra > 0; wi++) {
        auto spots = mgr.autoPlace(wi, extra, RobotDefaults {});
        std::string why;
        for (auto &sp : spots) added += mgr.addRobot(wi, sp, why) >= 0;
    }
    double add_ms = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - ta).count() * 1000.0;
    if (extra > 0) {
        printf("added %d robots at run time in %.2f ms\n", added, add_ms);
    }

    // Warm up: the first steps upload the paths and wake the GPU.
    mgr.step(20);
    mgr.robotStates();

    double setup = std::chrono::duration<double>(t1 - t0).count();
    auto report = [&](const char *what, auto &&run_steps) {
        mgr.sync();
        auto t2 = std::chrono::steady_clock::now();
        run_steps();
        mgr.sync();
        auto t3 = std::chrono::steady_clock::now();
        double run = std::chrono::duration<double>(t3 - t2).count();
        printf("%s, %s: worlds=%d robots/world=%d capacity=%d | setup %.2fs | "
               "%.1f steps/s (%.3f ms/step) | %.2fM robot-steps/s | "
               "sim speed %.1fx real time\n",
               gpu ? "GPU" : "CPU", what, nw, nr + extra, mgr.maxRobots(),
               setup, steps / run, 1000.0 * run / steps,
               (double)nw * (nr + extra) * steps / run / 1e6, steps / run * 0.04);
    };

    report("states read", [&] {
        for (int i = 0; i < steps; i++) {
            mgr.step();
            mgr.robotStates();
        }
    });
    if (gpu) report("no reading", [&] { mgr.step((uint32_t)steps); });

    // A few sets of random velocities, made before the clock starts.
    std::string why;
    for (int wi = 0; wi < nw; wi++)
        for (int r = 0; r < nr + extra; r++)
            mgr.setControlMode(wi, r, kModeVelocity, why);
    std::vector<std::vector<Vec2>> actions(8);
    uint32_t rng = 1;
    auto random = [&rng](float limit) {
        rng = rng * 1664525u + 1013904223u;
        return ((rng >> 8) / 8388608.f - 1.f) * limit;
    };
    for (auto &a : actions)
        for (size_t i = 0; i < (size_t)nw * mgr.maxRobots(); i++)
            a.push_back(Vec2 { random(2.f), random(1.f) });
    mgr.step();
    report("control loop", [&] {
        for (int i = 0; i < steps; i++) {
            mgr.setVelocities(actions[i % actions.size()]);
            mgr.step();
            mgr.robotStates();
        }
    });
    // The same with the control code on the GPU, so nothing is copied. The
    // velocities stay the same here: making new ones is the control code's job.
    if (gpu) report("control loop on GPU", [&] {
        for (int i = 0; i < steps; i++) mgr.stepOnGpu();
    });
    return 0;
}
