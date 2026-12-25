/**
 * @file gpu_backend.cpp
 * @brief Implementation of sim2d::GpuBackend.
 */
#include "gpu_backend.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>

namespace sim2d {

/// Per map cell: one bit for each wall, or cell outside the map, in its 3x3 block.
static void markWallsNearby(const MapGrid &m, std::vector<uint16_t> &out)
{
    for (int32_t y = 0; y < m.height; y++) {
        for (int32_t x = 0; x < m.width; x++) {
            uint16_t bits = 0;
            for (int32_t k = 0; k < 9; k++) {
                int32_t cx = x + k % 3 - 1, cy = y + k / 3 - 1;
                bool wall = cx < 0 || cy < 0 || cx >= m.width ||
                            cy >= m.height || m.cells[cy * m.width + cx];
                bits |= (uint16_t)(wall << k);
            }
            out.push_back(bits);
        }
    }
}

/// Smallest power of 2 that is at least `n`, and at least 8.
static int32_t powerOf2(int64_t n)
{
    int32_t p = 8;
    while (p < n) p *= 2;
    return p;
}

/// Choose the robot grid of a world from its robot count and largest robot.
static void sizeGrid(GpuWorld &w)
{
    // Grid cells are this wide, so that a search covers few of them. The
    // table is at least 8 x 8 and a search spans at most 3 x 3 cells, so it
    // never visits the same entry twice.
    float side = std::max(0.5f, 4.f * w.maxRadius);
    w.invCell = 1.f / side;
    int64_t want = std::max<int64_t>(w.robots, 64);
    int32_t x = 8, y = 8;
    while ((int64_t)x * y < want) (x <= y ? x : y) *= 2;
    // More entries than the map has cells would be wasted.
    w.maskX = std::min(x, powerOf2((int64_t)std::ceil(w.width / side))) - 1;
    w.maskY = std::min(y, powerOf2((int64_t)std::ceil(w.height / side))) - 1;
}

/// Threads for a world. Fastest is one robot each, or an even share if there are many.
static uint32_t threadsFor(uint32_t robots)
{
    uint32_t rounds = (robots + 511) / 512;
    uint32_t share = (robots + rounds - 1) / rounds;
    return (share + 31) / 32 * 32;  // the GPU runs threads in groups of 32
}

void GpuBackend::updateLayout()
{
    // A world is stepped in on-chip memory if it fits there. Tests can lower
    // the limit, to step small worlds the way large ones are stepped.
    uint32_t mostShared = gpuSimMaxShared();
    if (const char *limit = getenv("SIM2D_GPU_ONCHIP_LIMIT")) {
        mostShared = std::min(mostShared, (uint32_t)strtoul(limit, nullptr, 10));
    }

    std::vector<uint32_t> small, large;
    active_.clear();
    std::vector<uint32_t> bytes(worlds_.size());
    uint32_t heads = 0;
    for (size_t wi = 0; wi < worlds_.size(); wi++) {
        GpuWorld &w = worlds_[wi];
        if (!w.robots) continue;
        sizeGrid(w);
        uint32_t entries = (uint32_t)(w.maskX + 1) * (uint32_t)(w.maskY + 1);
        bytes[wi] = gpuSharedBytes(w.robots, entries);
        bool is_large = bytes[wi] > mostShared;
        if (is_large) {
            w.heads = heads;
            heads += entries;
        } else {
            small.push_back((uint32_t)wi);
        }
        for (uint32_t r = 0; r < w.robots; r++) {
            uint32_t slot = (uint32_t)(wi * maxRobots_ + r);
            active_.push_back(slot);
            if (is_large) large.push_back(slot);
        }
    }

    // Every world of a launch gets the same amount of on-chip memory, so
    // launch worlds of similar size together.
    std::stable_sort(small.begin(), small.end(), [&](uint32_t a, uint32_t b) {
        return bytes[a] < bytes[b];
    });
    std::vector<GpuBatch> batches;
    for (uint32_t i = 0; i < (uint32_t)small.size(); i++) {
        uint32_t need = bytes[small[i]], robots = worlds_[small[i]].robots;
        if (batches.empty() ||
            need > 2 * bytes[small[batches.back().first]]) {
            batches.push_back(GpuBatch { i, 0, 0, 0 });
        }
        GpuBatch &b = batches.back();
        b.count++;
        b.sharedBytes = std::max(b.sharedBytes, need);
        b.threads = std::max(b.threads, threadsFor(robots));
    }

    GpuLayout layout {};
    layout.worlds = worlds_.data();
    layout.active = active_.data();
    layout.numActive = (uint32_t)active_.size();
    layout.smallWorlds = small.data();
    layout.batches = batches.data();
    layout.numBatches = (uint32_t)batches.size();
    layout.large = large.data();
    layout.numLarge = (uint32_t)large.size();
    layout.numHeads = heads;
    gpuSimSetLayout(sim_, layout);
}

uint32_t GpuBackend::paramsId(const GpuParams &p)
{
    auto [it, is_new] = paramsIds_.try_emplace(
        { p.radius, p.vMax, p.aMax, p.omegaMax }, (uint32_t)params_.size());
    if (is_new) {
        params_.push_back(p);
        paramsChanged_ = true;
    }
    return it->second;
}

GpuBackend::GpuBackend(float dt, int32_t maxRobots,
                       const std::vector<WorldSpec> &specs)
    : maxRobots_(maxRobots)
{
    const char *why = nullptr;
    if (!gpuSimAvailable(&why)) {
        fprintf(stderr, "Cannot use the GPU: %s\n", why ? why : "unknown error");
        exit(1);
    }
    if (maxRobots >= 0xFFFF) {
        fprintf(stderr, "The GPU version allows at most 65534 robots per world\n");
        exit(1);
    }

    // Worlds with the same map share one copy of it on the GPU.
    std::map<std::string, uint32_t> known;
    std::vector<uint8_t> cells;
    std::vector<uint16_t> near;
    for (const WorldSpec &spec : specs) {
        const MapGrid &m = spec.map;
        size_t n = (size_t)m.width * m.height;
        std::string key((const char *)&m.width, sizeof(m.width));
        key.append((const char *)m.cells, n);
        auto [it, is_new] = known.emplace(std::move(key), (uint32_t)cells.size());
        if (is_new) {
            cells.insert(cells.end(), m.cells, m.cells + n);
            markWallsNearby(m, near);
        }
        GpuWorld w {};
        w.width = m.width;
        w.height = m.height;
        w.originX = m.originX;
        w.originY = m.originY;
        w.cells = it->second;
        worlds_.push_back(w);
    }

    size_t slots = specs.size() * (size_t)maxRobots;
    pathOf_.assign(slots, ~0u);
    spawns_.where.assign(slots, 0);
    controls_.where.assign(slots, 0);
    paths_.where.assign(slots, 0);

    GpuSimDesc desc {};
    desc.dt = dt;
    desc.numWorlds = (uint32_t)specs.size();
    desc.maxRobots = (uint32_t)maxRobots;
    desc.cells = cells.data();
    desc.near = near.data();
    desc.numCells = (uint32_t)cells.size();
    sim_ = gpuSimCreate(desc);

    for (size_t wi = 0; wi < specs.size(); wi++) {
        for (size_t r = 0; r < specs[wi].spawns.size(); r++) {
            const Sim::RobotSpawn &s = specs[wi].spawns[r];
            spawn(wi * maxRobots + r,
                  SpawnCmd { 0, s.x, s.y, s.theta, s.radius, s.vMax, s.aMax,
                             s.omegaMax }, s.active != 0);
        }
    }
}

GpuBackend::~GpuBackend() { gpuSimDestroy(sim_); }

void GpuBackend::spawn(size_t slot, const SpawnCmd &cmd, bool active)
{
    uint32_t id = paramsId(GpuParams { cmd.radius, cmd.vMax, cmd.aMax, cmd.omegaMax });
    spawns_.at(slot) = GpuSpawn { (uint32_t)slot, id, active, cmd.x, cmd.y, cmd.theta };
    GpuWorld &w = worlds_[slot / maxRobots_];
    w.robots = std::max(w.robots, (uint32_t)(slot % maxRobots_) + 1);
    w.maxRadius = std::max(w.maxRadius, cmd.radius);
    layoutChanged_ = true;
}

void GpuBackend::setControl(size_t slot, const ControlCmd &cmd)
{
    controls_.at(slot) = cmd;
}

void GpuBackend::setWaypoints(size_t slot, const std::vector<Vec2> &pts)
{
    if (pathOf_[slot] == ~0u) pathOf_[slot] = numPaths_++;
    GpuPathCmd &c = paths_.at(slot);
    c.slot = (uint32_t)slot;
    c.path = pathOf_[slot];
    c.first = (uint32_t)points_.size();
    c.count = (uint32_t)pts.size();
    points_.insert(points_.end(), pts.begin(), pts.end());
}

void GpuBackend::flushCommands()
{
    if (paramsChanged_) {
        gpuSimSetParams(sim_, params_.data(), (uint32_t)params_.size());
        paramsChanged_ = false;
    }
    if (layoutChanged_) {
        updateLayout();
        layoutChanged_ = false;
    }

    // Send commands in parts, so that the buffer they pass through stays small.
    constexpr size_t part = 1 << 16;
    for (size_t i = 0; i < spawns_.cmds.size(); i += part) {
        gpuSimSpawn(sim_, &spawns_.cmds[i],
                    (uint32_t)std::min(part, spawns_.cmds.size() - i));
    }
    for (size_t i = 0; i < controls_.cmds.size(); i += part) {
        gpuSimControl(sim_, &controls_.slots[i], &controls_.cmds[i],
                      (uint32_t)std::min(part, controls_.cmds.size() - i));
    }
    std::vector<GpuPathCmd> cmds;
    std::vector<Vec2> pts;
    for (size_t i = 0; i < paths_.cmds.size(); i++) {
        GpuPathCmd c = paths_.cmds[i];
        const Vec2 *from = points_.data() + c.first;
        c.first = (uint32_t)pts.size();
        cmds.push_back(c);
        pts.insert(pts.end(), from, from + c.count);
        if (pts.size() >= 4 * part || cmds.size() >= part ||
            i + 1 == paths_.cmds.size()) {
            gpuSimPaths(sim_, cmds.data(), (uint32_t)cmds.size(), pts.data(),
                        (uint32_t)pts.size(), numPaths_);
            cmds.clear();
            pts.clear();
        }
    }
    spawns_.clear();
    controls_.clear();
    paths_.clear();
    points_.clear();
}

void GpuBackend::setVelocities(const Vec2 *perSlot)
{
    velocities_ = gpuSimHostVelocities(sim_);
    std::copy_n(perSlot, pathOf_.size(), velocities_);
    // These replace the setpoints of commands that are already waiting.
    for (size_t i = 0; i < controls_.cmds.size(); i++) {
        ControlCmd &c = controls_.cmds[i];
        if (c.mode != kModeVelocity) continue;
        c.linear = perSlot[controls_.slots[i]].x;
        c.angular = perSlot[controls_.slots[i]].y;
    }
}

void GpuBackend::step(uint32_t n)
{
    if (!n) return;
    if (velocities_) {
        // The GPU applies these last. So a command for a single robot that
        // came later has to go in here too, or it would be lost.
        for (size_t i = 0; i < controls_.cmds.size(); i++) {
            const ControlCmd &c = controls_.cmds[i];
            if (c.mode == kModeVelocity) {
                velocities_[controls_.slots[i]] = Vec2 { c.linear, c.angular };
            }
        }
    }
    flushCommands();
    if (velocities_) {
        gpuSimSendVelocities(sim_, active_.data(), (uint32_t)active_.size());
        velocities_ = nullptr;
    }
    // If the host read the states after the last step, it will most likely
    // read them again. Sending them along is faster than being asked later.
    if (readEveryStep_) {
        gpuSimStepHostStates(sim_, n);
        hostStates_ = HostStates::OnTheWay;
    } else {
        gpuSimStep(sim_, n);
        hostStates_ = HostStates::Old;
    }
    readEveryStep_ = false;
}

void GpuBackend::stepOnGpu(uint32_t n)
{
    if (!n) return;
    flushCommands();
    velocities_ = nullptr;  // the ones on the GPU are newer
    gpuSimUseDeviceVelocities(sim_);
    gpuSimStep(sim_, n);
    hostStates_ = HostStates::Old;
}

void GpuBackend::sync() { gpuSimSync(sim_); }

const RobotState *GpuBackend::states()
{
    if (hostStates_ == HostStates::Old) gpuSimFetch(sim_);
    if (hostStates_ != HostStates::Ready) gpuSimSync(sim_);
    hostStates_ = HostStates::Ready;
    readEveryStep_ = true;
    return gpuSimStates(sim_);
}

}
