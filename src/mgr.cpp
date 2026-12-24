/**
 * @file mgr.cpp
 * @brief Implementation of sim2d::Manager.
 */
#include "mgr.hpp"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <thread>

#include "geometry.hpp"
#ifdef SIM2D_GPU
#include "gpu_backend.hpp"
#endif

using namespace madrona;

namespace sim2d {

#ifndef SIM2D_GPU
/// Stand-in so that Manager's members are complete types in CPU-only builds.
class GpuBackend {
public:
    void spawn(size_t, const SpawnCmd &) {}
    void setControl(size_t, const ControlCmd &) {}
    void setWaypoints(size_t, const std::vector<Vec2> &) {}
    void setVelocities(const Vec2 *) {}
    void step(uint32_t) {}
    void stepOnGpu(uint32_t) {}
    GpuArrays arrays() { return {}; }
    void sync() {}
    const RobotState *states() { return nullptr; }
};
#endif

bool Manager::gpuSupported()
{
#ifdef SIM2D_GPU
    return true;
#else
    return false;
#endif
}

int32_t Manager::defaultCapacity(int32_t initial)
{
    return std::max(initial * 2, initial + 64);
}

Manager::Manager(const Config &cfg, const std::vector<WorldSpec> &worlds)
    : numWorlds_((uint32_t)worlds.size()),
      maxRobots_(cfg.maxRobots),
      specs_(worlds),
      count_(worlds.size(), 0)
{
    int32_t initial = 0, most_cells = 0;
    movable_.assign(worlds.size(), 0);
    for (size_t i = 0; i < specs_.size(); i++) {
        initial = std::max(initial, (int32_t)specs_[i].spawns.size());
        movable_[i] = countMovableCells(specs_[i]);
        most_cells = std::max(most_cells, movable_[i]);
    }
    // Default: room for every movable cell, so adding never hits a limit.
    if (maxRobots_ <= 0) maxRobots_ = most_cells;
    // No world has room for more robots than it has movable cells.
    if (maxRobots_ > most_cells) maxRobots_ = most_cells;
    if (maxRobots_ < initial) maxRobots_ = initial;

    size_t slots = (size_t)numWorlds_ * maxRobots_;
    cmdSeq_.assign(slots, 0);
    spawnSeq_.assign(slots, 0);
    ctrlSeq_.assign(slots, 0);
    mode_.assign(slots, kModeWaypoint);
    slotPose_.assign(slots, Occupant { 0.f, 0.f, 0.f });
    slotStep_.assign(slots, 0);

    for (uint32_t i = 0; i < numWorlds_; i++) {
        const WorldSpec &w = specs_[i];
        count_[i] = (int32_t)w.spawns.size();
        for (size_t r = 0; r < w.spawns.size(); r++) {
            const Sim::RobotSpawn &s = w.spawns[r];
            slotPose_[(size_t)i * maxRobots_ + r] = Occupant { s.x, s.y, s.radius };
        }
    }

    if (cfg.gpu) {
#ifdef SIM2D_GPU
        gpu_.reset(new GpuBackend(cfg.dt, maxRobots_, specs_));
        return;
#else
        fprintf(stderr, "This build has no GPU support (see docs/gpu.md)\n");
        exit(1);
#endif
    }

    HeapArray<Sim::WorldInit> inits(numWorlds_);
    for (uint32_t i = 0; i < numWorlds_; i++) {
        inits[i].map = specs_[i].map;
        inits[i].spawns = specs_[i].spawns.data();
        inits[i].numSpawns = (int32_t)specs_[i].spawns.size();
    }
    // The sim reads and writes these arrays directly (no copy per step).
    waypointCmds_.resize(slots);
    spawnCmds_.resize(slots);
    controlCmds_.resize(slots);
    states_.resize(slots);
    commandCount_.assign(numWorlds_, 0);
    cmdBuf_ = waypointCmds_.data();
    spawnBuf_ = spawnCmds_.data();
    ctrlBuf_ = controlCmds_.data();
    stateBuf_ = states_.data();
    Sim::Config sim_cfg { cfg.dt, maxRobots_,
        { cmdBuf_, spawnBuf_, ctrlBuf_, states_.data(),
          commandCount_.data() } };

    // Madrona builds the worlds; the pool steps them (see step_pool.hpp).
    exec_.reset(new TaskGraphT(
        ThreadPoolExecutor::Config {
            .numWorlds = numWorlds_,
            .numExportedBuffers = (uint32_t)ExportID::NumExports,
            .numWorkers = 1,
        },
        sim_cfg,
        inits.data(),
        (uint32_t)TaskGraphID::Step + 1));

    uint32_t cores = std::max(1u, std::thread::hardware_concurrency());
    pool_.reset(new StepPool((int32_t)std::min(cores, numWorlds_)));
}

Manager::~Manager() = default;

void Manager::step(uint32_t n)
{
    if (gpu_) {
        gpu_->step(n);
    } else {
        struct Job { TaskGraphT *exec; uint32_t steps; } job { exec_.get(), n };
        pool_->run((int32_t)numWorlds_, [](void *data, int32_t world) {
            Job &j = *(Job *)data;
            Sim::step(j.exec->getWorldContext(world), j.steps);
        }, &job);
    }
    steps_ += n;
}

GpuArrays Manager::gpuArrays()
{
    return gpu_ ? gpu_->arrays() : GpuArrays {};
}

void Manager::stepOnGpu(uint32_t n)
{
    if (!gpu_) {
        fprintf(stderr, "stepOnGpu() needs Config::gpu\n");
        exit(1);
    }
    gpu_->stepOnGpu(n);
    steps_ += n;
}

void Manager::sync()
{
    if (gpu_) gpu_->sync();
}

bool Manager::setWaypoints(uint32_t world, uint32_t robot,
                           const std::vector<Vec2> &pts, std::string &err)
{
    if (world >= numWorlds_ || robot >= (uint32_t)count_[world]) {
        err = "no such robot";
        return false;
    }
    if (pts.size() > (size_t)limits::maxWaypoints) {
        err = "path has " + std::to_string(pts.size()) + " waypoints; limit is " +
              std::to_string((int)limits::maxWaypoints);
        return false;
    }

    size_t slot = (size_t)world * maxRobots_ + robot;
    if (mode_[slot] != kModeWaypoint) {
        err = "robot is in velocity mode; switch it to waypoint mode first";
        return false;
    }
    int32_t seq = ++cmdSeq_[slot];
    if (gpu_) {
        gpu_->setWaypoints(slot, pts);
        return true;
    }

    WaypointCmd &cmd = cmdBuf_[slot];
    cmd.count = (int32_t)pts.size();
    for (size_t i = 0; i < pts.size(); i++) {
        cmd.pts[i] = pts[i];
    }
    cmd.seq = seq;
    commandCount_[world]++;
    return true;
}

bool Manager::setWaypoints(uint32_t world, uint32_t robot,
                           const std::vector<Vec2> &pts)
{
    std::string err;
    return setWaypoints(world, robot, pts, err);
}

bool Manager::setVelocity(uint32_t world, uint32_t robot, float linear,
                          float angular, std::string &err)
{
    if (world >= numWorlds_ || robot >= (uint32_t)count_[world]) {
        err = "no such robot";
        return false;
    }
    size_t slot = (size_t)world * maxRobots_ + robot;
    if (mode_[slot] != kModeVelocity) {
        err = "robot is in waypoint mode; switch it to velocity mode first";
        return false;
    }
    sendControl(slot, ControlCmd { 0, kModeVelocity, linear, angular });
    return true;
}

void Manager::sendControl(size_t slot, ControlCmd cmd)
{
    cmd.seq = ++ctrlSeq_[slot];
    if (gpu_) {
        gpu_->setControl(slot, cmd);
    } else {
        ctrlBuf_[slot] = cmd;
        commandCount_[slot / maxRobots_]++;
    }
}

void Manager::setVelocities(const std::vector<Vec2> &linAng)
{
    if (linAng.size() != (size_t)numWorlds_ * maxRobots_) {
        fprintf(stderr, "setVelocities: expected one entry per robot slot\n");
        exit(1);
    }
    if (gpu_) {
        gpu_->setVelocities(linAng.data());
        return;
    }
    for (uint32_t w = 0; w < numWorlds_; w++) {
        for (int32_t r = 0; r < count_[w]; r++) {
            size_t slot = (size_t)w * maxRobots_ + r;
            if (mode_[slot] != kModeVelocity) continue;
            sendControl(slot, ControlCmd { 0, kModeVelocity, linAng[slot].x,
                                           linAng[slot].y });
        }
    }
}

int32_t Manager::controlMode(uint32_t world, uint32_t robot) const
{
    if (world >= numWorlds_ || robot >= (uint32_t)count_[world]) return -1;
    return mode_[(size_t)world * maxRobots_ + robot];
}

bool Manager::setControlMode(uint32_t world, uint32_t robot, int32_t mode,
                             std::string &err)
{
    if (world >= numWorlds_ || robot >= (uint32_t)count_[world]) {
        err = "no such robot";
        return false;
    }
    if (mode != kModeWaypoint && mode != kModeVelocity) {
        err = "unknown control mode";
        return false;
    }
    size_t slot = (size_t)world * maxRobots_ + robot;
    if (mode_[slot] == mode) return true;  // already there

    mode_[slot] = mode;
    sendControl(slot, ControlCmd { 0, mode, 0.f, 0.f });
    return true;
}

Occupant Manager::currentPose(uint32_t world, uint32_t r) const
{
    size_t slot = (size_t)world * maxRobots_ + r;
    // Robots that have stepped since they were added are read from the sim.
    if (steps_ > slotStep_[slot]) {
        const RobotState &s = robotStates()[slot];
        return Occupant { s.x, s.y, slotPose_[slot].r };
    }
    return slotPose_[slot];
}

void Manager::occupants(uint32_t world, std::vector<Occupant> &out) const
{
    out.clear();
    for (int32_t r = 0; r < count_[world]; r++) {
        out.push_back(currentPose(world, (uint32_t)r));
    }
}

int32_t Manager::addRobot(uint32_t world, const Sim::RobotSpawn &s,
                          std::string &err)
{
    if (world >= numWorlds_) {
        err = "no such world";
        return -1;
    }
    if (count_[world] >= movable_[world]) {
        err = "no free cell: this layout has " + std::to_string(movable_[world]) +
              " movable cells and every one holds a robot";
        return -1;
    }
    if (count_[world] >= maxRobots_) {
        err = "world is full (" + std::to_string(maxRobots_) +
              " robots); relaunch with a larger --max-robots";
        return -1;
    }
    if (!(s.radius > 0.f) || !(s.vMax > 0.f) || !(s.aMax > 0.f) ||
        !(s.omegaMax > 0.f)) {
        err = "radius, vmax, amax and omegamax must be > 0";
        return -1;
    }
    if (circleHitsWall(specs_[world].map, s.x, s.y, s.radius)) {
        err = "position is inside a wall or outside the map";
        return -1;
    }
    for (int32_t r = 0; r < count_[world]; r++) {
        Occupant o = currentPose(world, (uint32_t)r);
        float dx = s.x - o.x, dy = s.y - o.y;
        float rr = s.radius + o.r;
        if (dx * dx + dy * dy < rr * rr) {
            err = "position overlaps robot " + std::to_string(r);
            return -1;
        }
    }

    int32_t id = count_[world]++;
    size_t slot = (size_t)world * maxRobots_ + id;
    slotPose_[slot] = Occupant { s.x, s.y, s.radius };
    slotStep_[slot] = steps_;
    mode_[slot] = kModeWaypoint;

    SpawnCmd cmd { ++spawnSeq_[slot], s.x, s.y, s.theta, s.radius,
                   s.vMax, s.aMax, s.omegaMax };
    if (gpu_) {
        gpu_->spawn(slot, cmd);
    } else {
        spawnBuf_[slot] = cmd;
        commandCount_[world]++;
    }
    return id;
}

std::vector<Sim::RobotSpawn> Manager::autoPlace(uint32_t world, int count,
                                                const RobotDefaults &def) const
{
    if (world >= numWorlds_) return {};
    int room = std::min(maxRobots_, movable_[world]) - count_[world];
    if (count > room) count = room;
    if (count <= 0) return {};
    std::vector<Occupant> occ;
    occupants(world, occ);
    return placeRobots(specs_[world], occ, count, def);
}

const RobotState *Manager::robotStates() const
{
    return gpu_ ? gpu_->states() : stateBuf_;
}

RobotState Manager::robotState(uint32_t world, uint32_t robot) const
{
    return robotStates()[(size_t)world * maxRobots_ + robot];
}

float Manager::robotRadius(uint32_t world, uint32_t robot) const
{
    return slotPose_[(size_t)world * maxRobots_ + robot].r;
}

}
