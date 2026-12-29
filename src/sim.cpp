/**
 * @file sim.cpp
 * @brief The simulation step on the CPU.
 *
 * Madrona steps each world on one thread, so one system (stepWorldSystem)
 * steps a whole world, with no locks. For each robot, in slot order, it runs:
 * applySpawn -> applyControl -> applyCommand -> drive -> writeState ->
 * findContacts. Robots in contact are then sent back (resolveContacts).
 *
 * @see docs/architecture.md, section "One simulation step"
 */
#include "sim.hpp"
#include "profile.hpp"
#include "geometry.hpp"

#include <madrona/components.hpp>
#include <math.h>  // plain fminf() etc.: the GPU compiler has no std::fmin
#include <cmath>
#include <cstring>

namespace sim2d {

using namespace madrona;

// ---------- helpers ----------

/// Wrap an angle to (-pi, pi].
static float wrapAngle(float a)
{
    const float pi = 3.14159265358979f;
    while (a > pi) a -= 2.f * pi;
    while (a < -pi) a += 2.f * pi;
    return a;
}

/// True if both floats have the same bits (unlike ==, this tells 0 from -0).
static inline bool sameBits(float a, float b)
{
    uint32_t x, y;
    memcpy(&x, &a, sizeof(x));
    memcpy(&y, &b, sizeof(y));
    return x == y;
}

/// Set `t.cos` and `t.sin` for this heading, unless they are already there.
static inline void updateHeading(Sim::Trig &t, float theta)
{
    if (sameBits(theta, t.theta)) return;
    t.theta = theta;
    t.cos = std::cos(theta);
    t.sin = std::sin(theta);
}

/// atan2(dy, dx), taken from `t` if the last call had the same input.
static inline float headingTo(Sim::Trig &t, float dx, float dy)
{
    if (!sameBits(dx, t.dx) || !sameBits(dy, t.dy)) {
        t.dx = dx;
        t.dy = dy;
        t.angle = std::atan2(dy, dx);
    }
    return t.angle;
}

/**
 * @brief First robot in each cell of the world being stepped (slot + 1; 0 = none).
 *
 * One grid per thread, shared by all the worlds that thread steps, so it
 * stays in the CPU cache. It is all zeros between worlds: resolveContacts()
 * clears only the cells that were used.
 */
static thread_local int32_t cellHead[limits::maxMapDim * limits::maxMapDim];

/**
 * @brief Cell column (or row) of a distance from the map's corner, limited to 0..n-1.
 *
 * Never decreases when `d` grows, also outside the map, so a range of
 * distances always maps to a range of cells.
 */
static inline int32_t gridCell(float d, int32_t n)
{
    if (!(d > 0.f)) return 0;
    return d < (float)n ? (int32_t)d : n - 1;
}

// ---------- parts of the step, one robot at a time ----------

/**
 * @brief Put a robot into its slot when the host writes a new SpawnCmd.
 *
 * When `cmd.seq` changes, it sets the
 * pose and limits, marks the slot active, sets waypoint mode with zero speed,
 * and clears the path and all flags.
 */
static inline void applySpawn(const SpawnCmd &cmd,
                              RobotPose &pose,
                              RobotParams &params,
                              RobotMotion &motion,
                              Path &path)
{
    if (cmd.seq == motion.spawnSeq) return;

    motion.spawnSeq = cmd.seq;
    pose = RobotPose { cmd.x, cmd.y, cmd.theta };
    params = RobotParams { cmd.radius, cmd.vMax, cmd.aMax, cmd.omegaMax };
    motion.v = 0.f;
    motion.prevX = cmd.x;
    motion.prevY = cmd.y;
    motion.active = 1;
    motion.stopped = 0;
    motion.collided = 0;
    motion.hitRobot = 0;
    motion.mode = kModeWaypoint;
    motion.cmdLin = 0.f;
    motion.cmdAng = 0.f;
    path.count = 0;
    path.next = 0;
}

/**
 * @brief Apply a new control mode or velocity setpoint from the host.
 *
 * Only for active slots, and only when `cmd.seq` changes. Switching mode
 * drops the waypoint path and sets the speed to 0. Any new command clears
 * the stopped / collided / hitRobot flags and stores the setpoint.
 */
static inline void applyControl(const ControlCmd &cmd,
                                Path &path,
                                RobotMotion &motion)
{
    if (cmd.seq == motion.ctrlSeq) return;

    motion.ctrlSeq = cmd.seq;
    if (cmd.mode != motion.mode) {
        motion.mode = cmd.mode;
        motion.v = 0.f;
        path.count = 0;
        path.next = 0;
    }
    motion.cmdLin = cmd.linear;
    motion.cmdAng = cmd.angular;
    motion.stopped = 0;
    motion.collided = 0;
    motion.hitRobot = 0;
}

/**
 * @brief Copy a new waypoint list into the robot's Path when `cmd.seq` changes.
 *
 * Only for active slots. Restarts at the first waypoint and clears the
 * stopped / collided / hitRobot flags. Manager only writes this command
 * while the robot is in waypoint mode.
 */
static inline void applyCommand(const WaypointCmd &cmd,
                                Path &path,
                                RobotMotion &motion)
{
    if (cmd.seq == motion.cmdSeq) return;

    motion.cmdSeq = cmd.seq;
    motion.stopped = 0;
    motion.collided = 0;
    motion.hitRobot = 0;

    path.count = cmd.count;
    path.next = 0;
    for (CountT i = 0; i < cmd.count; i++) {
        path.pts[i] = cmd.pts[i];
    }
}

/**
 * @brief Move one active robot by one step.
 *
 * Saves the pose first (prevX/prevY) so a robot collision can undo the move.
 *
 * - **Velocity mode:** the speed ramps toward `clamp(cmdLin, ±vMax)` by at
 *   most `aMax*dt`, and the heading turns by `clamp(cmdAng, ±omegaMax)*dt`.
 * - **Waypoint mode:** the robot turns toward the current waypoint (at most
 *   `omegaMax*dt`). It drives with bs2d::trapezoidSpeed() only while the
 *   heading error is at most 0.5 rad. Within 0.05 m of the waypoint, it
 *   moves on to the next one and its speed is set to 0. At a waypoint that
 *   is a turn (isTurn()) it turns on the spot until it has that heading.
 *
 * In both modes, if the new position would make the circle touch a wall
 * (circleHitsWall()), the robot does not move and `stopped` is set. A
 * stopped robot stays still until a new command arrives.
 */
static inline void drive(const MapGrid &map,
                         float dt,
                         RobotPose &pose,
                         const RobotParams &params,
                         RobotMotion &motion,
                         Path &path,
                         Sim::Trig &trig)
{
    motion.prevX = pose.x;
    motion.prevY = pose.y;

    if (motion.mode == kModeVelocity) {
        if (motion.stopped) {
            motion.v = 0.f;
            return;
        }
        // Ramp the speed toward the setpoint, then move.
        float target = fminf(fmaxf(motion.cmdLin, -params.vMax), params.vMax);
        float dv = params.aMax * dt;
        motion.v += fminf(fmaxf(target - motion.v, -dv), dv);
        float w = fminf(fmaxf(motion.cmdAng, -params.omegaMax), params.omegaMax);
        pose.theta = wrapAngle(pose.theta + w * dt);

        updateHeading(trig, pose.theta);
        float vx = pose.x + trig.cos * motion.v * dt;
        float vy = pose.y + trig.sin * motion.v * dt;
        if (circleHitsWall(map, vx, vy, params.radius)) {
            motion.stopped = 1;
            motion.v = 0.f;
            return;
        }
        pose.x = vx;
        pose.y = vy;
        return;
    }

    if (motion.stopped || path.next >= path.count) {
        motion.v = 0.f;
        return;
    }

    Vec2 goal = path.pts[path.next];
    if (isTurn(goal.x)) {
        float left = wrapAngle(goal.y - pose.theta);
        float most = params.omegaMax * dt;
        pose.theta = wrapAngle(pose.theta + fminf(fmaxf(left, -most), most));
        motion.v = 0.f;
        if (fabsf(left) <= most) path.next++;
        return;
    }
    float dx = goal.x - pose.x;
    float dy = goal.y - pose.y;
    float dist = std::sqrt(dx * dx + dy * dy);

    if (dist < 0.05f) {
        path.next++;
        motion.v = 0.f;
        return;
    }

    // Turn toward the goal, limited by the turn-rate cap.
    float desired = headingTo(trig, dx, dy);
    float err = wrapAngle(desired - pose.theta);
    float maxTurn = params.omegaMax * dt;
    float turn = fminf(fmaxf(err, -maxTurn), maxTurn);
    pose.theta = wrapAngle(pose.theta + turn);

    // Drive along the trapezoid, but only once roughly facing the goal.
    float speed = bs2d::trapezoidSpeed(dist, motion.v, params.vMax,
                                       params.aMax, dt);
    if (fabsf(err) > 0.5f) speed = 0.f;
    motion.v = speed;

    // A robot turning on the spot needs no sine and cosine.
    float nx = pose.x, ny = pose.y;
    if (speed != 0.f) {
        updateHeading(trig, pose.theta);
        nx = pose.x + trig.cos * speed * dt;
        ny = pose.y + trig.sin * speed * dt;
    }

    if (circleHitsWall(map, nx, ny, params.radius)) {
        motion.stopped = 1;
        motion.v = 0.f;
        return;
    }

    pose.x = nx;
    pose.y = ny;
}

/// Copy one slot's state into the exported RobotState.
static inline void writeState(const RobotPose &pose,
                              const RobotMotion &motion,
                              const Path &path,
                              RobotState &state)
{
    state.x = pose.x;
    state.y = pose.y;
    state.theta = pose.theta;
    state.v = motion.v;
    state.next = (uint16_t)path.next;
    state.count = (uint16_t)path.count;
    state.stopped = (uint8_t)motion.stopped;
    state.collided = (uint8_t)motion.collided;
    state.hitRobot = (uint8_t)motion.hitRobot;
    state.active = (uint8_t)motion.active;
    state.mode = (uint8_t)motion.mode;
    state.pad[0] = state.pad[1] = state.pad[2] = 0;
}

/**
 * @brief Flag robot `i` and every earlier robot whose circle overlaps its circle.
 *
 * Every robot has already moved when it is put into the grid, so each pair is
 * tested once, by the later robot, at the positions both have after this
 * step's move. Two circles can only overlap within `radius + maxRadius`, so
 * only the cells that close are searched. The small margin covers rounding.
 */
static inline void findContacts(const MapGrid &map, float maxRadius,
                                const RobotPose &pose, float radius,
                                Sim::GridRobot *robots, int32_t i)
{
    float gx = pose.x - map.originX;
    float gy = pose.y - map.originY;
    float reach = (radius + maxRadius) * 1.0001f + 1e-3f;
    int32_t x0 = gridCell(gx - reach, map.width);
    int32_t x1 = gridCell(gx + reach, map.width);
    int32_t y0 = gridCell(gy - reach, map.height);
    int32_t y1 = gridCell(gy + reach, map.height);

    int32_t hit = 0;
    for (int32_t cy = y0; cy <= y1; cy++) {
        const int32_t *row = cellHead + cy * map.width;
        for (int32_t cx = x0; cx <= x1; cx++) {
            for (int32_t j = row[cx]; j != 0; j = robots[j - 1].next) {
                Sim::GridRobot &o = robots[j - 1];
                float dx = pose.x - o.x;
                float dy = pose.y - o.y;
                float rr = radius + o.radius;
                if (dx * dx + dy * dy < rr * rr) {
                    hit = 1;
                    o.hit = 1;
                }
            }
        }
    }

    int32_t cell = gridCell(gy, map.height) * map.width +
                   gridCell(gx, map.width);
    robots[i] = Sim::GridRobot {
        pose.x, pose.y, radius, cellHead[cell], cell, hit };
    cellHead[cell] = i + 1;
}

/**
 * @brief Undo this step's move for every robot in contact, stop it, and empty the grid.
 *
 * findContacts() flags both robots of a pair, so both go back to prevX/prevY
 * (the heading is kept) and get `stopped = hitRobot = 1`, `v = 0`.
 */
static inline void resolveContacts(const Sim::Columns &c,
                                   const Sim::GridRobot *robots, int32_t n)
{
    for (int32_t i = 0; i < n; i++) {
        if (robots[i].cell < 0) continue;  // inactive
        cellHead[robots[i].cell] = 0;
        if (!robots[i].hit) continue;

        RobotMotion &motion = c.motion[i];
        c.pose[i].x = motion.prevX;
        c.pose[i].y = motion.prevY;
        motion.collided = 1;
        motion.stopped = 1;
        motion.hitRobot = 1;
        motion.v = 0.f;
        writeState(c.pose[i], motion, c.path[i], c.state[i]);
    }
}

// ---------- the system ----------

/**
 * @brief Step one world once.
 *
 * `newCommands` is false if the host cannot have sent any command since the
 * last step; the command arrays are then not read at all.
 *
 * Slots from Sim::numUsed up have never held a robot. Manager fills slots in
 * order, so they are skipped, and their RobotState stays all zeros.
 */
static void stepWorld(Sim &sim, const MapGrid &map, bool newCommands)
{
    const Sim::Columns &c = sim.columns;
    Sim::GridRobot *robots = sim.gridRobots.data();

    while (newCommands && sim.numUsed < sim.maxRobots &&
           c.spawn[sim.numUsed].seq != c.motion[sim.numUsed].spawnSeq) {
        sim.numUsed++;
    }

    const int32_t n = sim.numUsed;
    for (int32_t i = 0; i < n; i++) {
        RobotPose &pose = c.pose[i];
        RobotParams &params = c.params[i];
        RobotMotion &motion = c.motion[i];
        Path &path = c.path[i];

        if (newCommands) applySpawn(c.spawn[i], pose, params, motion, path);
        motion.collided = 0;
        if (!motion.active) {
            robots[i].cell = -1;
            writeState(pose, motion, path, c.state[i]);
            continue;
        }
        if (newCommands) {
            applyControl(c.control[i], path, motion);
            applyCommand(c.waypoint[i], path, motion);
        }
        drive(map, sim.dt, pose, params, motion, path, sim.trig[i]);
        writeState(pose, motion, path, c.state[i]);

        sim.maxRadius = fmaxf(sim.maxRadius, params.radius);
        findContacts(map, sim.maxRadius, pose, params.radius, robots, i);
    }
    resolveContacts(c, robots, n);
}

/// Madrona system: one step. Runs once per world, because there is one MapGrid per world.
inline void stepWorldSystem(Engine &ctx, MapGrid &map)
{
    stepWorld(ctx.data(), map, true);
}

void Sim::step(Engine &ctx, uint32_t n)
{
    Sim &sim = ctx.data();
    const MapGrid &map = ctx.singleton<MapGrid>();
    bool newCommands = true;
    if (sim.commandCount) {
        newCommands = *sim.commandCount != sim.commandsSeen;
        sim.commandsSeen = *sim.commandCount;
    }
    for (uint32_t i = 0; i < n; i++) stepWorld(sim, map, newCommands && i == 0);
}

// ---------- registration and task graph ----------

/// Registers the components and the singleton. Exports the command and state columns, unless the host has its own arrays.
void Sim::registerTypes(ECSRegistry &registry, const Config &cfg)
{
    base::registerTypes(registry);

    registry.registerComponent<RobotPose>();
    registry.registerComponent<RobotParams>();
    registry.registerComponent<RobotMotion>();
    registry.registerComponent<Path>();
    registry.registerComponent<WaypointCmd>();
    registry.registerComponent<RobotState>();
    registry.registerComponent<SpawnCmd>();
    registry.registerComponent<ControlCmd>();

    registry.registerSingleton<MapGrid>();

    registry.registerArchetype<Robot>();

    if (cfg.host.state) return;
    registry.exportColumn<Robot, WaypointCmd>(
        (uint32_t)ExportID::WaypointCmd);
    registry.exportColumn<Robot, RobotState>(
        (uint32_t)ExportID::RobotState);
    registry.exportColumn<Robot, SpawnCmd>(
        (uint32_t)ExportID::SpawnCmd);
    registry.exportColumn<Robot, ControlCmd>(
        (uint32_t)ExportID::ControlCmd);
}

/// Builds the Step graph: one system that steps the whole world.
void Sim::setupTasks(TaskGraphManager &taskgraph_mgr, const Config &)
{
    TaskGraphBuilder &builder = taskgraph_mgr.init(TaskGraphID::Step);
    builder.addToGraph<ParallelForNode<Engine, stepWorldSystem, MapGrid>>({});
}

// ---------- construction ----------

Sim::Sim(Engine &ctx, const Config &cfg, const WorldInit &init)
    : WorldBase(ctx),
      dt(cfg.dt),
      maxRobots(cfg.maxRobots),
      numUsed(init.numSpawns),
      gridRobots(cfg.maxRobots),
      trig(cfg.maxRobots)
{

    ctx.singleton<MapGrid>() = init.map;

    // Create a fixed number of slots per world so exported buffers have a
    // stable shape. Slots without a spawn start inactive and are filled at
    // run time through SpawnCmd.
    Entity first = Entity::none();
    for (CountT i = 0; i < (CountT)cfg.maxRobots; i++) {
        Entity e = ctx.makeEntity<Robot>();
        if (i == 0) first = e;

        trig[i] = Trig {};

        RobotSpawn s {};
        if (i < (CountT)init.numSpawns) s = init.spawns[i];

        ctx.get<RobotPose>(e) = RobotPose { s.x, s.y, s.theta };
        ctx.get<RobotParams>(e) = RobotParams {
            s.radius, s.vMax, s.aMax, s.omegaMax };

        RobotMotion motion {};
        motion.v = 0.f;
        motion.prevX = s.x;
        motion.prevY = s.y;
        motion.active = s.active;
        ctx.get<RobotMotion>(e) = motion;

        ctx.get<Path>(e) = Path {};
        if (cfg.host.state) continue;  // the four columns below are not used
        ctx.get<WaypointCmd>(e) = WaypointCmd {};
        ctx.get<RobotState>(e) = RobotState {};
        ctx.get<SpawnCmd>(e) = SpawnCmd {};
        ctx.get<ControlCmd>(e) = ControlCmd {};
    }

    // Rows are stored in slot order. None are added or removed after this,
    // so the columns never move.
    if (cfg.maxRobots > 0) {
        columns = Columns {
            &ctx.get<RobotPose>(first), &ctx.get<RobotParams>(first),
            &ctx.get<RobotMotion>(first), &ctx.get<Path>(first),
            &ctx.get<RobotState>(first), &ctx.get<WaypointCmd>(first),
            &ctx.get<SpawnCmd>(first), &ctx.get<ControlCmd>(first) };
    }
    if (cfg.host.state) {
        size_t slot = (size_t)ctx.worldID().idx * cfg.maxRobots;
        columns.state = cfg.host.state + slot;
        columns.waypoint = cfg.host.waypoint + slot;
        columns.spawn = cfg.host.spawn + slot;
        columns.control = cfg.host.control + slot;
        if (cfg.host.commandCount) {
            commandCount = cfg.host.commandCount + ctx.worldID().idx;
        }
    }
}

}
