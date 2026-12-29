/**
 * @file backend_test.cpp
 * @brief `sim2d_backend_test`: checks a simulator backend against a small, plain reference.
 *
 * Usage: sim2d_backend_test [--gpu] [--worlds N] [--steps N] [--seed N]
 *                           [--tolerant] [--only NAME]
 *
 * - `--gpu`       test the GPU backend
 * - `--worlds N`  number of worlds in the `many_worlds` scenario (default 256)
 * - `--steps N`   steps per scenario (default 300)
 * - `--seed N`    seed for all random choices (default 1)
 * - `--tolerant`  use the GPU comparison rules on the CPU backend too
 * - `--only NAME` run only the scenarios whose name contains NAME
 *
 * The reference below follows the step rules written in sim.cpp, one robot
 * after the other, with a robot-robot check over all pairs. It shares only
 * circleHitsWall() and trapezoidSpeed() with the sim, and drives the sim only
 * through Manager's public functions.
 *
 * **How states are compared.** RobotState, together with the commands the
 * host sent, is the whole state of a robot. So the reference does not run on
 * its own for the whole test: before each step it starts from the states the
 * backend reported, computes ONE step, and compares. Differences can then
 * never build up, and every step of every robot is checked.
 *
 * - CPU: every field must be equal. (With equality at every step this is the
 *   same as a reference that runs freely from the start.)
 * - GPU: floating point rounds differently, so positions may differ by
 *   2e-6 m plus two float steps, headings by 4e-6 rad and speeds by
 *   2e-6 m/s (relative above 1 m/s). Counters and flags must be equal. A
 *   yes/no decision (contact, wall, waypoint reached, facing the goal, which
 *   way to turn) may go either way only if the reference was within about
 *   1e-5 m or rad of the limit. The robot must then match one of the allowed
 *   outcomes completely. These cases are counted, and more than 5% fails.
 *   Contacts between robots that stand still at "round" positions are exact
 *   in floating point, so they get no such margin.
 *
 * Some checks use only the reported states and no reference: see
 * Bench::checkInvariants().
 */
#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#ifndef _WIN32
#include <sys/wait.h>
#include <unistd.h>
#endif

#include "geometry.hpp"
#include "mgr.hpp"
#include "profile.hpp"

using namespace sim2d;

namespace {

const float kPi = 3.14159265358979f;

/// Settings from the command line.
struct Options {
    bool gpu = false;
    bool tolerant = false; ///< GPU comparison rules (always on with gpu)
    int worlds = 256;
    int steps = 300;
    uint64_t seed = 1;
    std::string only;
};
Options opt;

/// Small random generator (splitmix64), so every platform gets the same scenarios.
struct Rng {
    uint64_t s;
    explicit Rng(uint64_t seed) : s(seed * 0x9E3779B97F4A7C15ull + 12345) {}
    uint64_t next()
    {
        uint64_t z = (s += 0x9E3779B97F4A7C15ull);
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
        return z ^ (z >> 31);
    }
    float uni(float a, float b) { return a + (b - a) * (float)(next() >> 40) / 16777216.f; }
    int below(int n) { return (int)(next() % (uint64_t)n); }
    bool chance(float p) { return uni(0.f, 1.f) < p; }
};

// ---------- the reference simulator ----------

/// Everything the reference knows about one robot slot.
struct RefRobot {
    // limits
    float radius = 0, vMax = 0, aMax = 0, omegaMax = 0;
    // state, same meaning as RobotState
    float x = 0, y = 0, theta = 0, v = 0;
    int next = 0, count = 0, stopped = 0, collided = 0, hitRobot = 0;
    int active = 0, mode = kModeWaypoint;
    // state that is not exported; the host knows it from the commands it sent
    float lin = 0, ang = 0;
    std::vector<Vec2> pts;
    // commands waiting for the next step (a newer one replaces an older one)
    bool hasSpawn = false, hasControl = false, hasPath = false;
    Sim::RobotSpawn spawn {};
    int newMode = 0;
    float newLin = 0, newAng = 0;
    std::vector<Vec2> newPts;
    // host side
    int hostMode = kModeWaypoint; ///< mode as Manager reports it
    float startTheta = 0;         ///< spawn heading; may be outside (-pi, pi]
};

/// One world of the reference.
struct RefWorld {
    MapGrid map;
    int movable = 0;              ///< free cells
    int count = 0;                ///< robots, by the host's count
    std::vector<RefRobot> robots; ///< one per slot
};

float wrap(float a)
{
    while (a > kPi) a -= 2.f * kPi;
    while (a < -kPi) a += 2.f * kPi;
    return a;
}

/// Apply waiting commands: spawn, then control, then waypoints.
void applyCommands(RefRobot &r)
{
    if (r.hasSpawn) {
        r.hasSpawn = false;
        const Sim::RobotSpawn &s = r.spawn;
        r.x = s.x; r.y = s.y; r.theta = s.theta; r.startTheta = s.theta;
        r.radius = s.radius; r.vMax = s.vMax; r.aMax = s.aMax; r.omegaMax = s.omegaMax;
        r.v = 0;
        r.next = r.count = r.stopped = r.collided = r.hitRobot = 0;
        r.active = 1;
        r.mode = kModeWaypoint;
        r.lin = r.ang = 0;
    }
    if (r.active && r.hasControl) {
        r.hasControl = false;
        if (r.newMode != r.mode) {
            r.mode = r.newMode;
            r.v = 0;
            r.next = r.count = 0;
        }
        r.lin = r.newLin;
        r.ang = r.newAng;
        r.stopped = r.collided = r.hitRobot = 0;
    }
    if (r.active && r.hasPath) {
        r.hasPath = false;
        r.pts = r.newPts;
        r.count = (int)r.pts.size();
        r.next = 0;
        r.stopped = r.collided = r.hitRobot = 0;
    }
}

/// Distance between neighbouring floats at |a|.
float floatStep(float a)
{
    a = std::fabs(a);
    return std::nextafterf(a, INFINITY) - a;
}

/// How far a position may differ from the reference after one step on the GPU.
float posTolerance(float a) { return 2e-6f + 2.f * floatStep(a); }

/// Decisions this close to their limit (m) may go either way on the GPU. Below 1e-4 on every map.
float contactMargin(float x, float y)
{
    return 1e-5f + 4.f * floatStep(std::max(std::fabs(x), std::fabs(y)));
}
const float kAngleMargin = 1e-5f;
const float kSpeedTolerance = 2e-6f;
const float kThetaTolerance = 4e-6f;

/// A multiple of 1/64 of moderate size. Sums, differences and squares of small distances between such numbers have no rounding.
bool isRound(float a)
{
    return std::fabs(a) <= 256.f && a * 64.f == std::floor(a * 64.f);
}

/// Where a robot is after driving, before contacts are checked.
struct Drive {
    float x, y, theta, v;
    int next, stopped;
    bool still; ///< did not move, so x and y are exactly the old ones
};

/// The yes/no decisions in one drive step.
enum Decision : unsigned {
    kReached = 1,  ///< within 0.05 m of the waypoint
    kFacing = 2,   ///< heading error over 0.5 rad
    kTurnSide = 4, ///< goal straight behind: turn left or right
    kWall = 8,     ///< new position touches a wall
};

/**
 * Drive one robot. `flip` turns the chosen decisions around, and `close`
 * returns the decisions that were near their limit.
 */
Drive driveOne(const RefRobot &r, const MapGrid &map, float dt,
               unsigned flip, unsigned &close)
{
    close = 0;
    Drive d { r.x, r.y, r.theta, r.v, r.next, r.stopped, true };
    float nx, ny;

    if (r.mode == kModeVelocity) {
        if (r.stopped) {
            d.v = 0.f;
            return d;
        }
        float target = fminf(fmaxf(r.lin, -r.vMax), r.vMax);
        float dv = r.aMax * dt;
        d.v += fminf(fmaxf(target - d.v, -dv), dv);
        float w = fminf(fmaxf(r.ang, -r.omegaMax), r.omegaMax);
        d.theta = wrap(d.theta + w * dt);
    } else {
        if (r.stopped || r.next >= r.count) {
            d.v = 0.f;
            return d;
        }
        Vec2 goal = r.pts[(size_t)r.next];
        if (isTurn(goal.x)) {
            float left = wrap(goal.y - r.theta), most = r.omegaMax * dt;
            if (std::fabs(left) > kPi - kAngleMargin) close |= kTurnSide;
            if (flip & kTurnSide) left = -left;
            bool done = std::fabs(left) <= most;
            if (std::fabs(std::fabs(left) - most) < kAngleMargin) close |= kReached;
            if (flip & kReached) done = !done;
            d.theta = wrap(r.theta + fminf(fmaxf(left, -most), most));
            d.v = 0.f;
            if (done) d.next++;
            return d;
        }
        float dx = goal.x - r.x;
        float dy = goal.y - r.y;
        float dist = std::sqrt(dx * dx + dy * dy);
        bool reached = dist < 0.05f;
        if (std::fabs(dist - 0.05f) < 1e-5f) close |= kReached;
        if (flip & kReached) reached = !reached;
        if (reached) {
            d.next++;
            d.v = 0.f;
            return d;
        }
        float err = wrap(std::atan2(dy, dx) - r.theta);
        if (std::fabs(err) > kPi - kAngleMargin) close |= kTurnSide;
        if (flip & kTurnSide) err = -err;
        float maxTurn = r.omegaMax * dt;
        d.theta = wrap(r.theta + fminf(fmaxf(err, -maxTurn), maxTurn));

        d.v = bs2d::trapezoidSpeed(dist, r.v, r.vMax, r.aMax, dt);
        bool turning = std::fabs(err) > 0.5f;
        if (std::fabs(std::fabs(err) - 0.5f) < kAngleMargin) close |= kFacing;
        if (flip & kFacing) turning = !turning;
        if (turning) d.v = 0.f;
    }

    nx = r.x + std::cos(d.theta) * d.v * dt;
    ny = r.y + std::sin(d.theta) * d.v * dt;
    bool wall = circleHitsWall(map, nx, ny, r.radius);
    bool exact = d.v == 0.f && isRound(r.x) && isRound(r.y) && isRound(r.radius) &&
                 isRound(map.originX) && isRound(map.originY);
    if (!exact) {
        float m = contactMargin(nx, ny);
        if (circleHitsWall(map, nx, ny, r.radius + m) !=
            circleHitsWall(map, nx, ny, r.radius - m)) close |= kWall;
    }
    if (flip & kWall) wall = !wall;
    if (wall) {
        d.stopped = 1;
        d.v = 0.f;
        return d;
    }
    d.still = d.v == 0.f;
    d.x = nx;
    d.y = ny;
    return d;
}

/// Do two circles overlap? Touching exactly does not count.
bool overlaps(const Drive &a, float ra, const Drive &b, float rb)
{
    float dx = a.x - b.x;
    float dy = a.y - b.y;
    float rr = ra + rb;
    return dx * dx + dy * dy < rr * rr;
}

/// Is this pair so close to just touching that rounding can decide?
bool nearlyTouching(const Drive &a, float ra, const Drive &b, float rb)
{
    double dx = (double)a.x - b.x, dy = (double)a.y - b.y;
    double rr = (double)ra + rb;
    double m = contactMargin(std::max(std::fabs(a.x), std::fabs(b.x)),
                             std::max(std::fabs(a.y), std::fabs(b.y)));
    double d2 = dx * dx + dy * dy;
    if (d2 >= (rr + m) * (rr + m) || d2 <= (rr - m) * (rr - m)) return false;
    bool exact = a.still && b.still && isRound(a.x) && isRound(a.y) &&
                 isRound(b.x) && isRound(b.y) && isRound(ra) && isRound(rb);
    return !exact;
}

/// The state after contacts are resolved.
RobotState finish(const RefRobot &r, const Drive &d, bool hit)
{
    RobotState s {};
    s.x = hit ? r.x : d.x;
    s.y = hit ? r.y : d.y;
    s.theta = d.theta;
    s.v = hit ? 0.f : d.v;
    s.next = d.next;
    s.count = r.count;
    s.stopped = hit ? 1 : d.stopped;
    s.collided = hit ? 1 : 0;
    s.hitRobot = hit ? 1 : r.hitRobot;
    s.active = 1;
    s.mode = r.mode;
    return s;
}

// ---------- comparing ----------

/// First field that differs, or null. `still` = the position must not have changed at all.
const char *firstDifference(const RobotState &sim, const RobotState &ref,
                            bool tolerant, bool still, double &a, double &b)
{
    auto pos = [&](float s, float r) {
        if (!tolerant || still) return s == r;
        return std::fabs(s - r) <= posTolerance(r);
    };
    auto angle = [&](float s, float r) {
        if (!tolerant) return s == r;
        double e = std::fabs((double)s - r);
        return std::min(e, std::fabs(e - 2.0 * M_PI)) <= kThetaTolerance;
    };
    auto speed = [&](float s, float r) {
        if (!tolerant || ref.stopped) return s == r;
        return std::fabs(s - r) <= kSpeedTolerance * std::max(1.f, std::fabs(r));
    };
#define FIELD(name, same) if (!(same)) { a = sim.name; b = ref.name; return #name; }
    FIELD(active, sim.active == ref.active)
    FIELD(collided, sim.collided == ref.collided)
    FIELD(hitRobot, sim.hitRobot == ref.hitRobot)
    FIELD(stopped, sim.stopped == ref.stopped)
    FIELD(mode, sim.mode == ref.mode)
    FIELD(count, sim.count == ref.count)
    FIELD(next, sim.next == ref.next)
    FIELD(x, pos(sim.x, ref.x))
    FIELD(y, pos(sim.y, ref.y))
    FIELD(theta, angle(sim.theta, ref.theta))
    FIELD(v, speed(sim.v, ref.v))
#undef FIELD
    return nullptr;
}

/// Is any wall, or the outside of the map, closer than r? Plain check over all cells, in double.
bool insideWall(const MapGrid &m, double x, double y, double r)
{
    double ox = m.originX, oy = m.originY;
    if (x - r < ox || y - r < oy || x + r > ox + m.width || y + r > oy + m.height) return true;
    for (int cy = 0; cy < m.height; cy++) {
        if (oy + cy > y + r || oy + cy + 1 < y - r) continue;
        for (int cx = 0; cx < m.width; cx++) {
            if (!m.cells[cy * m.width + cx]) continue;
            double dx = std::max({ ox + cx - x, x - (ox + cx + 1), 0.0 });
            double dy = std::max({ oy + cy - y, y - (oy + cy + 1), 0.0 });
            if (dx * dx + dy * dy < r * r) return true;
        }
    }
    return false;
}

/// The simulator under test and the reference, given the same worlds and commands.
class Bench {
public:
    // What happened, to prove that a scenario really tested something.
    long robotSteps = 0, contacts = 0, wallStops = 0, reached = 0;
    long added = 0, refused = 0, marginal = 0;
    double worstPos = 0, worstTheta = 0, worstSpeed = 0;
    std::string difference, invariant; ///< first problem of each kind
    int step_ = 0;

    Bench(float dt, int maxRobots, const std::vector<WorldSpec> &specs)
        : dt_(dt), tolerant_(opt.gpu || opt.tolerant)
    {
        Manager::Config cfg {};
        cfg.dt = dt;
        cfg.maxRobots = maxRobots;
        cfg.gpu = opt.gpu;
        mgr.reset(new Manager(cfg, specs));
        slots_ = mgr->maxRobots();
        for (const WorldSpec &spec : specs) {
            RefWorld w;
            w.map = spec.map;
            for (int i = 0; i < w.map.width * w.map.height; i++) w.movable += !w.map.cells[i];
            w.count = (int)spec.spawns.size();
            w.robots.resize((size_t)slots_);
            for (size_t i = 0; i < spec.spawns.size(); i++) {
                const Sim::RobotSpawn &s = spec.spawns[i];
                RefRobot &r = w.robots[i];
                r.x = s.x; r.y = s.y; r.theta = s.theta; r.startTheta = s.theta;
                r.radius = s.radius; r.vMax = s.vMax; r.aMax = s.aMax; r.omegaMax = s.omegaMax;
                r.active = s.active;
            }
            ref.push_back(std::move(w));
        }
    }

    std::unique_ptr<Manager> mgr;
    std::vector<RefWorld> ref;
    /// If set, every command also goes to this Manager, which must give the same answers.
    std::unique_ptr<Manager> twin;

    bool failed() const { return !difference.empty() || !invariant.empty(); }
    int worlds() const { return (int)ref.size(); }
    int count(int w) const { return ref[(size_t)w].count; }
    const RefRobot &robot(int w, int r) const { return ref[(size_t)w].robots[(size_t)r]; }

    // ---- commands: sent to both, and the answers must agree ----

    bool setWaypoints(int w, int r, const std::vector<Vec2> &pts)
    {
        RefRobot *b = find(w, r);
        bool ok = b && pts.size() <= (size_t)limits::maxWaypoints && b->hostMode == kModeWaypoint;
        if (ok) { b->hasPath = true; b->newPts = pts; }
        std::string err;
        answer("setWaypoints", w, r, mgr->setWaypoints((uint32_t)w, (uint32_t)r, pts, err), ok);
        if (twin) answer("setWaypoints (twin)", w, r, twin->setWaypoints((uint32_t)w, (uint32_t)r, pts, err), ok);
        return ok;
    }
    bool setVelocity(int w, int r, float lin, float ang)
    {
        RefRobot *b = find(w, r);
        bool ok = b && b->hostMode == kModeVelocity;
        if (ok) { b->hasControl = true; b->newMode = kModeVelocity; b->newLin = lin; b->newAng = ang; }
        std::string err;
        answer("setVelocity", w, r, mgr->setVelocity((uint32_t)w, (uint32_t)r, lin, ang, err), ok);
        if (twin) answer("setVelocity (twin)", w, r, twin->setVelocity((uint32_t)w, (uint32_t)r, lin, ang, err), ok);
        return ok;
    }
    /// One entry per slot. For the reference this is setVelocity() for each robot in velocity mode.
    void setVelocities(const std::vector<Vec2> &all)
    {
        for (int w = 0; w < worlds(); w++) {
            for (int r = 0; r < count(w); r++) {
                RefRobot &b = ref[(size_t)w].robots[(size_t)r];
                if (b.hostMode != kModeVelocity) continue;
                const Vec2 &c = all[(size_t)w * (size_t)slots_ + (size_t)r];
                b.hasControl = true; b.newMode = kModeVelocity; b.newLin = c.x; b.newAng = c.y;
            }
        }
        mgr->setVelocities(all);
        if (twin) twin->setVelocities(all);
    }
    size_t allSlots() const { return ref.size() * (size_t)slots_; }
    int slots() const { return slots_; }
    bool setMode(int w, int r, int mode)
    {
        RefRobot *b = find(w, r);
        bool ok = b && (mode == kModeWaypoint || mode == kModeVelocity);
        if (ok && b->hostMode != mode) {
            b->hostMode = mode;
            b->hasControl = true; b->newMode = mode; b->newLin = 0; b->newAng = 0;
        }
        std::string err;
        answer("setControlMode", w, r, mgr->setControlMode((uint32_t)w, (uint32_t)r, mode, err), ok);
        if (twin) answer("setControlMode (twin)", w, r, twin->setControlMode((uint32_t)w, (uint32_t)r, mode, err), ok);
        answer("controlMode", w, r, mgr->controlMode((uint32_t)w, (uint32_t)r),
               b ? b->hostMode : -1, false);
        return ok;
    }
    /// Returns the new id or -1.
    int add(int w, const Sim::RobotSpawn &s)
    {
        int id = -1;
        if (w >= 0 && w < worlds()) {
            RefWorld &rw = ref[(size_t)w];
            bool ok = rw.count < rw.movable && rw.count < slots_ &&
                      s.radius > 0 && s.vMax > 0 && s.aMax > 0 && s.omegaMax > 0 &&
                      !circleHitsWall(rw.map, s.x, s.y, s.radius);
            for (int i = 0; ok && i < rw.count; i++) {
                const RefRobot &o = rw.robots[(size_t)i];
                Drive a {}, b {};
                a.x = s.x; a.y = s.y;
                b.x = o.x; b.y = o.y;
                float br = o.radius;
                if (o.hasSpawn) { b.x = o.spawn.x; b.y = o.spawn.y; br = o.spawn.radius; }
                if (overlaps(a, s.radius, b, br)) ok = false;
            }
            if (ok) {
                id = rw.count++;
                RefRobot &r = rw.robots[(size_t)id];
                r.hasSpawn = true;
                r.spawn = s;
                r.hostMode = kModeWaypoint;
                added++;
            }
        }
        std::string err;
        answer("addRobot", w, id, mgr->addRobot((uint32_t)w, s, err), id, id < 0);
        if (twin) answer("addRobot (twin)", w, id, twin->addRobot((uint32_t)w, s, err), id, id < 0);
        return id;
    }

    /// Step both and compare every slot of every world. Returns false once something is wrong.
    bool step()
    {
        mgr->step();
        const RobotState *states = mgr->robotStates();
        for (int w = 0; w < worlds(); w++) {
            const RobotState *s = states + (size_t)w * (size_t)slots_;
            stepWorld(w, s);
            checkInvariants(w, s);
            takeStates(w, s);
        }
        if (bad_ > 1) difference += " (" + std::to_string(bad_) + " robots differ in this step)";
        step_++;
        return !failed();
    }

    /// The twin's states must have the same bits as the ones of `mgr`. `n` is the size of the twin's last step.
    void compareTwin(const char *when, int n)
    {
        const RobotState *a = mgr->robotStates(), *t = twin->robotStates();
        for (size_t i = 0; i < allSlots() && !failed(); i++) {
            if (!memcmp(&a[i], &t[i], sizeof(RobotState))) continue;
            double got = 0, want = 0;
            const char *f = firstDifference(t[i], a[i], false, true, got, want);
            say(difference, "world %d robot %d after step %d, %s step(%d): %s is %.9g, with single steps %.9g",
                (int)i / slots_, (int)i % slots_, step_ - 1, when, n,
                f ? f : "a sign of zero or padding", got, want);
        }
    }

private:
    RefRobot *find(int w, int r)
    {
        if (w < 0 || w >= worlds() || r < 0 || r >= ref[(size_t)w].count) return nullptr;
        return &ref[(size_t)w].robots[(size_t)r];
    }

    void answer(const char *what, int w, int r, int got, int want, bool isRefusal)
    {
        if (isRefusal) refused++;
        if (got != want && difference.empty()) {
            say(difference, "world %d robot %d before step %d: %s returned %d, reference %d",
                w, r, step_, what, got, want);
        }
    }
    void answer(const char *what, int w, int r, bool got, bool want)
    {
        answer(what, w, r, (int)got, (int)want, !want);
    }

    static void say(std::string &out, const char *fmt, ...)
    {
        char buf[400];
        va_list ap;
        va_start(ap, fmt);
        vsnprintf(buf, sizeof(buf), fmt, ap);
        va_end(ap);
        out = buf;
    }

    /// Compute one reference step of a world and compare it with the backend's states.
    void stepWorld(int w, const RobotState *sim)
    {
        RefWorld &rw = ref[(size_t)w];
        const size_t n = rw.robots.size(), used = (size_t)rw.count;
        for (RefRobot &r : rw.robots) applyCommands(r);

        // Every way each robot may drive: one, or more if a decision was close.
        outs_.resize(n);
        for (size_t i = 0; i < n; i++) {
            outs_[i].clear();
            const RefRobot &r = rw.robots[i];
            if (!r.active) continue;
            unsigned close;
            outs_[i].push_back(driveOne(r, rw.map, dt_, 0, close));
            if (!tolerant_ || !close) continue;
            for (unsigned flip = 1; flip < 16; flip++) {
                Drive d = driveOne(r, rw.map, dt_, flip, close);
                if ((flip & ~close) == 0) outs_[i].push_back(d);
            }
        }

        for (size_t i = 0; i < n; i++) {
            const RefRobot &r = rw.robots[i];
            RobotState want {};
            const char *field = nullptr;
            double got = 0, exp = 0;

            if (!r.active) {
                // Unused slot: nothing may change.
                want.x = r.x; want.y = r.y; want.theta = r.theta;
                field = firstDifference(sim[i], want, false, true, got, exp);
                if (field) report(w, (int)i, field, got, exp);
                continue;
            }

            robotSteps++;
            int allowed = 0;
            bool matched = false;
            for (const Drive &d : outs_[i]) {
                bool canHit = false, mustHit = false;
                for (size_t j = 0; j < used && !mustHit; j++) {
                    if (j == i || !rw.robots[j].active) continue;
                    bool any = false, all = true;
                    for (const Drive &o : outs_[j]) {
                        bool hit = overlaps(d, r.radius, o, rw.robots[j].radius);
                        if (tolerant_ && nearlyTouching(d, r.radius, o, rw.robots[j].radius)) {
                            any = true;
                            all = false;
                        } else {
                            any |= hit;
                            all &= hit;
                        }
                    }
                    canHit |= any;
                    mustHit |= all;
                }
                for (int hit = 0; hit < 2; hit++) {
                    if (hit ? !canHit : mustHit) continue;
                    RobotState c = finish(r, d, hit != 0);
                    allowed++;
                    double a, b;
                    const char *f = firstDifference(sim[i], c, tolerant_,
                                                    hit || d.still, a, b);
                    if (!f && !matched) {
                        matched = true;
                        noteError(sim[i], c);
                    }
                    if (allowed == 1) { field = f; got = a; exp = b; }
                }
            }
            if (allowed > 1) marginal++;
            if (!matched) report(w, (int)i, field, got, exp);
        }
    }

    void report(int w, int r, const char *field, double got, double want)
    {
        bad_++;
        if (difference.empty()) {
            say(difference, "world %d robot %d step %d: %s is %.9g, reference %.9g",
                w, r, step_, field, got, want);
        }
    }

    void noteError(const RobotState &s, const RobotState &c)
    {
        worstPos = std::max({ worstPos, std::fabs((double)s.x - c.x), std::fabs((double)s.y - c.y) });
        double e = std::fabs((double)s.theta - c.theta);
        worstTheta = std::max(worstTheta, std::min(e, std::fabs(e - 2.0 * M_PI)));
        worstSpeed = std::max(worstSpeed, std::fabs((double)s.v - c.v));
    }

    void broken(int w, int r, const char *what, double a, double b)
    {
        if (invariant.empty()) {
            say(invariant, "world %d robot %d step %d: %s (%.9g, limit %.9g)", w, r, step_, what, a, b);
        }
    }

    /**
     * Rules that must hold for any correct backend, checked on the reported
     * states only. `before` is each robot just before it drove.
     */
    void checkInvariants(int w, const RobotState *sim)
    {
        const RefWorld &rw = ref[(size_t)w];
        int collided = 0, last = 0;
        for (int i = 0; i < slots_; i++) {
            const RobotState &s = sim[i];
            const RefRobot &before = rw.robots[(size_t)i];
            if (!std::isfinite(s.x) || !std::isfinite(s.y) || !std::isfinite(s.theta) || !std::isfinite(s.v)) {
                broken(w, i, "not a finite number", s.x, 0);
                continue;
            }
            if (i >= rw.count && (s.active || s.x != 0 || s.y != 0 || s.v != 0 || s.count || s.stopped || s.collided)) {
                broken(w, i, "unused slot is not empty", s.active, 0);
            }
            if (!s.active) continue;

            float m = contactMargin(s.x, s.y);
            float moved = std::hypot(s.x - before.x, s.y - before.y);
            if (std::fabs(s.v) > before.vMax * 1.000001f) broken(w, i, "speed over vMax", s.v, before.vMax);
            if (s.mode == kModeWaypoint && s.v < 0) broken(w, i, "drives backwards to a waypoint", s.v, 0);
            if (s.v != 0 && std::fabs(s.v - before.v) > before.aMax * dt_ + 1e-5f) {
                broken(w, i, "speed changed faster than aMax", s.v - before.v, before.aMax * dt_);
            }
            if (moved > std::fabs(s.v) * dt_ + m) broken(w, i, "moved further than its speed allows", moved, s.v * dt_);
            double turn = std::fabs((double)s.theta - before.theta);
            turn = std::fabs(turn - 2.0 * M_PI * std::round(turn / (2.0 * M_PI)));
            if (turn > before.omegaMax * dt_ + 1e-5f) broken(w, i, "turned faster than omegaMax", turn, before.omegaMax * dt_);
            if (std::fabs(s.theta) > std::max(kPi, std::fabs(before.startTheta)) + 1e-6f) broken(w, i, "heading out of range", s.theta, kPi);
            if (s.collided && !(s.stopped && s.hitRobot)) broken(w, i, "in contact but not stopped", 0, 1);
            if (s.hitRobot && !s.stopped) broken(w, i, "hitRobot without stopped", 0, 1);
            if (s.stopped && s.v != 0) broken(w, i, "stopped but has speed", s.v, 0);
            if (s.count > limits::maxWaypoints || s.next > s.count) {
                broken(w, i, "waypoint counter out of range", s.next, s.count);
            }
            if (insideWall(rw.map, s.x, s.y, before.radius - m)) broken(w, i, "inside a wall", s.x, s.y);
            if (s.collided) { collided++; last = i; }

            // If two circles overlap, at least one was put back this step.
            for (int j = i + 1; j < rw.count; j++) {
                const RobotState &o = sim[j];
                if (!o.active || s.collided || o.collided) continue;
                double dx = (double)s.x - o.x, dy = (double)s.y - o.y;
                double rr = (double)before.radius + rw.robots[(size_t)j].radius - 2 * m;
                if (dx * dx + dy * dy < rr * rr) {
                    broken(w, i, "overlaps another robot without a flag", std::sqrt(dx * dx + dy * dy), rr);
                }
            }
        }
        if (collided == 1) broken(w, last, "the only robot in contact in its world", 1, 2);
    }

    /// Continue from the states the backend reported.
    void takeStates(int w, const RobotState *sim)
    {
        for (int i = 0; i < slots_; i++) {
            RefRobot &r = ref[(size_t)w].robots[(size_t)i];
            const RobotState &s = sim[i];
            if (s.hitRobot && !r.hitRobot) contacts++;
            if (s.stopped && !s.hitRobot && !r.stopped) wallStops++;
            if (s.next > r.next) reached++;
            r.x = s.x; r.y = s.y; r.theta = s.theta; r.v = s.v;
            r.next = s.next; r.count = std::min<int>(s.count, (int)r.pts.size());
            r.stopped = s.stopped; r.collided = s.collided; r.hitRobot = s.hitRobot;
            r.active = s.active; r.mode = s.mode;
        }
    }

    float dt_;
    bool tolerant_;
    int slots_ = 0;
    int bad_ = 0;
    std::vector<std::vector<Drive>> outs_;
};

// ---------- building worlds and commands ----------

/// A map with optional border walls and a share of random wall cells.
WorldSpec makeWorld(int w, int h, float ox, float oy, bool border,
                    float walls = 0.f, Rng *rng = nullptr)
{
    WorldSpec s {};
    s.map.width = w;
    s.map.height = h;
    s.map.originX = ox;
    s.map.originY = oy;
    for (int y = 0; y < h; y++) {
        for (int x = 0; x < w; x++) {
            bool edge = x == 0 || y == 0 || x == w - 1 || y == h - 1;
            bool wall = (border && edge) || (walls > 0.f && rng->chance(walls));
            s.map.cells[y * w + x] = wall ? 1 : 0;
        }
    }
    return s;
}

Sim::RobotSpawn robot(float x, float y, float theta, float radius,
                      float vMax = 2.f, float aMax = 1.f, float omegaMax = 1.f)
{
    return Sim::RobotSpawn { x, y, theta, radius, vMax, aMax, omegaMax, 1 };
}

Vec2 randomPoint(const MapGrid &m, Rng &rng)
{
    return Vec2 { m.originX + rng.uni(0.f, (float)m.width),
                  m.originY + rng.uni(0.f, (float)m.height) };
}

/// Random pose, limits and a radius between rMin and rMax.
Sim::RobotSpawn randomRobot(const MapGrid &m, Rng &rng, float rMin, float rMax)
{
    Vec2 p = randomPoint(m, rng);
    return robot(p.x, p.y, rng.uni(-3.14f, 3.14f), rng.uni(rMin, rMax),
                 rng.uni(0.5f, 3.f), rng.uni(0.5f, 6.f), rng.uni(0.5f, 6.f));
}

/// Add up to n robots that touch no wall and no other robot. Bigger ones first, so that they fit.
void scatter(WorldSpec &s, Rng &rng, int n, float rMin, float rMax)
{
    std::vector<Sim::RobotSpawn> all;
    for (int i = 0; i < n; i++) all.push_back(randomRobot(s.map, rng, rMin, rMax));
    std::sort(all.begin(), all.end(), [](auto &a, auto &b) { return a.radius > b.radius; });
    size_t first = s.spawns.size();
    for (Sim::RobotSpawn &c : all) {
        for (int t = 0; t < 60; t++) {
            bool ok = !circleHitsWall(s.map, c.x, c.y, c.radius);
            for (const Sim::RobotSpawn &o : s.spawns) {
                float rr = c.radius + o.radius + 0.001f;
                float dx = c.x - o.x, dy = c.y - o.y;
                if (dx * dx + dy * dy < rr * rr) { ok = false; break; }
            }
            if (ok) { s.spawns.push_back(c); break; }
            Vec2 p = randomPoint(s.map, rng);
            c.x = p.x;
            c.y = p.y;
        }
    }
    // Mix the sizes, so that slot order says nothing about radius.
    for (size_t i = s.spawns.size(); i > first + 1; i--) {
        std::swap(s.spawns[i - 1], s.spawns[first + (size_t)rng.below((int)(i - first))]);
    }
}

/// A random command that fits the robot's mode, sometimes after a mode switch.
void randomCommand(Bench &b, int w, int r, Rng &rng, float switchChance)
{
    if (rng.chance(switchChance)) {
        b.setMode(w, r, b.robot(w, r).hostMode == kModeWaypoint ? kModeVelocity : kModeWaypoint);
    }
    const RefRobot &a = b.robot(w, r);
    if (a.hostMode == kModeVelocity) {
        b.setVelocity(w, r, rng.uni(-4.f, 4.f), rng.uni(-5.f, 5.f));
    } else {
        // Near points, so that some are reached, and far ones to meet others on the way.
        std::vector<Vec2> pts;
        for (int i = 1 + rng.below(5); i > 0; i--) {
            Vec2 p = randomPoint(b.ref[(size_t)w].map, rng);
            if (rng.chance(0.5f)) p = Vec2 { a.x + rng.uni(-1.f, 1.f), a.y + rng.uni(-1.f, 1.f) };
            pts.push_back(p);
            if (rng.chance(0.2f)) pts.push_back(turnTo(rng.uni(-4.f, 4.f)));
        }
        b.setWaypoints(w, r, pts);
    }
}

/// Keep a world busy: new commands for stopped and finished robots, and now and then for a moving one.
void keepBusy(Bench &b, int w, Rng &rng, float switchChance)
{
    for (int r = 0; r < b.count(w); r++) {
        const RefRobot &a = b.robot(w, r);
        bool idle = a.hostMode == kModeWaypoint && a.next >= a.count;
        float p = a.stopped ? 0.25f : idle ? 0.4f : 0.01f;
        if (b.step_ == 0 || rng.chance(p)) randomCommand(b, w, r, rng, switchChance);
    }
}

// ---------- scenarios ----------

/// Least number of events a scenario must cause, or it did not test what it should.
struct Expect {
    long contacts = 0, wallStops = 0, reached = 0, added = 0, refused = 0;
};

int failures = 0;

bool wanted(const char *name)
{
    return opt.only.empty() || std::string(name).find(opt.only) != std::string::npos;
}

/// Print the one PASS/FAIL line of a scenario.
void finishScenario(const char *name, Bench &b, Expect e)
{
    std::string why;
    if (!b.difference.empty()) why = b.difference;
    if (!b.invariant.empty()) why += (why.empty() ? "" : "; ") + ("rule broken: " + b.invariant);
    double share = b.robotSteps ? 100.0 * (double)b.marginal / (double)b.robotSteps : 0.0;
    if (why.empty() && share > 5.0) why = "too many decisions too close to call";
    // Short runs (--steps) cannot reach the counts, so only check them on long ones.
    if (why.empty() && opt.steps >= 300) {
        auto need = [&](const char *what, long got, long min) {
            if (why.empty() && got < min) {
                why = std::string("weak test: only ") + std::to_string(got) + " " + what +
                      ", expected " + std::to_string(min);
            }
        };
        need("contacts", b.contacts, e.contacts);
        need("wall stops", b.wallStops, e.wallStops);
        need("waypoints reached", b.reached, e.reached);
        need("robots added", b.added, e.added);
        need("refused commands", b.refused, e.refused);
    }
    printf("%s %-16s %d worlds x %d slots, %d steps: %ld robot steps, %ld contacts, %ld wall stops, "
           "%ld waypoints, %ld added, %ld refused",
           why.empty() ? "PASS" : "FAIL", name, b.worlds(), b.mgr->maxRobots(), b.step_, b.robotSteps,
           b.contacts, b.wallStops, b.reached, b.added, b.refused);
    if (opt.gpu || opt.tolerant) {
        printf("; %ld close calls (%.4f%%), largest error %.2g m %.2g rad %.2g m/s",
               b.marginal, share, b.worstPos, b.worstTheta, b.worstSpeed);
    }
    if (!why.empty()) {
        printf(" -- %s", why.c_str());
        failures++;
    }
    printf("\n");
    fflush(stdout);
}

/// Build the batch, call `command(bench, step)` before every step, and report. Slow scenarios set `mostSteps`.
template <typename F>
void play(const char *name, float dt, int maxRobots,
          const std::vector<WorldSpec> &specs, Expect e, F command,
          int mostSteps = 1 << 30)
{
    Bench b(dt, maxRobots, specs);
    for (int i = 0; i < std::min(opt.steps, mostSteps); i++) {
        command(b, i);
        if (!b.step()) break;
    }
    finishScenario(name, b, e);
}

/// circleHitsWall() is shared with the sim, so check it against a plain version first.
void wallFunction(Rng &rng)
{
    long bad = 0, n = 200000, hits = 0;
    char first[200] = "";
    WorldSpec s;
    for (long i = 0; i < n; i++) {
        if (i % 2000 == 0) {
            s = makeWorld(5 + rng.below(30), 5 + rng.below(30), rng.uni(-40.f, 40.f),
                          rng.uni(-40.f, 40.f), rng.chance(0.5f), 0.1f, &rng);
        }
        Vec2 p = randomPoint(s.map, rng);
        float r = rng.uni(0.05f, 3.f);
        bool a = circleHitsWall(s.map, p.x, p.y, r);
        hits += a;
        bool sure = insideWall(s.map, p.x, p.y, r - 2e-5) == insideWall(s.map, p.x, p.y, r + 2e-5);
        if (sure && a != insideWall(s.map, p.x, p.y, r)) {
            if (!bad++) snprintf(first, sizeof(first), " -- x %.9g y %.9g r %.9g: %d", p.x, p.y, r, a);
        }
    }
    printf("%s %-16s %ld random circles, %ld on a wall, %ld wrong%s\n",
           bad ? "FAIL" : "PASS", "wall_function", n, hits, bad, first);
    if (bad) failures++;
}

void crowd(Rng &rng)
{
    std::vector<WorldSpec> specs;
    for (int w = 0; w < 6; w++) {
        specs.push_back(makeWorld(22, 22, 0.f, 0.f, true));
        scatter(specs.back(), rng, 180, 0.3f, w < 3 ? 0.3f : 0.45f);
    }
    play("crowd", 0.05f, 200, specs, { .contacts = 5000, .wallStops = 100, .reached = 300 },
         [&](Bench &b, int) {
             for (int w = 0; w < b.worlds(); w++) keepBusy(b, w, rng, 0.05f);
         });
}

void mixedRadii(Rng &rng)
{
    std::vector<WorldSpec> specs;
    for (int w = 0; w < 5; w++) {
        specs.push_back(makeWorld(50, 50, -25.f, -10.f, true));
        scatter(specs.back(), rng, 14, 2.f, 3.f);
        scatter(specs.back(), rng, 130, 0.1f, 0.6f);
        // Big robots must not always have the lowest ids.
        if (w % 2) std::reverse(specs.back().spawns.begin(), specs.back().spawns.end());
    }
    play("mixed_radii", 0.1f, 160, specs, { .contacts = 3000, .wallStops = 100 },
         [&](Bench &b, int) {
             for (int w = 0; w < b.worlds(); w++) keepBusy(b, w, rng, 0.05f);
         });
}

/// Only small robots at first. Later some worlds get a robot of 2.5 to 3 m, and the small ones drive into it.
void bigRobotLater(Rng &rng)
{
    std::vector<WorldSpec> specs;
    for (int w = 0; w < 6; w++) {
        specs.push_back(makeWorld(40, 40, 0.f, 0.f, false));
        scatter(specs.back(), rng, 70, 0.1f, 0.3f);
    }
    std::vector<int> big(6, -1);
    play("big_later", 0.1f, 80, specs, { .contacts = 300, .added = 3 },
         [&](Bench &b, int step) {
             for (int w = 0; w < b.worlds(); w++) {
                 bool gets = w % 2 == 0;
                 if (gets && step >= 40 && big[(size_t)w] < 0) {
                     for (int t = 0; t < 50 && big[(size_t)w] < 0; t++) {
                         big[(size_t)w] = b.add(w, robot(rng.uni(4.f, 36.f), rng.uni(4.f, 36.f), 0.f,
                                                         w == 0 ? 3.f : 2.5f, 0.5f));
                     }
                 }
                 keepBusy(b, w, rng, 0.02f);
                 int id = big[(size_t)w];
                 if (id < 0) continue;
                 // Send some robots straight at the big one.
                 for (int r = 0; r < b.count(w); r++) {
                     if (r == id || !rng.chance(0.05f) || b.robot(w, r).hostMode != kModeWaypoint) continue;
                     const RefRobot &g = b.robot(w, id);
                     Vec2 at = g.hasSpawn ? Vec2 { g.spawn.x, g.spawn.y } : Vec2 { g.x, g.y };
                     b.setWaypoints(w, r, { at });
                 }
             }
         });
}

/**
 * Pairs that stand across cell borders and cell corners, in 12 directions:
 * overlapping by 1/64 m, touching exactly, or 1/64 m apart. All robots of a
 * world have the same radius, so a grid with cells of one diameter has its
 * borders exactly at the pair centres. In half of the worlds the pairs are
 * shifted to other places in their cells. After 60 steps they start to move.
 */
void cellBorders(Rng &rng)
{
    const float radii[] = { 0.25f, 0.5f, 0.625f, 0.75f, 1.f, 1.5f };
    std::vector<WorldSpec> specs;
    for (int k = 0; k < 24; k++) {
        float r = radii[k % 6], cell = 2.f * r;
        bool shifted = (k / 6) % 2 == 1;
        float ox = k < 12 ? 0.f : -24.f, oy = k < 12 ? 0.f : -13.5f;
        WorldSpec s = makeWorld(48, 48, ox, oy, false);
        int across = (int)(48.f / (3.f * cell));
        for (int i = 0; i < across * across && s.spawns.size() < 150; i++) {
            // With many places, use some of them, spread over the map.
            if (across * across > 100 && !rng.chance(75.f / (float)(across * across))) continue;
            float cx = ox + (float)(i % across * 3 + 1) * cell;
            float cy = oy + (float)(i / across * 3 + 1) * cell;
            if (shifted) {
                cx += (float)rng.below((int)(cell * 64.f)) / 64.f;
                cy += (float)rng.below((int)(cell * 64.f)) / 64.f;
            }
            static const float dirs[12][2] = {
                { 1, 0 }, { 0, 1 }, { -1, 0 }, { 0, -1 },
                { 0.70710678f, 0.70710678f }, { -0.70710678f, 0.70710678f },
                { 0.70710678f, -0.70710678f }, { -0.70710678f, -0.70710678f },
                { 0.6f, 0.8f }, { -0.8f, 0.6f }, { 0.8f, -0.6f }, { -0.6f, -0.8f } };
            const float *d = dirs[rng.below(12)];
            float gap = cell + (float)(rng.below(3) - 1) / 64.f;
            // Round to 1/64 m where possible, so that touching is exact.
            float ax = cx - std::floor(d[0] * gap * 32.f + 0.01f) / 64.f;
            float ay = cy - std::floor(d[1] * gap * 32.f + 0.01f) / 64.f;
            float bx = ax + d[0] * gap, by = ay + d[1] * gap;
            if (std::fabs(bx * 64.f - std::round(bx * 64.f)) < 0.01f) bx = std::round(bx * 64.f) / 64.f;
            if (std::fabs(by * 64.f - std::round(by * 64.f)) < 0.01f) by = std::round(by * 64.f) / 64.f;
            if (gap == cell && !(isRound(bx) && isRound(by))) {
                // Touching here depends on rounding, so leave a gap instead.
                bx += d[0] / 64.f;
                by += d[1] / 64.f;
            }
            if (circleHitsWall(s.map, ax, ay, r) || circleHitsWall(s.map, bx, by, r)) continue;
            bool free = true;
            for (const Sim::RobotSpawn &o : s.spawns) {
                float lim = cell + 0.05f;
                if (std::hypot(o.x - ax, o.y - ay) < lim || std::hypot(o.x - bx, o.y - by) < lim) free = false;
            }
            if (!free) continue;
            s.spawns.push_back(robot(ax, ay, rng.uni(-3.f, 3.f), r));
            s.spawns.push_back(robot(bx, by, rng.uni(-3.f, 3.f), r));
        }
        specs.push_back(s);
    }
    play("cell_borders", 0.05f, 160, specs, { .contacts = 500 },
         [&](Bench &b, int step) {
             if (step < 60) return;
             for (int w = 0; w < b.worlds(); w++) {
                 for (int r = 0; r < b.count(w); r++) {
                     if (step > 60 && !rng.chance(0.05f)) continue;
                     b.setMode(w, r, kModeVelocity);
                     b.setVelocity(w, r, rng.uni(-1.f, 1.f), rng.uni(-1.f, 1.f));
                 }
             }
         });
}

/// Robots driven at the edges and corners of maps without border walls, with different origins.
void mapEdges(Rng &rng)
{
    const float origins[][2] = { { 0.f, 0.f }, { -7.5f, -7.5f }, { -3.3f, 2.45f },
                                 { 100.25f, -64.7f }, { -200.1f, -0.1f }, { -8.f, -4.f } };
    std::vector<WorldSpec> specs;
    for (int k = 0; k < 12; k++) {
        const float *o = origins[k % 6];
        WorldSpec s = makeWorld(k < 6 ? 16 : 9, k < 6 ? 11 : 17, o[0], o[1], false);
        // One robot exactly against each edge of the first map (all numbers are exact).
        if (k == 0) {
            s.spawns.push_back(robot(0.5f, 5.5f, 1.f, 0.5f));
            s.spawns.push_back(robot(5.5f, 0.5f, 1.f, 0.5f));
            s.spawns.push_back(robot(15.5f, 5.5f, 1.f, 0.5f));
            s.spawns.push_back(robot(5.5f, 10.5f, 1.f, 0.5f));
        }
        scatter(s, rng, 14, 0.1f, 0.8f);
        specs.push_back(s);
    }
    play("map_edges", 0.1f, 24, specs, { .contacts = 300, .wallStops = 200 },
         [&](Bench &b, int step) {
             for (int w = 0; w < b.worlds(); w++) {
                 const MapGrid &m = b.ref[(size_t)w].map;
                 for (int r = 0; r < b.count(w); r++) {
                     const RefRobot &a = b.robot(w, r);
                     if (w == 0 && r < 4 && step < 50) {
                         // Standing still in velocity mode also runs the wall check.
                         if (step == 5) b.setMode(w, r, kModeVelocity);
                         continue;
                     }
                     bool idle = a.next >= a.count;
                     if (!rng.chance(a.stopped ? 0.3f : idle ? 0.5f : 0.02f)) continue;
                     if (a.hostMode == kModeVelocity) { randomCommand(b, w, r, rng, 0.3f); continue; }
                     // A corner, or a point on an edge, just inside or outside of the map.
                     float x = rng.uni(-0.5f, (float)m.width + 0.5f), y = rng.uni(-0.5f, (float)m.height + 0.5f);
                     int side = rng.below(3);
                     if (side != 1) x = rng.chance(0.5f) ? 0.f : (float)m.width;
                     if (side != 0) y = rng.chance(0.5f) ? 0.f : (float)m.height;
                     b.setWaypoints(w, r, { { m.originX + x, m.originY + y } });
                     if (rng.chance(0.05f)) randomCommand(b, w, r, rng, 1.f);
                 }
             }
         });
}

void walls(Rng &rng)
{
    std::vector<WorldSpec> specs;
    for (int w = 0; w < 8; w++) {
        specs.push_back(makeWorld(30, 24, w % 2 ? -12.35f : 0.f, w % 2 ? 3.8f : 0.f, w % 3 != 0,
                                  0.05f + 0.03f * (float)w, &rng));
        scatter(specs.back(), rng, 60, 0.1f, w < 4 ? 0.5f : 1.2f);
    }
    play("walls", 0.05f, 60, specs, { .contacts = 300, .wallStops = 2000 },
         [&](Bench &b, int) {
             for (int w = 0; w < b.worlds(); w++) keepBusy(b, w, rng, 0.1f);
         });
}

/// Velocity mode with both signs and over the limits, mode switches, and commands that must be refused.
void modes(Rng &rng)
{
    std::vector<WorldSpec> specs;
    for (int w = 0; w < 16; w++) {
        specs.push_back(makeWorld(11, 11, -5.5f, -5.5f, true));
        scatter(specs.back(), rng, 14, 0.2f, 0.4f);
    }
    play("modes", 1.f / 30.f, 40, specs, { .contacts = 50, .wallStops = 30, .refused = 500 },
         [&](Bench &b, int step) {
             for (int w = 0; w < b.worlds(); w++) {
                 for (int r = 0; r < b.count(w); r++) {
                     if (step == 0 && r % 3) {
                         b.setMode(w, r, kModeVelocity);
                         b.setVelocity(w, r, r % 2 ? 9.f : -9.f, r % 4 < 2 ? 9.f : -9.f);
                     }
                     if (!rng.chance(0.06f)) continue;
                     switch (rng.below(7)) {
                     case 0:  // wrong command for the mode, or the right one
                         b.setVelocity(w, r, rng.uni(-3.f, 3.f), rng.uni(-3.f, 3.f));
                         b.setWaypoints(w, r, { randomPoint(b.ref[(size_t)w].map, rng) });
                         break;
                     case 1:  // there and back before the step: the old path stays
                         b.setMode(w, r, 1 - b.robot(w, r).hostMode);
                         b.setMode(w, r, 1 - b.robot(w, r).hostMode);
                         break;
                     case 2:  // path, then velocity mode, all before one step
                         b.setWaypoints(w, r, { randomPoint(b.ref[(size_t)w].map, rng) });
                         b.setMode(w, r, kModeVelocity);
                         b.setVelocity(w, r, rng.uni(-3.f, 3.f), rng.uni(-3.f, 3.f));
                         break;
                     case 3:
                         b.setMode(w, r, 2 + rng.below(5));  // unknown mode
                         b.setMode(w, r, b.robot(w, r).hostMode);  // no change
                         break;
                     case 4:  // no such robot or world
                         b.setVelocity(w, b.count(w) + rng.below(100), 1.f, 1.f);
                         b.setWaypoints(b.worlds(), r, { { 1.f, 1.f } });
                         b.setMode(w, b.count(w), kModeVelocity);
                         break;
                     case 5:
                         if (b.robot(w, r).hostMode == kModeVelocity) b.setVelocity(w, r, 0.f, 0.f);
                         break;
                     default:
                         randomCommand(b, w, r, rng, 0.5f);
                     }
                 }
             }
         });
}

/// Lists replaced while moving, empty lists, full lists, too long lists, and points already reached.
void waypoints(Rng &rng)
{
    const int most = (int)limits::maxWaypoints;
    std::vector<WorldSpec> specs;
    for (int w = 0; w < 6; w++) {
        specs.push_back(makeWorld(30, 30, 0.f, 0.f, false));
        scatter(specs.back(), rng, 25, 0.1f, 0.3f);
    }
    play("waypoints", 0.1f, 25, specs, { .reached = 3000, .refused = 50 },
         [&](Bench &b, int) {
             for (int w = 0; w < b.worlds(); w++) {
                 for (int r = 0; r < b.count(w); r++) {
                     const RefRobot &a = b.robot(w, r);
                     bool idle = a.stopped || a.next >= a.count;
                     if (!rng.chance(idle ? 0.3f : 0.03f)) continue;
                     std::vector<Vec2> pts;
                     int kind = rng.below(6);
                     int n = kind == 0 ? 0 : kind == 1 ? most : kind == 2 ? most + 1 + rng.below(3)
                                                              : 1 + rng.below(most);
                     Vec2 p { a.x, a.y };
                     for (int i = 0; i < n; i++) {
                         // Short hops, often shorter than the 0.05 m limit.
                         float hop = rng.chance(0.5f) ? 0.03f : 0.4f;
                         p.x += rng.uni(-hop, hop);
                         p.y += rng.uni(-hop, hop);
                         pts.push_back(p);
                     }
                     b.setWaypoints(w, r, pts);
                     if (rng.chance(0.1f)) b.setWaypoints(w, r, { p, { a.x, a.y } });  // replaced before the step
                 }
             }
         });
}

/// Robots added at run time in some worlds only, with commands in the same step, until worlds are full.
void addRobots(Rng &rng)
{
    std::vector<WorldSpec> specs;
    for (int w = 0; w < 9; w++) {
        // World 8 has only 9 free cells, so it is full before its slots are.
        specs.push_back(w == 8 ? makeWorld(3, 3, 0.f, 0.f, false) : makeWorld(20, 20, 0.f, 0.f, true));
        if (w < 8) scatter(specs.back(), rng, w * 5, 0.2f, 0.5f);
    }
    play("add_robots", 0.05f, 50, specs, { .contacts = 200, .added = 120, .refused = 200 },
         [&](Bench &b, int step) {
             for (int w = 0; w < b.worlds(); w++) {
                 bool gets = w != 1 && w != 4;
                 if (gets && (step == 0 || rng.chance(0.3f))) {
                     Sim::RobotSpawn s = randomRobot(b.ref[(size_t)w].map, rng, 0.1f, w == 8 ? 0.15f : 0.5f);
                     if (rng.chance(0.05f)) s.radius = 0.f;
                     if (rng.chance(0.05f)) s.omegaMax = -1.f;
                     int id = b.add(w, s);
                     b.add(w, s);  // same place again: always refused
                     if (id >= 0 && rng.chance(0.5f)) randomCommand(b, w, id, rng, 0.4f);
                 }
                 if (step > 0) keepBusy(b, w, rng, 0.05f);
             }
             if (step % 50 == 0) b.add(b.worlds(), robot(5.f, 5.f, 0.f, 0.3f));
         });
}

/// Different map sizes and robot counts in one batch, up to the largest map.
void mixedWorlds(Rng &rng)
{
    const int big = (int)limits::maxMapDim;
    const int size[][3] = { { big, big, 250 }, { 3, 3, 1 }, { 10, 40, 60 }, { 40, 10, 60 }, { 1, 30, 6 },
                            { 30, 1, 6 }, { 1, 1, 1 }, { 25, 25, 0 }, { big, 5, 90 }, { 12, 12, 40 } };
    std::vector<WorldSpec> specs;
    for (auto &s : size) {
        specs.push_back(makeWorld(s[0], s[1], rng.uni(-60.f, 60.f), rng.uni(-60.f, 60.f), false,
                                  s[0] > 9 && s[1] > 9 ? 0.05f : 0.f, &rng));
        scatter(specs.back(), rng, s[2], 0.1f, s[0] > 2 && s[1] > 2 ? 0.6f : 0.4f);
    }
    play("mixed_worlds", 0.1f, 260, specs, { .contacts = 300, .wallStops = 500 },
         [&](Bench &b, int) {
             for (int w = 0; w < b.worlds(); w++) keepBusy(b, w, rng, 0.1f);
         });
}

/// Empty worlds, worlds whose robots never get a command, and busy worlds side by side.
void idleWorlds(Rng &rng)
{
    std::vector<WorldSpec> specs;
    for (int w = 0; w < 12; w++) {
        specs.push_back(makeWorld(14, 14, -7.f, -7.f, true));
        if (w % 3) scatter(specs.back(), rng, 40, 0.3f, 0.4f);
    }
    play("idle_worlds", 0.05f, 64, specs, { .contacts = 500 },
         [&](Bench &b, int) {
             for (int w = 2; w < b.worlds(); w += 3) keepBusy(b, w, rng, 0.05f);
         });
}

/// No world has a robot at first. Two of them get robots much later. Uses the default slot count.
void allEmpty(Rng &rng)
{
    std::vector<WorldSpec> specs(5, makeWorld(10, 10, 0.f, 0.f, true));
    play("all_empty", 0.05f, 0, specs, { .contacts = 10, .added = 12 },
         [&](Bench &b, int step) {
             for (int w = 1; w < 5; w += 3) {
                 if (step > 20 && step < 80) b.add(w, randomRobot(b.ref[(size_t)w].map, rng, 0.2f, 0.4f));
                 if (step > 0) keepBusy(b, w, rng, 0.05f);
             }
         });
}

void oneRobot(Rng &rng)
{
    std::vector<WorldSpec> specs(1, makeWorld(20, 20, 0.f, 0.f, true));
    specs[0].spawns.push_back(robot(10.5f, 10.5f, 0.f, 0.3f));
    play("one_robot", 0.1f, 1, specs, { .reached = 1 },
         [&](Bench &b, int) { keepBusy(b, 0, rng, 0.05f); });
}

/**
 * Special starts: robots on top of each other, a slot that is filled but not
 * active, headings outside of (-pi, pi], and rows of robots that drive close
 * behind each other, where one robot moves into the place another goes back to.
 */
void specialStarts(Rng &rng)
{
    std::vector<WorldSpec> specs;
    for (int w = 0; w < 8; w++) {
        // The map covers (0, 0), where the unused slots are.
        WorldSpec s = makeWorld(24, 24, -12.f, -12.f, false);
        s.spawns.push_back(robot(-8.f, -8.f, 0.f, 0.5f));
        s.spawns.push_back(robot(-8.f, -8.f, 0.f, 0.5f));    // same place
        s.spawns.push_back(robot(-7.25f, -8.f, 0.f, 0.5f));  // overlaps both
        s.spawns.push_back(robot(-6.25f, -8.f, 0.f, 0.5f));  // only touches the one before
        s.spawns.push_back(robot(8.f, -8.f, 0.f, 3.f));      // small robot inside a big one
        s.spawns.push_back(robot(9.f, -8.f, 0.f, 0.1f));
        Sim::RobotSpawn off = robot(0.f, 5.f, 0.f, 1.f);     // not active: must not be hit
        off.active = 0;
        s.spawns.push_back(off);
        for (int i = 0; i < 10; i++) {
            float x = -10.f + 0.7f * (float)i + rng.uni(0.f, 0.05f);
            s.spawns.push_back(robot(x, 5.f, i % 3 ? 0.f : 6.5f, 0.3f, 1.f + 0.1f * (float)i, 6.f, 6.f));
            s.spawns.push_back(robot(x, 0.f, i % 3 ? 0.f : -9.f, 0.3f, 2.f - 0.1f * (float)i, 6.f, 6.f));
        }
        specs.push_back(s);
    }
    play("special_starts", 0.1f, 40, specs, { .contacts = 200 },
         [&](Bench &b, int step) {
             for (int w = 0; w < b.worlds(); w++) {
                 for (int r = 0; r < b.count(w); r++) {
                     const RefRobot &a = b.robot(w, r);
                     if (step < 10 || !a.active) continue;
                     if (r < 7) {
                         // These overlap from the start, so no command may free them.
                         if (rng.chance(0.05f)) b.setWaypoints(w, r, { { 0.f, -8.f } });
                     } else if (step == 10 || (a.stopped && rng.chance(0.3f))) {
                         float y = (r - 7) % 2 ? 0.f : 5.f;
                         b.setWaypoints(w, r, { { rng.uni(6.f, 11.f), y }, { rng.uni(-11.f, 11.f), y } });
                     }
                 }
             }
         });
}

/// Many small worlds that all differ, with some empty and some idle, to find data that leaks between worlds.
void manyWorlds(Rng &rng)
{
    std::vector<WorldSpec> specs;
    for (int w = 0; w < opt.worlds; w++) {
        specs.push_back(makeWorld(6 + rng.below(8), 6 + rng.below(8), rng.uni(-20.f, 20.f), rng.uni(-20.f, 20.f),
                                  rng.chance(0.5f), 0.04f, &rng));
        if (w % 7) scatter(specs.back(), rng, 1 + rng.below(20), 0.15f, rng.chance(0.2f) ? 1.f : 0.4f);
    }
    long n = opt.worlds;
    play("many_worlds", 0.05f, 24, specs, { .contacts = 5 * n, .wallStops = 5 * n, .added = n / 2 },
         [&](Bench &b, int step) {
             for (int w = 0; w < b.worlds(); w++) {
                 if (w % 5 == 3) continue;  // idle
                 if (w % 3 == 0 && step > 0 && rng.chance(0.03f)) {
                     b.add(w, randomRobot(b.ref[(size_t)w].map, rng, 0.1f, 0.6f));
                 }
                 keepBusy(b, w, rng, 0.05f);
             }
         });
}

/// Worlds of very different sizes in one batch: 5 to 3000 robots, in dense crowds.
void bigWorlds(Rng &rng)
{
    const int robots[] = { 900, 5, 1100, 40, 3000, 0 };
    std::vector<WorldSpec> specs;
    for (int n : robots) {
        int side = std::max(8, (int)std::sqrt((float)n * 1.7f));
        specs.push_back(makeWorld(side, side, rng.uni(-50.f, 50.f), rng.uni(-50.f, 50.f), n % 200 == 0));
        scatter(specs.back(), rng, n, 0.25f, 0.35f);
    }
    play("big_worlds", 0.05f, 3000, specs, { .contacts = 10000, .wallStops = 100, .reached = 1000 },
         [&](Bench &b, int) {
             for (int w = 0; w < b.worlds(); w++) keepBusy(b, w, rng, 0.05f);
         }, 100);
}

/**
 * Worlds that get robots at run time while they are near a size where the GPU
 * version changes the way it steps them: about 1000 or 2050 robots, depending
 * on the GPU's on-chip memory. Worlds 0 and 3 grow slowly past those sizes.
 * Worlds 1 and 4 are just past them and get one very big robot, which makes
 * their robot grid coarse and small. World 2 is small and grows too.
 */
void growWorlds(Rng &rng)
{
    std::vector<WorldSpec> specs;
    const int robots[] = { 950, 990, 20, 2020, 2060 };
    for (int w = 0; w < 5; w++) {
        int side = w < 3 ? 48 : 68;
        specs.push_back(makeWorld(side, side, w * -10.3f, w * 4.f, true));
        WorldSpec &s = specs.back();
        // Keep a place free for the big robot.
        bool getsBig = w == 1 || w == 4;
        if (getsBig) s.spawns.push_back(robot(s.map.originX + 24.f, s.map.originY + 24.f, 0.f, 3.2f));
        scatter(s, rng, robots[w], 0.25f, 0.3f);
        if (getsBig) s.spawns.erase(s.spawns.begin());
    }
    int big = 0;
    play("grow_worlds", 0.05f, 2300, specs, { .contacts = 3000, .added = 150 },
         [&](Bench &b, int step) {
             if (step == 30) {
                 for (int w : { 1, 4 }) {
                     const MapGrid &m = b.ref[(size_t)w].map;
                     big += b.add(w, robot(m.originX + 24.f, m.originY + 24.f, 0.f, 3.f, 0.5f)) >= 0;
                 }
             }
             for (int w = 0; w < b.worlds(); w++) {
                 if ((w == 1 || w == 4) && step <= 30) continue;  // stand still until the big robot is there
                 if (w == 0 || w == 2 || w == 3) {
                     for (int i = 0; i < 4; i++) {
                         int id = b.add(w, randomRobot(b.ref[(size_t)w].map, rng, 0.1f, 0.3f));
                         if (id >= 0) randomCommand(b, w, id, rng, 0.2f);
                     }
                 }
                 keepBusy(b, w, rng, 0.05f);
             }
         }, 120);
    if (wanted("grow_worlds") && opt.steps >= 300 && big < 2) {
        printf("FAIL grow_worlds      a big robot could not be added\n");
        failures++;
    }
}

/**
 * Manager::step(n) against n calls of step(). A second Manager gets the same
 * commands, but does its steps in groups of up to 100, and its states must
 * have the same bits. Now and then they are not read after a group, or only
 * read after the next commands were given; those must not show yet.
 */
void multiStep(Rng &rng)
{
    std::vector<WorldSpec> specs;
    const int robots[] = { 150, 30, 1050, 0, 60 };
    for (int n : robots) {
        int side = std::max(10, (int)std::sqrt((float)n * 2.f));
        specs.push_back(makeWorld(side, side, -4.4f, 7.f, true, 0.02f, &rng));
        scatter(specs.back(), rng, n, 0.2f, 0.35f);
    }
    Bench b(0.05f, 1100, specs);
    Manager::Config cfg {};
    cfg.dt = 0.05f;
    cfg.maxRobots = 1100;
    cfg.gpu = opt.gpu;
    b.twin.reset(new Manager(cfg, specs));

    const int groups[] = { 1, 2, 3, 0, 33, 1, 65, 5, 1, 32, 4, 31, 2, 64, 1, 3, 100, 7 };
    int g = 0, last = 0;
    bool unread = false;
    while (b.step_ < opt.steps && !b.failed()) {
        bool adds = rng.chance(0.4f);  // adding reads the states, so do not always do it
        for (int w = 0; w < b.worlds(); w++) {
            for (int i = 0; adds && i < 6; i++) {
                if (w != 1 && b.step_ > 0 && rng.chance(0.5f)) {
                    b.add(w, randomRobot(b.ref[(size_t)w].map, rng, 0.1f, 0.3f));
                }
            }
            // Many commands at once, since no more can follow during the group.
            for (int r = 0; r < b.count(w); r++) {
                if (rng.chance(0.6f)) randomCommand(b, w, r, rng, 0.2f);
            }
        }
        if (rng.chance(0.5f)) {
            std::vector<Vec2> all(b.allSlots());
            for (Vec2 &v : all) v = Vec2 { rng.uni(-3.f, 3.f), rng.uni(-3.f, 3.f) };
            b.setVelocities(all);
        }
        if (unread && !b.failed()) b.compareTwin("read after new commands,", last);

        int n = std::min(groups[g++ % 18], opt.steps - b.step_);
        if (!b.failed()) b.twin->step((uint32_t)n);
        for (int i = 0; i < n && !b.failed(); i++) b.step();
        last = n;
        unread = rng.chance(0.6f);
        if (!unread && !b.failed()) b.compareTwin("after", n);
    }
    if (!b.failed()) b.compareTwin("at the end, after", last);
    finishScenario("multi_step", b, { .contacts = 1500, .added = 10 });
}

/// Setpoints for all slots. Slots that must be left alone get values that would break them.
std::vector<Vec2> randomVelocities(const Bench &b, Rng &rng)
{
    std::vector<Vec2> all(b.allSlots(), Vec2 { NAN, NAN });
    for (int w = 0; w < b.worlds(); w++) {
        for (int r = 0; r < b.count(w); r++) {
            if (b.robot(w, r).hostMode != kModeVelocity) continue;
            all[(size_t)w * (size_t)b.slots() + (size_t)r] = Vec2 { rng.uni(-4.f, 4.f), rng.uni(-5.f, 5.f) };
        }
    }
    return all;
}

/**
 * Manager::setVelocities() alone and together with single commands for the
 * same step, before and after it. `switches` adds mode changes and new robots.
 */
void playVelocities(const char *name, Rng &rng, const std::vector<int> &robots,
                    int slots, bool singles, bool switches)
{
    std::vector<WorldSpec> specs;
    for (int n : robots) {
        int side = std::max(14, (int)std::sqrt((float)n * 2.f));
        specs.push_back(makeWorld(side, side, -5.f, -5.f, true));
        scatter(specs.back(), rng, n, 0.2f, 0.35f);
    }
    play(name, 0.05f, slots, specs, { .contacts = 200, .wallStops = 50, .added = switches ? 20 : 0 },
         [&](Bench &b, int step) {
             auto some = [&](float p, auto f) {
                 for (int w = 0; w < b.worlds(); w++) {
                     for (int r = 0; r < b.count(w); r++) if (rng.chance(p)) f(w, r);
                 }
             };
             auto single = [&](int w, int r) {
                 if (b.robot(w, r).hostMode == kModeVelocity) b.setVelocity(w, r, rng.uni(-3.f, 3.f), rng.uni(-3.f, 3.f));
             };
             auto change = [&](int w, int r) {
                 if (switches) b.setMode(w, r, 1 - b.robot(w, r).hostMode);
                 if (switches && rng.chance(0.3f)) b.setMode(w, r, 1 - b.robot(w, r).hostMode);
                 randomCommand(b, w, r, rng, 0.f);
             };
             if (step == 0) some(0.7f, [&](int w, int r) { b.setMode(w, r, kModeVelocity); });
             some(0.02f, [&](int w, int r) {
                 if (b.robot(w, r).hostMode == kModeWaypoint) randomCommand(b, w, r, rng, 0.f);
             });
             if (singles) some(0.1f, single);
             if (switches) some(0.02f, change);
             if (step == 0 || rng.chance(0.3f)) b.setVelocities(randomVelocities(b, rng));
             if (singles) some(0.1f, single);
             if (switches) {
                 some(0.02f, change);
                 for (int w = 0; w < b.worlds(); w++) {
                     if (!rng.chance(0.2f)) continue;
                     int id = b.add(w, randomRobot(b.ref[(size_t)w].map, rng, 0.1f, 0.3f));
                     if (id >= 0) b.setMode(w, id, kModeVelocity);
                 }
                 if (rng.chance(0.1f)) b.setVelocities(randomVelocities(b, rng));
             }
         }, 200);
}

/// Few of the slots are in use.
void velocitiesFew(Rng &rng) { playVelocities("velocities_few", rng, { 40, 0, 7, 60, 25 }, 190, false, false); }
/// Most slots are in use, with one world of over 1000 robots.
void velocitiesMany(Rng &rng) { playVelocities("velocities_many", rng, { 700, 1050, 300 }, 1100, false, false); }
/// With setVelocity() in the same step. The later command wins.
void velocitiesOrder(Rng &rng) { playVelocities("velocities_order", rng, { 60, 30, 1050 }, 1100, true, false); }
/// With mode switches, waypoint lists and new robots in the same step.
void velocitiesMixed(Rng &rng) { playVelocities("velocities_mixed", rng, { 60, 30, 0, 45 }, 80, true, true); }

/**
 * Cases where a setVelocities() that is applied too early or too late gives a
 * wrong result. Each `kind` is its own scenario:
 *
 * 1. setVelocities(), then a switch to velocity mode: the robot was not in
 *    velocity mode for the call, so it must stand still or take its own later
 *    setVelocity().
 * 2. A switch to velocity mode, setVelocities(), and back to waypoint mode
 *    before the step: the mode did not change, so the old path stays.
 * 3. setWaypoints(), setVelocities(), then a switch to velocity mode: the
 *    step applies mode switches before paths, whatever the order of the calls.
 * 4. Commands and setVelocities() after steps whose states were not read: the
 *    states read before the next step must not show the commands.
 */
void playBatchCase(const char *name, int kind, Rng &rng)
{
    std::vector<WorldSpec> specs;
    for (int n : { 40, 1050, 15 }) {
        int side = std::max(14, (int)std::sqrt((float)n * 2.f));
        specs.push_back(makeWorld(side, side, -5.f, -5.f, true));
        scatter(specs.back(), rng, n, 0.2f, 0.35f);
    }
    Bench b(0.05f, 1100, specs);
    if (kind == 4) {
        Manager::Config cfg {};
        cfg.dt = 0.05f;
        cfg.maxRobots = 1100;
        cfg.gpu = opt.gpu;
        b.twin.reset(new Manager(cfg, specs));
    }
    long special = 0;  // how often the case came up
    const int steps = std::min(opt.steps, 150);
    for (int step = 0; step < steps && !b.failed(); step++) {
        auto some = [&](float p, int mode, auto f) {
            for (int w = 0; w < b.worlds(); w++) {
                for (int r = 0; r < b.count(w); r++) {
                    if (b.robot(w, r).hostMode == mode && rng.chance(p)) f(w, r);
                }
            }
        };
        auto command = [&](int w, int r) { randomCommand(b, w, r, rng, 0.f); };
        some(step ? 0.05f : 1.f, kModeWaypoint, command);
        if (kind == 1) {
            some(0.1f, kModeVelocity, [&](int w, int r) { b.setMode(w, r, kModeWaypoint); command(w, r); });
            b.setVelocities(randomVelocities(b, rng));
            some(0.1f, kModeWaypoint, [&](int w, int r) {
                b.setMode(w, r, kModeVelocity);
                if (rng.chance(0.5f)) command(w, r);
                special++;
            });
        } else if (kind == 2) {
            std::vector<std::pair<int, int>> changed;
            some(0.1f, kModeWaypoint, [&](int w, int r) { b.setMode(w, r, kModeVelocity); changed.push_back({ w, r }); });
            b.setVelocities(randomVelocities(b, rng));
            for (auto [w, r] : changed) {
                b.setMode(w, r, kModeWaypoint);
                special += b.robot(w, r).next < b.robot(w, r).count;
            }
        } else if (kind == 3) {
            some(0.1f, kModeVelocity, [&](int w, int r) { b.setMode(w, r, kModeWaypoint); });
            std::vector<std::pair<int, int>> changed;
            some(0.1f, kModeWaypoint, [&](int w, int r) { command(w, r); changed.push_back({ w, r }); });
            b.setVelocities(randomVelocities(b, rng));
            for (auto [w, r] : changed) { b.setMode(w, r, kModeVelocity); special++; }
        } else {
            some(step ? 0.02f : 0.6f, kModeWaypoint, [&](int w, int r) { b.setMode(w, r, kModeVelocity); });
            some(0.02f, kModeVelocity, [&](int w, int r) { b.setMode(w, r, kModeWaypoint); command(w, r); });
            b.setVelocities(randomVelocities(b, rng));
            // Read only every third time, so that the GPU version has not copied the states yet.
            if (step % 3 == 2) { b.compareTwin("read after new commands,", 1); special++; }
            if (!b.failed()) b.twin->step();
        }
        if (!b.failed()) b.step();
    }
    if (kind == 4 && !b.failed()) b.compareTwin("at the end, after", 1);
    if (opt.steps >= 300 && !b.failed() && special < (kind == 4 ? 40 : 1000)) b.difference = "weak test: the case came up too rarely";
    finishScenario(name, b, { .contacts = 200 });
}
void batchCase1(Rng &rng) { playBatchCase("batch_then_mode", 1, rng); }
void batchCase2(Rng &rng) { playBatchCase("mode_batch_back", 2, rng); }
void batchCase3(Rng &rng) { playBatchCase("path_batch_mode", 3, rng); }
void batchCase4(Rng &rng) { playBatchCase("batch_late_read", 4, rng); }

/// Does this call stop the program, as documented? Runs it in a copy of the process.
template <typename F>
bool stopsProgram(F call)
{
#ifdef _WIN32
    (void)call;
    return true;
#else
    fflush(stdout);
    pid_t pid = fork();
    if (pid == 0) {
        alarm(20);
        call();
        _exit(0);
    }
    int status = 0;
    return pid > 0 && waitpid(pid, &status, 0) == pid && WIFEXITED(status) && WEXITSTATUS(status) == 1;
#endif
}

/// GPU-only calls: refused by the CPU version. With the GPU only the pointers are checked here.
void gpuCalls(Rng &)
{
    std::vector<WorldSpec> specs(1, makeWorld(10, 10, 0.f, 0.f, true));
    specs[0].spawns.push_back(robot(5.f, 5.f, 0.f, 0.3f));
    Manager::Config cfg {};
    cfg.dt = 0.05f;
    cfg.maxRobots = 4;
    cfg.gpu = opt.gpu;
    Manager m(cfg, specs);
    GpuArrays a = m.gpuArrays();
    const char *bad = nullptr;
    if (opt.gpu) {
        if (!a.velocities || !a.positions || !a.motion || !a.flags) bad = "gpuArrays() has a null pointer";
    } else {
        if (a.velocities || a.positions || a.motion || a.flags || a.stream) bad = "gpuArrays() is not all null";
        if (!stopsProgram([&] { m.stepOnGpu(1); })) bad = "stepOnGpu() was not refused";
        if (!stopsProgram([&] { m.setVelocities({ { 1.f, 1.f } }); })) bad = "setVelocities() took a list of the wrong size";
    }
    m.sync();
    printf("%s %-16s %s%s\n", bad ? "FAIL" : "PASS", "gpu_calls",
           opt.gpu ? "gpuArrays() pointers" : "GPU calls are refused by the CPU version", bad ? (std::string(" -- ") + bad).c_str() : "");
    if (bad) failures++;
}

struct Scenario {
    const char *name;
    void (*run)(Rng &);
};
const Scenario kScenarios[] = {
    { "wall_function", wallFunction }, { "crowd", crowd }, { "mixed_radii", mixedRadii },
    { "big_later", bigRobotLater }, { "cell_borders", cellBorders }, { "map_edges", mapEdges },
    { "walls", walls }, { "modes", modes }, { "waypoints", waypoints }, { "add_robots", addRobots },
    { "mixed_worlds", mixedWorlds }, { "idle_worlds", idleWorlds }, { "all_empty", allEmpty },
    { "one_robot", oneRobot }, { "special_starts", specialStarts }, { "many_worlds", manyWorlds },
    { "big_worlds", bigWorlds }, { "grow_worlds", growWorlds }, { "multi_step", multiStep },
    { "velocities_few", velocitiesFew }, { "velocities_many", velocitiesMany },
    { "velocities_order", velocitiesOrder }, { "velocities_mixed", velocitiesMixed },
    { "gpu_calls", gpuCalls }, { "batch_then_mode", batchCase1 }, { "mode_batch_back", batchCase2 },
    { "path_batch_mode", batchCase3 }, { "batch_late_read", batchCase4 },
};

}

/// Run every scenario. Returns 0 only if all of them pass.
int main(int argc, char **argv)
{
    for (int i = 1; i < argc; i++) {
        std::string a = argv[i];
        bool more = i + 1 < argc;
        if (a == "--gpu") opt.gpu = true;
        else if (a == "--tolerant") opt.tolerant = true;
        else if (a == "--worlds" && more) opt.worlds = atoi(argv[++i]);
        else if (a == "--steps" && more) opt.steps = atoi(argv[++i]);
        else if (a == "--seed" && more) opt.seed = strtoull(argv[++i], nullptr, 10);
        else if (a == "--only" && more) opt.only = argv[++i];
        else {
            printf("usage: %s [--gpu] [--worlds N] [--steps N] [--seed N] [--tolerant] [--only NAME]\n", argv[0]);
            return 1;
        }
    }
    if (opt.worlds < 1 || opt.steps < 1) {
        printf("--worlds and --steps must be at least 1\n");
        return 1;
    }
    if (opt.gpu && !Manager::gpuSupported()) {
        printf("this build has no GPU support\n");
        return 1;
    }
    printf("backend %s, seed %llu, %s\n", opt.gpu ? "GPU" : "CPU", (unsigned long long)opt.seed,
           opt.gpu || opt.tolerant ? "one step at a time with small tolerances" : "exact comparison");

    int ran = 0;
    uint64_t id = 0;
    for (const Scenario &s : kScenarios) {
        id++;
        if (!wanted(s.name)) continue;
        // Own seed per scenario, so --only gives the same scenario as a full run.
        Rng rng(opt.seed * 1000 + id);
        s.run(rng);
        ran++;
    }
    if (ran == 0) {
        printf("no scenario matches --only %s\n", opt.only.c_str());
        return 1;
    }
    printf("%d of %d scenarios failed\n", failures, ran);
    return failures ? 1 : 0;
}
