/**
 * @file app.cpp
 * @brief `parallelverse`: the batch sim with a top-down window and ZeroMQ channels.
 *
 * @code{.unparsed}
 * Usage: parallelverse [scene.json] [--robots N] [--max-robots M] [--gpu]
 *   --robots N      start every world with N automatically placed robots
 *   --max-robots M  robot slots per world (default: every movable cell)
 *   --gpu           run the simulation on the NVIDIA GPU
 * @endcode
 *
 * Who does what:
 * - Bridge (bridge.hpp): messages from and to planners
 * - Manager (mgr.hpp): the simulation
 * - FloorWatch (floor_watch.hpp): heat map, held-up robots, deadlocks
 * - FloorPlan (floor_plan.hpp): what the cells are for: bins, queues, feeders
 * - Window, MapView, WatchView, floor_view.hpp: what is on the screen
 * - App (here): connects them, once per frame
 *
 * Everything runs on one thread. Each frame: answer one control-mode
 * request, carry out every waiting command, run the steps owed by
 * `elapsed * speed / dt`, publish one WorldState per world after each step,
 * and draw.
 *
 * @see docs/architecture.md, sections 2 and 3
 * @see docs/communication.md
 */
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include <imgui.h>

#include "bridge.hpp"
#include "config.hpp"
#include "floor_watch.hpp"
#include "map_view.hpp"
#include "mgr.hpp"
#include "watch_view.hpp"
#include "window.hpp"

using namespace sim2d;

namespace {

constexpr float kAtGoal = 0.5f;           ///< a robot this near its goal (m) has arrived
constexpr float kMostSpeed = 5.f;         ///< end of the speed slider, times real time
constexpr uint64_t kReportEvery = 100;    ///< print one of so many rejected commands

/// The command line.
struct Options {
    std::string scene = "scenes/demo.json";
    int robots = -1;       ///< -1 = as in the scene
    int maxRobots = 0;     ///< 0 = every movable cell
    bool gpu = false;
};

/// What a planner told about one robot's task, for the deadlock view.
struct RobotTask {
    bool told = false;       ///< a planner sent RobotGoal for this robot
    bool hasGoal = false;    ///< it has a goal (only if told)
    float goalX = 0;         ///< m
    float goalY = 0;         ///< m
    int32_t waitsFor = -1;   ///< robot that has to drive on first; -1 = none
    float linear = 0;        ///< last speed command, m/s
    float angular = 0;       ///< last speed command, rad/s
};

/// What the window keeps about one world.
struct WorldDesk {
    std::string name;                       ///< title of the tab
    const MapGrid *map;                     ///< walls
    const FloorPlan *plan;                  ///< what the cells are for
    std::vector<std::vector<Vec2>> paths;   ///< waypoints per robot, for drawing
    std::vector<RobotTask> tasks;           ///< per robot
    std::vector<uint8_t> parcels;           ///< per robot: 1 = it carries one, as told by a planner
    std::vector<WatchedRobot> robots;       ///< as `watch` last saw them
    bool planned = false;                   ///< a planner told goals here, so it chooses where new robots start
    int wanted = 0;                         ///< robots asked for in the window that the planner has not placed yet
    FloorWatch watch;                       ///< heat map and deadlocks
    MapView view;                           ///< zoom and pan
};

/**
 * @brief What FloorWatch needs to know about one robot.
 *
 * Does the robot want to drive? If a planner sent its goal, that decides.
 * Otherwise the unfinished path or the last speed command does.
 */
WatchedRobot watched(const RobotState &s, const std::vector<Vec2> &path, const RobotTask &task)
{
    WatchedRobot w;
    w.x = s.x;
    w.y = s.y;
    w.theta = s.theta;
    if (s.mode == kModeVelocity) {
        w.wants = task.linear != 0 || task.angular != 0;
        w.dirX = std::cos(s.theta) * task.linear;
        w.dirY = std::sin(s.theta) * task.linear;
    } else if (s.next < s.count && s.next < path.size()) {
        w.wants = true;
        w.dirX = path[s.next].x - s.x;
        w.dirY = path[s.next].y - s.y;
    }
    if (task.told) {
        w.wants = task.hasGoal && std::hypot(task.goalX - s.x, task.goalY - s.y) > kAtGoal;
        w.waitsFor = task.waitsFor;
    }
    return w;
}

/// The running program: connects the simulation, the messages and the window.
class App {
public:
    /// `worlds` and `names` have one entry per world and must outlive the App.
    App(Manager &mgr, const std::vector<WorldSpec> &worlds, const std::vector<std::string> &names, float dt);

    /// Open the ports and the window. False (with a message on stderr) if that fails.
    bool open();

    /// Run until the window is closed.
    void run();

private:
    void readCommands();
    void carryOut(const Command &cmd);
    void setGoal(const Command &cmd);
    void spawn(const Command &cmd);
    int addRobots(uint32_t world, const std::vector<Sim::RobotSpawn> &list, int wanted);
    void askForRobots(uint32_t world, int count);
    std::string whyNotMore(uint32_t world) const;
    void reject(const char *what, uint32_t robot, const std::string &why);
    void stepWorlds();
    void watchWorld(uint32_t world);
    double simTime() const { return (double)step_ * dt_; }  ///< s
    void drawControls();
    void drawMap();
    int room(uint32_t world) const { return std::min(mgr_.maxRobots(), mgr_.movableCells(world)); }

    Manager &mgr_;
    const std::vector<std::string> &names_;
    const float dt_;                 ///< s per step
    std::vector<WorldDesk> desks_;   ///< one per world
    Bridge bridge_;
    Window window_;
    WatchView watchView_;

    bool playing_ = true;
    float speed_ = 1.f;              ///< times real time
    float owed_ = 0.f;               ///< simulated time not stepped yet, s
    double last_ = 0;                ///< real time of the last frame, s
    uint64_t step_ = 0;              ///< steps so far
    uint64_t rejected_ = 0;          ///< commands rejected so far
    uint32_t shown_ = 0;             ///< world whose tab is open
    int addCount_ = 10;              ///< field beside "Add robots"
};

App::App(Manager &mgr, const std::vector<WorldSpec> &worlds, const std::vector<std::string> &names, float dt)
    : mgr_(mgr), names_(names), dt_(dt)
{
    const size_t slots = (size_t)mgr.maxRobots();
    for (size_t w = 0; w < worlds.size(); w++) {
        const MapGrid &map = worlds[w].map;
        desks_.push_back({ names[w], &map, &worlds[w].plan, std::vector<std::vector<Vec2>>(slots),
                           std::vector<RobotTask>(slots), std::vector<uint8_t>(slots), {}, false, 0, FloorWatch(map.width, map.height), {} });
    }
}

bool App::open()
{
    if (!bridge_.open()) {
        fprintf(stderr, "could not bind ZeroMQ ports 5555/5556/5557\n");
        return false;
    }
    return window_.open("parallelverse");
}

void App::run()
{
    last_ = window_.seconds();
    while (!window_.closed()) {
        window_.pollInput();
        bridge_.serveControlMode(mgr_, names_);
        readCommands();
        stepWorlds();
        window_.beginFrame();
        drawControls();
        drawMap();
        window_.endFrame();
    }
}

// ---- Commands ----

void App::readCommands()
{
    Command cmd;
    for (int got = bridge_.poll(cmd); got != 0; got = bridge_.poll(cmd)) {
        if (got > 0 && cmd.world < desks_.size()) carryOut(cmd);
    }
}

void App::carryOut(const Command &cmd)
{
    WorldDesk &desk = desks_[cmd.world];
    std::string why;
    switch (cmd.kind) {
    case Command::Path:
        if (mgr_.setWaypoints(cmd.world, cmd.robot, cmd.pts, why)) desk.paths[cmd.robot] = cmd.pts;
        else reject("path", cmd.robot, why);
        break;
    case Command::Velocity:
        if (mgr_.setVelocity(cmd.world, cmd.robot, cmd.linear, cmd.angular, why)) {
            desk.tasks[cmd.robot].linear = cmd.linear;
            desk.tasks[cmd.robot].angular = cmd.angular;
        } else {
            reject("velocity", cmd.robot, why);
        }
        break;
    case Command::Goal:
        setGoal(cmd);
        break;
    case Command::Spawn:
        spawn(cmd);
        break;
    }
}

void App::reject(const char *what, uint32_t robot, const std::string &why)
{
    if (rejected_++ % kReportEvery == 0) fprintf(stderr, "ignored %s for robot %u: %s\n", what, robot, why.c_str());
}

void App::setGoal(const Command &cmd)
{
    if ((int64_t)cmd.robot >= mgr_.robotCount(cmd.world)) return;
    RobotTask &task = desks_[cmd.world].tasks[cmd.robot];
    task.told = true;
    desks_[cmd.world].planned = true;
    task.hasGoal = cmd.hasPose;
    task.goalX = cmd.x;
    task.goalY = cmd.y;
    task.waitsFor = cmd.waitsFor;
    desks_[cmd.world].parcels[cmd.robot] = cmd.parcel;
}

void App::spawn(const Command &cmd)
{
    const RobotDefaults d;
    if (!cmd.hasPose) {
        if (cmd.count > 0) addRobots(cmd.world, mgr_.autoPlace(cmd.world, (int)cmd.count, d), (int)cmd.count);
        return;
    }
    Sim::RobotSpawn one {};
    one.x = cmd.x;
    one.y = cmd.y;
    one.theta = cmd.theta;
    one.radius = cmd.radius > 0 ? cmd.radius : d.radius;
    one.vMax = cmd.vmax > 0 ? cmd.vmax : d.vMax;
    one.aMax = cmd.amax > 0 ? cmd.amax : d.aMax;
    one.omegaMax = cmd.omegamax > 0 ? cmd.omegamax : d.omegaMax;
    one.active = 1;
    if (addRobots(cmd.world, { one }, 1) == 0) return;
    int &wanted = desks_[cmd.world].wanted;
    if (wanted > 0) wanted--;
    std::string why;
    const uint32_t id = (uint32_t)mgr_.robotCount(cmd.world) - 1;
    if (cmd.speeds) mgr_.setControlMode(cmd.world, id, kModeVelocity, why);
}

// The button. Cells that look free may be promised to other robots, and only the planner knows that.
// So a planner is asked to place the new robots itself (WorldState.robots_wanted).
void App::askForRobots(uint32_t world, int count)
{
    WorldDesk &desk = desks_[world];
    if (desk.planned) desk.wanted = std::min(desk.wanted + count, room(world) - mgr_.robotCount(world));
    else addRobots(world, mgr_.autoPlace(world, count, RobotDefaults {}), count);
}

// Says on stderr how many fitted, and returns it.
int App::addRobots(uint32_t world, const std::vector<Sim::RobotSpawn> &list, int wanted)
{
    std::string why;
    int added = 0;
    for (const Sim::RobotSpawn &one : list) {
        const int id = mgr_.addRobot(world, one, why);
        if (id < 0) break;
        desks_[world].paths[(size_t)id].clear();
        desks_[world].tasks[(size_t)id] = RobotTask {};
        desks_[world].parcels[(size_t)id] = 0;
        added++;
    }
    if (added == wanted) {
        fprintf(stderr, "Added %d robot(s) to %s\n", added, names_[world].c_str());
    } else {
        fprintf(stderr, "Added %d of %d: %s\n", added, wanted, (why.empty() ? whyNotMore(world) : why).c_str());
    }
    return added;
}

std::string App::whyNotMore(uint32_t world) const
{
    if (mgr_.robotCount(world) >= mgr_.movableCells(world)) {
        return "no free cell: layout has " + std::to_string(mgr_.movableCells(world)) + " movable cells";
    }
    if (mgr_.robotCount(world) >= mgr_.maxRobots()) return "world is full; relaunch with a larger --max-robots";
    return "no free cell left";
}

// ---- Simulation ----

// Steps at real time * speed, and publishes the state after each step.
void App::stepWorlds()
{
    const double now = window_.seconds();
    owed_ += (float)(now - last_) * speed_;
    last_ = now;
    if (!playing_) owed_ = 0.f;
    while (owed_ >= dt_) {
        mgr_.step();
        owed_ -= dt_;
        step_++;
        for (uint32_t w = 0; w < desks_.size(); w++) {
            bridge_.publish(mgr_, w, (uint32_t)mgr_.robotCount(w), (uint32_t)desks_[w].wanted, step_, dt_);
            if (desks_[w].watch.due(simTime())) watchWorld(w);
        }
    }
}

void App::watchWorld(uint32_t world)
{
    WorldDesk &desk = desks_[world];
    desk.robots.resize((size_t)mgr_.robotCount(world));
    for (uint32_t r = 0; r < desk.robots.size(); r++) {
        desk.robots[r] = watched(mgr_.robotState(world, r), desk.paths[r], desk.tasks[r]);
    }
    desk.watch.look(simTime(), desk.robots);
}

// ---- Window ----

void App::drawControls()
{
    WorldDesk &desk = desks_[shown_];
    ImGui::SetNextWindowPos(ImVec2(10, 10), ImGuiCond_Once);
    ImGui::SetNextWindowSize(ImVec2(280, 460), ImGuiCond_Once);
    ImGui::Begin("Controls");
    ImGui::Checkbox("Playing", &playing_);
    ImGui::SliderFloat("Speed", &speed_, 0.1f, kMostSpeed, "%.1fx");
    ImGui::Text("Robots: %d / %d", mgr_.robotCount(shown_), room(shown_));
    if (desk.wanted > 0) {
        ImGui::SameLine();
        ImGui::Text("(+%d)", desk.wanted);
    }
    ImGui::SetNextItemWidth(100.f);
    ImGui::InputInt("##add", &addCount_);
    addCount_ = std::max(addCount_, 1);
    ImGui::SameLine();
    if (ImGui::Button("Add robots")) askForRobots(shown_, addCount_);
    ImGui::Separator();

    if (ImGui::Button("Zoom +")) desk.view.zoomBy(1.25f);
    ImGui::SameLine();
    if (ImGui::Button("Zoom -")) desk.view.zoomBy(1 / 1.25f);
    ImGui::SameLine();
    if (ImGui::Button("Fit")) desk.view.fit();
    ImGui::Separator();

    floorLegend(*desk.plan);
    ImGui::Separator();

    const int32_t robot = watchView_.controls(desk.watch, simTime());
    if (robot >= 0 && robot < mgr_.robotCount(shown_)) {
        const RobotState s = mgr_.robotState(shown_, (uint32_t)robot);
        desk.view.show(s.x, s.y);
    }
    ImGui::End();
}

// The map fills the rest of the window, so it grows with resize and full screen.
void App::drawMap()
{
    const ImVec2 screen = ImGui::GetIO().DisplaySize;
    ImGui::SetNextWindowPos(ImVec2(300, 10), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(std::max(200.f, screen.x - 310.f), std::max(200.f, screen.y - 20.f)),
                             ImGuiCond_Always);
    ImGui::Begin("Map", nullptr, ImGuiWindowFlags_NoCollapse);
    if (ImGui::BeginTabBar("worlds")) {
        for (uint32_t w = 0; w < desks_.size(); w++) {
            // The tab says so if its world has a deadlock. The part after ### keeps it the same tab.
            const std::string title = desks_[w].name + (desks_[w].watch.deadlocks().empty() ? "" : " (deadlock)") +
                                      "###world" + std::to_string(w);
            if (ImGui::BeginTabItem(title.c_str())) {
                shown_ = w;
                ImGui::EndTabItem();
            }
        }
        ImGui::EndTabBar();
    }
    WorldDesk &desk = desks_[shown_];
    desk.view.draw({ mgr_, shown_, *desk.map, *desk.plan, desk.paths, desk.parcels, desk.watch,
                     desk.robots, watchView_ });
    ImGui::End();
}

/// Read the command line. False if it cannot be understood.
bool readOptions(int argc, char **argv, Options &o)
{
    for (int i = 1; i < argc; i++) {
        const std::string a = argv[i];
        if (a == "--robots" && i + 1 < argc) o.robots = std::atoi(argv[++i]);
        else if (a == "--max-robots" && i + 1 < argc) o.maxRobots = std::atoi(argv[++i]);
        else if (a == "--gpu") o.gpu = true;
        else if (!a.empty() && a[0] != '-') o.scene = a;
        else return false;
    }
    return true;
}

} // namespace

/// Read the options, load the scene, build the Manager and run the App.
int main(int argc, char **argv)
{
    Options options;
    if (!readOptions(argc, argv, options)) {
        fprintf(stderr, "usage: %s [scene.json] [--robots N] [--max-robots M] [--gpu]\n", argv[0]);
        return 1;
    }
    if (options.gpu && !Manager::gpuSupported()) {
        fprintf(stderr, "this build has no GPU support (see docs/gpu.md)\n");
        return 1;
    }

    float dt = 0.04f;
    std::vector<WorldSpec> worlds;
    std::vector<std::string> names;
    std::string err;
    if (!loadScene(options.scene, dt, worlds, names, err, options.robots)) {
        fprintf(stderr, "scene error: %s\n", err.c_str());
        return 1;
    }

    // Slots: --max-robots, else every movable cell (never above the movable cells).
    Manager mgr({ .dt = dt, .maxRobots = options.maxRobots, .gpu = options.gpu }, worlds);
    printf("%zu world(s), room for %d robots per world (--max-robots to change)\n", worlds.size(), mgr.maxRobots());
    if (options.maxRobots > mgr.maxRobots()) {
        printf("note: --max-robots %d lowered to %d, the most movable cells in any world\n",
               options.maxRobots, mgr.maxRobots());
    }

    App app(mgr, worlds, names, dt);
    if (!app.open()) return 1;
    app.run();
    return 0;
}
