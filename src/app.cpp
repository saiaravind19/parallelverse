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
 * - HeatMap (heat_map.hpp): where the robots spend their time
 * - ParcelCounter (parcel_counter.hpp): who carries a parcel, and how many were delivered
 * - FloorPlan (floor_plan.hpp): what the cells are for: bins, queues, feeders
 * - Window, MapView, HeatView, floor_view.hpp: what is on the screen
 * - App (here): connects them, once per frame
 *
 * Everything runs on one thread. Each frame: answer one control-mode
 * request, run the steps owed by `elapsed * speed / dt` (as many as fit), and
 * draw. Before each step every waiting command is carried out, after it one
 * WorldState per world is published.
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
#include "heat_map.hpp"
#include "heat_view.hpp"
#include "map_view.hpp"
#include "mgr.hpp"
#include "parcel_counter.hpp"
#include "window.hpp"

using namespace sim2d;

namespace {

constexpr float kMostSpeed = 20.f;        ///< end of the speed slider, times real time
constexpr double kStepTime = 0.025;       ///< s of real time per frame for steps. More: faster at high speed, but fewer pictures
constexpr uint64_t kAhead = 2;            ///< steps a world may be ahead of a planner that says which states it has answered
constexpr double kNoAnswer = 1.0;         ///< s of real time without an answer after which the planner counts as gone
constexpr float kShowSpeed = 0.9f;        ///< show the real speed if it is below this share of the wanted one
constexpr uint64_t kReportEvery = 100;    ///< print one of so many rejected commands

/// The command line.
struct Options {
    std::string scene = "scenes/demo.json";
    int robots = -1;       ///< -1 = as in the scene
    int maxRobots = 0;     ///< 0 = every movable cell
    bool gpu = false;
};

/// What the window keeps about one world.
struct WorldDesk {
    std::string name;                       ///< title of the tab
    const MapGrid *map;                     ///< walls
    const FloorPlan *plan;                  ///< what the cells are for
    std::vector<std::vector<Vec2>> paths;   ///< waypoints per robot, for drawing
    HeatMap heat;                           ///< where the robots spend their time
    ParcelCounter parcels;                  ///< parcels carried and delivered
    MapView view;                           ///< zoom and pan
    bool answers = false;                   ///< a planner says which states it has answered, so the world waits for it
    uint64_t answered = 0;                  ///< step of the last state it has answered
    bool planned = false;                   ///< a planner placed robots here, so it chooses where new ones start
    int wanted = 0;                         ///< robots asked for in the window that the planner has not placed yet
};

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
    void spawn(const Command &cmd);
    int addRobots(uint32_t world, const std::vector<Sim::RobotSpawn> &list, int wanted);
    void askForRobots(uint32_t world, int count);
    std::string whyNotMore(uint32_t world) const;
    void reject(const char *what, uint32_t robot, const std::string &why);
    void stepWorlds();
    void step();
    bool waitForPlanners();
    void look(WorldDesk &desk, uint32_t world);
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
    HeatView heatView_;
    bool showPaths_ = true;          ///< draw the waypoints of the robots

    bool playing_ = true;
    float speed_ = 1.f;              ///< times real time
    float owed_ = 0.f;               ///< simulated time not stepped yet, s
    double last_ = 0;                ///< real time of the last frame, s
    double lastAnswer_ = 0;          ///< real time when no planner was behind, s
    double paceTime_ = 0;            ///< real time when realSpeed_ was last measured, s
    uint64_t paceStep_ = 0;          ///< and the step then
    float realSpeed_ = 1.f;          ///< times real time, as measured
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
                           HeatMap(map.width, map.height), ParcelCounter(worlds[w].plan, map.width), {} });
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
        if (mgr_.setWaypoints(cmd.world, cmd.robot, cmd.pts, why)) {
            desk.paths[cmd.robot] = cmd.pts;
        } else {
            reject("path", cmd.robot, why);
        }
        break;
    case Command::Velocity:
        if (!mgr_.setVelocity(cmd.world, cmd.robot, cmd.linear, cmd.angular, why)) reject("velocity", cmd.robot, why);
        break;
    case Command::Spawn:
        spawn(cmd);
        break;
    case Command::Answered:
        desk.answers = true;
        desk.answered = std::max(desk.answered, cmd.seq);
        break;
    }
}

void App::reject(const char *what, uint32_t robot, const std::string &why)
{
    if (rejected_++ % kReportEvery == 0) fprintf(stderr, "ignored %s for robot %u: %s\n", what, robot, why.c_str());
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
    desks_[cmd.world].planned = true;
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

// Steps at real time * speed, or as fast as the computer and the planners can.
void App::stepWorlds()
{
    const double now = window_.seconds();
    owed_ += (float)(now - last_) * speed_;
    last_ = now;
    if (!playing_) owed_ = 0.f;
    readCommands();
    while (owed_ >= dt_ && window_.seconds() - now < kStepTime) {
        if (!waitForPlanners()) continue;
        step();
        owed_ -= dt_;
        readCommands();
    }
    owed_ = std::min(owed_, dt_);   // what did not fit is dropped, or it would pile up
    if (now - paceTime_ < 1) return;
    realSpeed_ = (float)((double)(step_ - paceStep_) * dt_ / (now - paceTime_));
    paceTime_ = now;
    paceStep_ = step_;
}

// Commands that come too late in simulated time let robots touch. So a world does not run away from a planner that says
// which states it has answered. False if one is still behind.
bool App::waitForPlanners()
{
    const auto behind = [this](const WorldDesk &d) { return d.answers && step_ >= d.answered + kAhead; };
    if (std::none_of(desks_.begin(), desks_.end(), behind)) {
        lastAnswer_ = window_.seconds();
        return true;
    }
    if (window_.seconds() - lastAnswer_ > kNoAnswer) {
        for (WorldDesk &d : desks_) if (behind(d)) d.answers = false;   // until it answers again
        return true;
    }
    bridge_.waitForCommand(1);
    readCommands();
    return false;
}

void App::step()
{
    mgr_.step();
    step_++;
    for (uint32_t w = 0; w < desks_.size(); w++) {
        bridge_.publish(mgr_, w, (uint32_t)mgr_.robotCount(w), (uint32_t)desks_[w].wanted, step_, dt_);
        if (desks_[w].heat.due(simTime())) look(desks_[w], w);
    }
}

void App::look(WorldDesk &desk, uint32_t world)
{
    std::vector<HeatMap::Point> robots((size_t)mgr_.robotCount(world));
    std::vector<ParcelCounter::Robot> moving(robots.size());
    for (uint32_t r = 0; r < robots.size(); r++) {
        const RobotState s = mgr_.robotState(world, r);
        robots[r] = { s.x, s.y };
        moving[r] = { s.x, s.y, s.v };
    }
    desk.heat.look(simTime(), robots);
    desk.parcels.look(simTime(), moving);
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
    if (playing_ && realSpeed_ < kShowSpeed * speed_) ImGui::Text("Running at %.1fx", realSpeed_);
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
    if (desk.parcels.useful()) {
        ImGui::Text("Parcels: %lld   Per hour: %.0f", (long long)desk.parcels.total(), desk.parcels.perHour());
    }
    ImGui::Separator();

    if (ImGui::Button("Zoom +")) desk.view.zoomBy(1.25f);
    ImGui::SameLine();
    if (ImGui::Button("Zoom -")) desk.view.zoomBy(1 / 1.25f);
    ImGui::SameLine();
    if (ImGui::Button("Fit")) desk.view.fit();
    ImGui::Separator();

    floorLegend(*desk.plan);
    ImGui::Separator();

    if (ImGui::Button(showPaths_ ? "Hide paths" : "Show paths")) showPaths_ = !showPaths_;
    heatView_.controls(desk.heat);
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
            const std::string title = desks_[w].name + "###world" + std::to_string(w);
            if (ImGui::BeginTabItem(title.c_str())) {
                shown_ = w;
                ImGui::EndTabItem();
            }
        }
        ImGui::EndTabBar();
    }
    WorldDesk &desk = desks_[shown_];
    desk.view.draw({ mgr_, shown_, *desk.map, *desk.plan, desk.paths, showPaths_, desk.heat, heatView_, desk.parcels });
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
