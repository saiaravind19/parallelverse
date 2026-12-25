# Design decisions

This page records the decisions behind `multi_world_sim` (the `parallelverse`
simulator): what was chosen, why, and what it costs. Each entry names the code
that implements it, so you can check that the entry still matches the code.

To see how the parts fit together at run time, read
[Architecture, flow and sequences](architecture.md).

Each entry has this shape:

- **Decision**: what the code does.
- **Why**: the problem it solves.
- **Consequences**: what you gain, what you give up, and what to watch for.
- **Where**: files and symbols.

When you change a decision, edit its entry (or add a new one that replaces
it) in the same commit as the code.

---

## Contents

| # | Decision | Area |
|---|---|---|
| D1 | [Madrona ECS with the CPU executor](#d1) | engine |
| D2 | [One world per layout, all worlds in one process](#d2) | engine |
| D3 | [A fixed number of robot slots per world, chosen at launch](#d3) | memory |
| D4 | [Waypoint and map-size limits are build settings](#d4) | memory |
| D5 | [The host and the sim exchange data only through shared arrays](#d5) | host/sim |
| D6 | [Commands are applied when their sequence number changes](#d6) | host/sim |
| D7 | [The host keeps a shadow copy of per-slot state](#d7) | host/sim |
| D8 | [Robots are circular, with differential-drive kinematics](#d8) | motion |
| D9 | [Waypoint mode uses a trapezoidal speed profile and turns in place first](#d9) | motion |
| D10 | [Each robot is in exactly one control mode](#d10) | motion |
| D11 | [Collisions stop the robot and stay latched until the next command](#d11) | collision |
| D12 | [Robot-robot detection searches a grid of nearby robots](#d12) | collision |
| D13 | [Layouts are CSV files with 1 m cells; empty cells are walls](#d13) | maps |
| D14 | [Arrow rules choose spawn cells and capacity, not motion](#d14) | maps |
| D15 | [Automatic placement prefers lane cells and keeps robots spread out](#d15) | maps |
| D16 | [ZeroMQ transport with ROS-like topic and message names](#d16) | comms |
| D17 | [Messages are protobuf, encoded with vendored nanopb](#d17) | comms |
| D18 | [The control mode is changed through a request/reply service](#d18) | comms |
| D19 | [Steps run at real time × speed in one loop with the GUI](#d19) | app |
| D20 | [State is published after every step, for every world](#d20) | app |
| D21 | [No C++ exceptions](#d21) | build |
| D22 | [Python tools are managed with uv](#d22) | tooling |
| D23 | [Two namespaces: `sim2d` and `bs2d`](#d23) | code |
| D24 | [The GPU version is plain CUDA, not Madrona's GPU backend](#d24) | engine |

---

<a id="d1"></a>
## D1. Madrona ECS with the CPU executor

**Decision.** The worlds are Madrona ECS worlds, built by
`madrona::TaskGraphExecutor`. `Manager` steps them with its own threads
(`StepPool`), not with Madrona's `run()`.

**Why.** Madrona steps many independent worlds in one batch, spreads them over
threads, and lays out components as flat arrays that the host can read without
copying. The repository started from Madrona's `madrona_escape_room` example,
so its build setup came with it.

Madrona's `run()` is not used for two reasons. It can lose a wake-up of a
worker thread and then wait forever. It also copies every command and state
column in full, on one thread, before and after each step.

**Consequences.**
- The step must be plain functions over components, in a fixed order
  ([D5](#d5)). Containers whose size changes at run time cannot live inside
  the sim.
- Madrona downloads its own clang toolchain and uses its own libc++. This
  caused the protobuf decision ([D17](#d17)).
- Only Madrona's CPU backend is used (`madrona_mw_cpu`). The GPU version does
  not use Madrona ([D24](#d24)).

**Where.** `Manager::TaskGraphT` in `src/mgr.hpp`, `Sim::setupTasks` in
`src/sim.cpp`, and `CMakeLists.txt`, which links `madrona_mw_core` and
`madrona_mw_cpu`.

---

<a id="d2"></a>
## D2. One world per layout, all worlds in one process

**Decision.** Each entry in a scene's `worlds` array becomes one Madrona world
with its own map. World ids are the order of the entries. One `parallelverse`
process runs all of them.

**Why.** It lets you run fleets on different layouts (for example a warehouse
and a sorting floor) side by side, or many copies of one layout, at the cost of
a single step call.

**Consequences.**
- Every world advances together. The `dt` value applies to the whole scene.
- Every world has the same number of robot slots ([D3](#d3)), so a small
  layout in the same scene as a large one wastes slots.
- Clients must use the same scene file as the sim to know which world id is
  which layout.

**Where.** `loadScene` in `src/config.cpp`, and the `Manager` constructor in
`src/mgr.cpp`.

---

<a id="d3"></a>
## D3. A fixed number of robot slots per world, chosen at launch

**Decision.** Every world creates `maxRobots` robot entities when it is
built. Slots that have no robot have `RobotMotion::active = 0`. A robot added
at run time fills the next free slot; no entity is created then. You choose
`maxRobots` with `--max-robots`. If you don't, it is the largest number of
movable cells in any world. It is never lower than the most robots any world
starts with, and never higher than the most movable cells.

**Why.** The command and state arrays are one flat array of
`numWorlds × entitiesPerWorld`. The host indexes it as
`world * maxRobots + robot`, which only works if every world has the same
count and the count never changes. Earlier versions fixed the count at build
time (`SIM2D_MAX_ROBOTS`). It was moved to launch time so that one build
serves any fleet size (commit `79f6002`).

**Consequences.**
- Robot ids are slot indices, so they are stable and never reused. Robots
  cannot be removed.
- Each step runs every system over every slot, including inactive ones. Every
  system returns early when `active == 0`, but a large `--max-robots` still
  costs time. Use `--max-robots` to limit it.
- A world can never hold more robots than its movable cells ([D14](#d14)).

**Where.** The `Sim::Sim` constructor (`src/sim.cpp`), `Manager::Manager`,
`Manager::addRobot`, and `Manager::defaultCapacity` (`src/mgr.cpp`).

---

<a id="d4"></a>
## D4. Waypoint and map-size limits are build settings

**Decision.** `SIM2D_MAX_WAYPOINTS` (default 64) and `SIM2D_MAX_MAP_DIM`
(default 128) are CMake cache variables. They become `limits::maxWaypoints`
and `limits::maxMapDim`.

**Why.** Components must have a fixed size. `Path`, `WaypointCmd` and the
`MapGrid` singleton are fixed arrays sized by these limits.

**Consequences.**
- A longer path is rejected (`Manager::setWaypoints` returns false, and the
  app prints why). A larger map is rejected by `loadScene`.
- Memory per world is about `maxMapDim² bytes` for the map (16 KiB at 128),
  plus `2 × maxWaypoints × 8 bytes` per robot slot for `Path` and
  `WaypointCmd` (1 KiB at 64). Raising either limit costs memory in every slot
  and every world.
- If the macros are missing, `src/types.hpp` stops the build with `#error`,
  so you cannot build without CMake by accident.

**Where.** `CMakeLists.txt`, the `limits` namespace in `src/types.hpp`, and
`loadScene` in `src/config.cpp`.

---

<a id="d5"></a>
## D5. The host and the sim exchange data only through shared arrays

**Decision.** `Manager` owns four arrays: `WaypointCmd`, `ControlCmd` and
`SpawnCmd` (the host writes them) and `RobotState` (the host reads it). The
sim gets pointers to them. There is no other channel into the ECS.

**Why.** Both sides use the same memory, so neither side copies or
serialises anything. The sim keeps its internal components (`RobotPose`,
`RobotMotion`, `Path`) private, so the host cannot break a step in progress.

**Consequences.**
- Writes to command columns are only safe between `Manager::step()` calls.
  `parallelverse` runs everything on one thread, so this holds. A front end
  with several threads must add its own locking.
- `RobotState` is a copy made at the end of each step by `writeState`. Until
  a robot has been stepped once, its slot holds stale data. `Manager` works
  around this with its shadow pose ([D7](#d7)).

**Where.** `Sim::HostArrays` and `Sim::Columns` in `src/sim.hpp`, and
`Manager::Manager`.

---

<a id="d6"></a>
## D6. Commands are applied when their sequence number changes

**Decision.** Each command component has a `seq` field. The host writes the
payload first, then increments `seq`. A system applies the command only when
`cmd.seq` differs from the last sequence it applied (stored in `RobotMotion`
as `cmdSeq`, `ctrlSeq` or `spawnSeq`).

**Why.** The command columns are written by the host whenever it likes, but
read by the sim on every step. Without a marker, the sim could not tell a new
command from the one it already applied. A counter is simpler than a queue or
a flag the sim clears, and the sim never writes back into a host column.

**Consequences.**
- Only the latest command per robot per step is kept. If the host sends two
  paths to one robot between steps, the first is lost. This is intended:
  each new command replaces the last.
- Sending the same velocity again still counts as a new command, so it
  clears a latched stop ([D11](#d11)).
- The order within a step is fixed: spawn, then control mode or velocity, then
  waypoints (see "One simulation step" in the architecture doc).

**Where.** `applySpawn`, `applyControl` and `applyCommand`
in `src/sim.cpp`, and the `*Seq_` vectors in `Manager`.

---

<a id="d7"></a>
## D7. The host keeps a shadow copy of per-slot state

**Decision.** `Manager` keeps host-side vectors for each slot: robot count per
world, movable cells, sequence counters, control mode, spawn pose and the step
at which the robot was spawned.

**Why.** Commands must be checked (does the robot exist, is it in the right
mode, does the new robot overlap another one) before they are written. The
answer must be correct even if no step has run since the last change.
`RobotState` only updates when the sim steps.

**Consequences.**
- `Manager::currentPose` uses the spawn pose until the robot has been stepped
  once (`steps_ > slotStep_`), and the sim's `RobotState` after that. This
  stops two robots spawned in the same frame from being placed on top of each
  other.
- The shadow copy and the sim must agree. Anything that changes a robot's mode
  or existence must go through `Manager`, never straight into the buffers.

**Where.** The private members of `Manager` in `src/mgr.hpp`, and
`Manager::currentPose` and `Manager::occupants` in `src/mgr.cpp`.

---

<a id="d8"></a>
## D8. Robots are circular, with differential-drive kinematics

**Decision.** A robot is a circle (`radius`) with a pose `(x, y, θ)`, a
forward speed `v` and a turn rate `ω`. The limits are `vMax`, `aMax` and
`omegaMax`. Each step integrates with explicit Euler: first θ += ω·dt, then
x += cos θ · v·dt and y += sin θ · v·dt.

**Why.** It is the simplest model that matches a differential-drive AMR at
fleet scale. The collision tests and RVO-style planners can treat robots as
discs.

**Consequences.**
- There is no wheel slip, inertia or lateral motion. Acceleration limits apply
  only to `v`. `ω` changes instantly, up to `omegaMax`.
- Heading is updated before position, so a step moves the robot along the new
  heading.

**Where.** `RobotPose` and `RobotParams` in `src/types.hpp`, and
`drive` in `src/sim.cpp`.

---

<a id="d9"></a>
## D9. Waypoint mode uses a trapezoidal speed profile and turns in place first

**Decision.** In waypoint mode the robot turns toward the current waypoint at
up to `omegaMax`. It only drives while the heading error is at most 0.5 rad.
Its speed follows `bs2d::trapezoidSpeed`: accelerate at `aMax` up to `vMax`,
and slow down so it arrives at speed 0. A waypoint counts as reached within
0.05 m. The robot then stops (`v = 0`) and goes on to the next one.

**Why.** It is predictable and easy to check, and it matches how many AMR
controllers follow a path of straight segments.

**Consequences.**
- The robot stops at every waypoint. Paths with many close waypoints are slow.
  Use velocity mode ([D10](#d10)) if you want smooth tracking.
- The 0.5 rad and 0.05 m thresholds are hard-coded in `drive`.

**Where.** `drive` (waypoint branch) in `src/sim.cpp`, and
`bs2d::trapezoidSpeed` in `src/profile.hpp`.

---

<a id="d10"></a>
## D10. Each robot is in exactly one control mode

**Decision.** A robot is in waypoint mode (the default) or velocity mode.
Commands for the other mode are rejected by `Manager` with a reason. Switching
mode clears the path and sets `v = 0`. In velocity mode, `v` ramps toward the
commanded linear speed at `aMax`, and `ω` is clamped to `omegaMax`.

**Why.** With two sources of motion, it is unclear which one wins. One
explicit mode makes it plain which interface owns a robot. Velocity mode is
there for external planners and controllers (for example the RVO2 fleet
planner in the `sim_test` repo).

**Consequences.**
- A client must switch the mode before it sends velocities. Clients do this
  through the service ([D18](#d18)).
- A velocity stays in effect until the next one. A client that stops sending
  leaves the robot moving. Send zeros to stop.

**Where.** `ControlModeId` and `ControlCmd` in `src/types.hpp`,
`applyControl` and `drive` (velocity branch) in `src/sim.cpp`, and
`Manager::setControlMode` and `Manager::setVelocity`.

---

<a id="d11"></a>
## D11. Collisions stop the robot and stay latched until the next command

**Decision.**
- **Walls.** In `drive`, before moving, the robot checks its next
  position against the map (`circleHitsWall`). If that position would touch a
  wall, it does not move and sets `stopped`.
- **Robots.** After every robot has moved, `findContacts` flags each
  robot whose circle overlaps another robot. `resolveContacts` moves
  flagged robots back to their pose before the step and sets both `stopped`
  and `hitRobot`.
- Both flags stay set until a new command (path, velocity or mode) arrives.

**Why.** A fleet simulator is for testing traffic and planning, not contact
physics. Stopping on contact makes a planning failure easy to see (orange for
walls, red for robots in the GUI) and keeps robots from passing through each
other.

**Consequences.**
- The sim never pushes robots apart. Two stopped robots in contact stay
  stopped until the planner sends one of them a new command that moves it
  away.
- Moving back to the old pose only reverts position. The heading change made
  this step is kept.
- Both robots in a pair revert, even if only one of them moved.

**Where.** `drive`, `findContacts` and `resolveContacts`
in `src/sim.cpp`, `circleHitsWall` in `src/geometry.hpp`, and the tests in
`src/collision_test.cpp`.

---

<a id="d12"></a>
## D12. Robot-robot detection searches a grid of nearby robots

**Decision.** Each step puts the robots of a world into a grid of the map's
1 m cells. A robot is compared only with the robots in cells close enough to
touch it.

**Why.** Comparing every pair costs O(N²) time per world, which was most of
the step with hundreds of robots. With the grid the cost is about O(N). The
result is the same, because the search covers every cell that a touching robot
can be in.

**Consequences.**
- The search distance grows with the largest robot in the world. One very
  large robot makes the search slower for all of them.
- Each pair is tested once, by the robot that comes later in slot order. This
  is safe because one thread steps a whole world.
- The GPU version uses its own grid ([D24](#d24)).

**Where.** `findContacts` and `resolveContacts` in `src/sim.cpp`, and
`sim2d_bench` (`src/bench.cpp`) for measuring.

---

<a id="d13"></a>
## D13. Layouts are CSV files with 1 m cells; empty cells are walls

**Decision.** A layout is a CSV file with one row per line and the top row
first. A tuple like `"(-,v,>,-)"` or `0` is a drivable cell. `1` or an empty
field is a wall. Text outside the grid (legends) is ignored. When the file is
loaded, rows are flipped so that y grows upward. Cells outside the map count
as walls.

**Why.** Layouts are drawn in a spreadsheet. With empty cells as walls, the
border does not have to be drawn. The tuple format holds lane arrows for
future traffic rules ([D14](#d14)). The `0`/`1` format is still accepted for
older maps.

**Consequences.**
- The resolution is fixed at 1 m. The map origin is always `(0, 0)`. The
  `originX` and `originY` fields exist but the loader always sets them to 0.
- An unknown token inside the grid is an error. Outside the grid it is
  ignored.

**Where.** `bs2d::loadMapCSV` in `src/map.cpp`, `docs/layout_rules.md`, and
`sim2d_map_check` (`src/map_check.cpp`).

---

<a id="d14"></a>
## D14. Arrow rules choose spawn cells and capacity, not motion

**Decision.** Arrows in a cell are stored as a bitmask in `WorldSpec::dirs`:
bit 0 is `^`, bit 1 is `v`, bit 2 is `>`, bit 3 is `<`. If a layout has any
arrows, only cells with an arrow are movable cells. The sim's motion systems
do not read the arrows.

**Why.** Robots should start in lanes, facing the way the lane flows. The
number of robots a world can hold should match its lanes. Following the lane
rules is left to the planner (`sim_test` reads the same CSV).

**Consequences.**
- A robot in velocity mode can drive against an arrow. The sim does not
  check it.
- `countMovableCells` caps the robots in each world and the default slot
  count ([D3](#d3)).

**Where.** `WorldSpec::dirs` and `countMovableCells` in `src/world_spec.hpp`
and `src/placement.cpp`, and `bs2d::Map::dirs` in `src/map.hpp`.

---

<a id="d15"></a>
## D15. Automatic placement prefers lane cells and keeps robots spread out

**Decision.** `placeRobots` puts each robot at the centre of a free cell, if
the robot's circle fits there and does not overlap a robot already present.
Cells are taken in this order:

1. With arrows: first lane cells (a single arrow), facing the arrow; then
   cells with several arrows, facing the first one.
2. Without arrows: first cells whose 8 neighbours are all free; then the
   other free cells.

Cells are then thinned so that no two picks are closer than a Chebyshev gap
of 3 cells (then 2, then 1, if there is not enough room). From what is left,
the function takes `count` picks spaced evenly through the list.

**Why.** It gives a clean start without anyone having to write poses: robots
are spread out, face the lane, and are away from walls. It works both for the
scene count (`"robots": 40`) and for robots added at run time.

**Consequences.**
- The result is deterministic: the same layout and count always give the same
  poses. There is no random seed.
- It can return fewer robots than asked. `loadScene` treats that as an error.
  At run time, the app adds as many as fit and reports the shortfall.

**Where.** `placeRobots` in `src/placement.cpp`, and `Manager::autoPlace`.

---

<a id="d16"></a>
## D16. ZeroMQ transport with ROS-like topic and message names

**Decision.** The sim binds three ZeroMQ sockets:

- PUB on port 5555, for state (`/world_<w>/state`);
- SUB on port 5556, for commands (`/cmd_path`, `/cmd_vel`, `/cmd_spawn`);
- REP on port 5557, for the control-mode service.

Each message has two frames: the topic, then the body. Messages copy ROS types
(`Header`, `Pose2D`, `Path`).

**Why.** ZeroMQ needs no broker, works from any language, and lets many
clients connect. The ROS-style names keep a later ROS 2 bridge simple. The
planner core in `sim_test` was written so a ROS 2 front end can sit next to
the ZeroMQ one.

**Consequences.**
- PUB/SUB drops messages when nobody is listening or when a queue fills up.
  Clients must treat state as a stream of the latest values, not as a
  reliable log.
- ZeroMQ matches topics by prefix. Subscribe to the full topic, including the
  `/state` suffix, so that world 1 does not also match world 10.
- Ports are hard-coded. Two sims on one machine conflict.

**Where.** `main`, `pollCommand` and `publishWorldState` in `src/app.cpp`, and
`docs/communication.md`.

---

<a id="d17"></a>
## D17. Messages are protobuf, encoded with vendored nanopb

**Decision.** The wire format is protobuf (`proto/sim2d_msgs.proto`). The sim
uses nanopb, which is plain C and kept in `third_party/nanopb`. Its generated
code is checked in under `gen/`. Python uses the normal protobuf package
(`tools/sim2d_msgs_pb2.py`).

**Why.** The C++ protobuf library did not link with Madrona's own clang and
libc++ toolchain on macOS (commit `90cd79d`). nanopb has no C++ runtime
dependency, so it builds with any toolchain.

**Consequences.**
- Repeated fields (`WorldState.robots`, `Path.poses`) use nanopb callbacks
  (`encodeRobots`, `decodePose`). Strings need a `max_size` in
  `proto/sim2d_msgs.options`.
- After you edit the `.proto` file, run `tools/gen_msgs.sh` and commit both
  generated outputs.
- An incoming message is limited to 64 KiB (the receive buffer in
  `pollCommand`). A `PathCommand` with the most waypoints fits easily.

**Where.** `proto/`, `gen/`, `third_party/nanopb/`, `tools/gen_msgs.sh`, and
the "Adding a new message type" section of `docs/communication.md`.

---

<a id="d18"></a>
## D18. The control mode is changed through a request/reply service

**Decision.** You read or change a robot's control mode with a
`ControlModeRequest` on REQ/REP (port 5557), not with a topic. The world can
be given by name (the tab title) or by index. The reply always contains the
mode after the request.

**Why.** A mode switch must be confirmed before velocities are sent, or they
are rejected. A request/reply call gives that confirmation. Asking with
`CONTROL_MODE_UNSPECIFIED` only reads the mode.

**Consequences.**
- `serveControlMode` always replies, including on errors. A REQ socket that
  never gets an answer blocks for good.
- One request is served per main-loop frame. Switching hundreds of robots
  takes hundreds of frames (about 60 per second with v-sync on).

**Where.** `serveControlMode` in `src/app.cpp`, and
`tools/set_control_mode.py`.

---

<a id="d19"></a>
## D19. Steps run at real time × speed in one loop with the GUI

**Decision.** A single thread runs the whole loop: poll the service, drain
commands, run as many `Manager::step()` calls as the elapsed time owes
(`elapsed × speed / dt`), then draw the GUI. The GUI frame rate is locked to
v-sync (`glfwSwapInterval(1)`).

**Why.** Planners connected over ZeroMQ expect simulated time to move like
real time. One thread means the host never touches the command and state arrays while
a step is running ([D5](#d5)).

**Consequences.**
- The fastest it can run is `speed × real time` (the slider goes up to 5×). If
  the steps owed in a frame take longer than the frame, the time debt keeps
  growing. Use `sim2d_bench`, or a headless front end, for faster runs.
- Commands are taken once per frame (about every 16 ms) and apply to every
  step in that frame.
- Pausing throws away the time debt, so resuming does not jump ahead.

**Where.** The main loop in `src/app.cpp`.

---

<a id="d20"></a>
## D20. State is published after every step, for every world

**Decision.** After each step, one `WorldState` per world is published, with
every robot in it. `header.seq` is the step counter and `header.stamp_ms` is
simulated time.

**Why.** Planners must see every step to react in time, and per world is the
unit clients subscribe to.

**Consequences.**
- The cost of encoding grows with worlds × robots × steps per second. At large
  scale it can take longer than the step itself.
- `finished` is computed on the host as `count > 0 && next >= count`.

**Where.** `publishWorldState` and `encodeRobots` in `src/app.cpp`.

---

<a id="d21"></a>
## D21. No C++ exceptions

**Decision.** The code is built with exceptions turned off, which is
Madrona's default. Functions that can fail return `bool` (or `-1`) and write
the reason into a `std::string &err`. JSON is parsed with exceptions turned
off and checked with `is_discarded()`.

**Why.** Madrona's toolchain compiles without exceptions, and code that runs
on a GPU cannot use them anyway.

**Consequences.** Every new function that can fail must follow the same
`bool` plus `err` pattern. A `.get<T>()` on a JSON value of the wrong type
aborts the program instead of throwing, so check types before calling it.

**Where.** `loadScene`, `loadMapCSV`, and the `Manager::set*` and
`Manager::addRobot` functions.

---

<a id="d22"></a>
## D22. Python tools are managed with uv

**Decision.** `tools/` is a uv project (`pyproject.toml` and `uv.lock`) with
pyzmq, protobuf and PyQt5. You run the tools with `uv run <tool>.py`.

**Why.** Pinned versions you can reproduce, and no global installs.

**Where.** `tools/pyproject.toml` and `tools/uv.lock`.

---

<a id="d23"></a>
## D23. Two namespaces: `sim2d` and `bs2d`

**Decision.** The Madrona simulator, the manager and the scene loader live in
`sim2d`. The map loader (`bs2d::Map`, `bs2d::loadMapCSV`) and the speed
profile (`bs2d::trapezoidSpeed`) live in `bs2d`.

**Why.** `bs2d` ("batch sim 2D") comes from the first prototype (commit
`eeb39f6`). Those parts do not depend on Madrona and were kept as they were.

**Consequences.** `bs2d` code can be reused without Madrona (for example in a
planner). Code that depends on Madrona belongs in `sim2d`.

**Where.** `src/map.hpp`, `src/profile.hpp`, and everything else in `src/`.

---

<a id="d24"></a>
## D24. The GPU version is plain CUDA, not Madrona's GPU backend

**Decision.** With `--gpu` the simulation runs in CUDA kernels written for this
simulator (`src/gpu_sim.cu`). Madrona is used only on the CPU.

**Why.** Both were built and compared on a Jetson AGX Xavier. Madrona's GPU
backend worked after a few patches, but it compiles its GPU code when the
program starts, which took about 6 minutes there, and it needs CUDA 12. It
also works on one large table for all worlds. The CUDA kernels start at once
and keep each world in on-chip memory, which made them about 100 times faster.

**Consequences.**
- The step rules exist twice: in `src/sim.cpp` and in `src/gpu_sim.cu`. Change
  both together. `sim2d_backend_test` and `sim2d_bench --compare` catch
  differences.
- `src/gpu_sim.hpp` uses only plain structs and pointers, because `nvcc` and
  Madrona's compiler use different C++ standard libraries.

**Where.** `src/gpu_sim.cu`, `src/gpu_backend.cpp`, `cmake/gpu.cmake`. See
[GPU version](gpu.md).

---

## Known limitations

These follow from the decisions above. Each is a place to start if you extend
the sim.

- **No reset and no removal.** Robots cannot be removed, and a world cannot be
  reset without restarting the process. This matters for training loops
  ([D3](#d3)).
- **No headless front end with Python bindings.** The only driver is the GUI
  app, which is tied to real time ([D19](#d19)). Madrona's
  `madrona::py::Tensor` helpers (in `external/madrona/include/madrona/py/`)
  could expose the state array to PyTorch or JAX without copying.
- **The sim does not enforce lane arrows** ([D14](#d14)).
- **Ports are fixed at 5555, 5556 and 5557** ([D16](#d16)).
