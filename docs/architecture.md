# Architecture, flow and sequences

This page shows how `parallelverse` works at run time: its parts, the order
things happen in, and how data moves between the host and the Madrona
simulation. The reasons behind each choice are in
[Design decisions](design_decisions.md). The wire protocol is described in
[Communication layer](communication.md).

The diagrams show the CPU version. With `--gpu`, `Manager` uses CUDA kernels in
place of the Madrona executor; everything around it stays the same. See
[GPU version](gpu.md).

The diagrams use Mermaid. GitHub draws them, and so does the Doxygen HTML
build (see "API reference" at the end of this page).

---

## 1. Components

```mermaid
flowchart LR
    subgraph Inputs
        SCN["scene.json<br/>dt, worlds[]"]
        CSV["maps/*.csv<br/>1 m cells"]
    end

    subgraph parallelverse["parallelverse process (src/app.cpp)"]
        direction TB
        CFG["loadScene()<br/>config.cpp"]
        MAP["bs2d::loadMapCSV()<br/>map.cpp"]
        PLC["placeRobots()<br/>placement.cpp"]
        MGR["sim2d::Manager<br/>mgr.cpp"]
        subgraph Madrona["Madrona worlds, stepped by StepPool (CPU threads)"]
            W0["World 0<br/>MapGrid + N robot slots"]
            W1["World 1"]
            Wn["World …"]
        end
        LOOP["Main loop<br/>poll → step → publish → draw"]
        GUI["ImGui / GLFW view"]
    end

    subgraph Clients["ZeroMQ clients"]
        TOOLS["tools/*.py<br/>publish_waypoints, publish_velocity,<br/>spawn_robots, set_control_mode"]
        PLAN["sim_test planner<br/>RVO2 + behaviour tree"]
    end

    SCN --> CFG
    CSV --> MAP --> CFG
    CFG --> PLC --> CFG
    CFG -- "WorldSpec[]" --> MGR
    MGR -- "WorldInit[]" --> Madrona
    LOOP --> MGR
    LOOP --> GUI
    MGR <-- "command and state arrays<br/>(shared memory)" --> Madrona
    LOOP -- "PUB :5555 /world_w/state" --> Clients
    Clients -- "SUB :5556 /cmd_path /cmd_vel /cmd_spawn" --> LOOP
    Clients <-- "REP :5557 ControlMode" --> LOOP
```

### Source map

| File | Layer | What it holds |
|---|---|---|
| `src/types.hpp` | sim data | Components, command and state structs, build-time limits |
| `src/sim.hpp` / `src/sim.cpp` | sim | `Sim` (per-world data), `Engine`, and the simulation step |
| `src/geometry.hpp` | sim helper | `circleHitsWall()`: a circle against the occupancy grid |
| `src/profile.hpp` | sim helper | `bs2d::trapezoidSpeed()` |
| `src/mgr.hpp` / `src/mgr.cpp` | host | `Manager`: owns the worlds and the command and state arrays, checks commands and writes them there |
| `src/step_pool.hpp` | host | `StepPool`: the threads that step the worlds on the CPU |
| `src/world_spec.hpp` / `src/placement.cpp` | host | `WorldSpec`, movable-cell count, automatic placement |
| `src/map.hpp` / `src/map.cpp` | host | CSV layout loader (`bs2d::Map`) |
| `src/config.hpp` / `src/config.cpp` | host | Scene JSON loader |
| `src/app.cpp` | front end | `parallelverse`: `App` connects messages, simulation and window once per frame |
| `src/bridge.hpp` / `src/bridge.cpp` | front end | `Bridge`: the ZeroMQ sockets and protobuf messages |
| `src/window.hpp` / `src/window.cpp` | front end | `Window`: the GLFW window, full screen |
| `src/floor_view.hpp` / `src/floor_view.cpp` | front end | Colours of bins, queues, feeders, and their legend |
| `src/map_view.hpp` / `src/map_view.cpp` | front end | `MapView`: draws one world, zoom and pan |
| `src/floor_plan.hpp` / `src/floor_plan.cpp` | host | `FloorPlan`: what each cell is for, from the zones of the layout and its bins file |
| `src/parcel_counter.hpp` / `src/parcel_counter.cpp` | host | `ParcelCounter`: who carries a parcel and how many were delivered, seen from what the robots do |
| `src/heat_map.hpp` / `src/heat_map.cpp` | host | `HeatMap`: how much of the time a robot was in each cell. Knows neither the sim nor a planner |
| `src/heat_view.hpp` / `src/heat_view.cpp` | front end | `HeatView`: shows it in the window |
| `src/gpu_backend.hpp` / `src/gpu_backend.cpp` | host | The GPU version for `Manager`: collects commands, chooses how each world is stepped |
| `src/gpu_sim.hpp` / `src/gpu_sim.cu` | sim (GPU) | The step rules as CUDA kernels ([GPU version](gpu.md)) |
| `src/bench.cpp` | front end | `sim2d_bench`: headless speed test |
| `src/collision_test.cpp` | test | Collision scenarios run through `Manager` |
| `src/backend_test.cpp` | test | Compares the CPU or GPU version with a simple reference simulator |
| `src/floor_plan_test.cpp` | test | `FloorPlan` with a small layout written by the test |
| `src/parcel_counter_test.cpp` | test | `ParcelCounter` with robots moved by hand |
| `src/heat_map_test.cpp` | test | `HeatMap` with robots placed by hand |
| `src/map_check.cpp` | tool | `sim2d_map_check`: prints a layout as ASCII |

**Layering rule.** `app.cpp` (and any future front end) only calls `Manager`.
`Manager` is the only code that touches the command and state arrays. Systems
only see components. So you can add a new front end (headless, Python, ROS 2)
by writing another `main` that uses `Manager`.

---

## 2. Startup sequence

```mermaid
sequenceDiagram
    autonumber
    participant Main as main() app.cpp
    participant Cfg as loadScene()
    participant Map as bs2d::loadMapCSV()
    participant Plc as placeRobots()
    participant Mgr as Manager
    participant Exec as TaskGraphExecutor
    participant Sim as Sim::Sim() per world

    Main->>Main: parse args (scene, --robots, --max-robots)
    Main->>Cfg: loadScene(path, robotsOverride)
    loop each entry in "worlds"
        Cfg->>Map: read CSV, flip rows, dirs bitmask
        Map-->>Cfg: bs2d::Map
        Cfg->>Cfg: copy into WorldSpec.map (MapGrid), check maxMapDim
        alt robots is a number / {count} / --robots
            Cfg->>Plc: placeRobots(spec, {}, count, defaults)
            Plc-->>Cfg: RobotSpawn[] (error if too few)
        else robots is a list
            Cfg->>Cfg: read each pose and its limits
        end
        Cfg->>Cfg: check spawns <= countMovableCells()
    end
    Cfg-->>Main: dt, WorldSpec[], names[]
    Main->>Mgr: Manager({dt, maxRobots}, worlds)
    Mgr->>Mgr: choose slot count (D3), size shadow vectors
    Mgr->>Exec: create(numWorlds, WorldInit[])
    Exec->>Sim: registerTypes(), setupTasks()
    loop each world
        Exec->>Sim: Sim(ctx, cfg, init)
        Sim->>Sim: set MapGrid singleton
        Sim->>Sim: make maxRobots Robot entities (active = spawned)
    end
    Main->>Main: bind ZeroMQ PUB 5555, SUB 5556, REP 5557
    Main->>Main: create GLFW window and ImGui
```

---

## 3. Main loop (one GUI frame)

All of this runs on one thread ([D19](design_decisions.md)).

```mermaid
flowchart TD
    A([frame start]) --> B[glfwPollEvents, F11/Esc full screen]
    B --> C["Bridge::serveControlMode()<br/>at most 1 REQ answered"]
    C --> D{"Bridge::poll()<br/>message waiting?"}
    D -- "/cmd_path" --> E["Manager::setWaypoints()<br/>+ keep a copy for drawing"]
    D -- "/cmd_vel" --> F["Manager::setVelocity()"]
    D -- "/cmd_spawn" --> G["App::addRobots()<br/>autoPlace / addRobot"]
    E --> D
    F --> D
    G --> D
    D -- none left --> H["accum += elapsed × speed"]
    H --> I{"playing and<br/>accum ≥ dt and<br/>frame has time left?"}
    I -- yes --> I2["waitForPlanners()<br/>only those that send /state_answered"] --> J["Manager::step()<br/>all worlds"]
    J --> K["Bridge::publish()<br/>every world"]
    K --> K2["HeatMap and ParcelCounter look()<br/>5 times a simulated second"]
    K2 --> L["accum -= dt<br/>read waiting commands"] --> I
    I -- no --> M["draw Controls + Map tab<br/>(reads RobotState)"]
    M --> N[glfwSwapBuffers, v-sync] --> A
```

A rejected command (wrong mode, unknown robot, path too long) is logged to
stderr at most once every 100 rejections, and the loop moves on.

---

## 4. One simulation step

On the CPU, `Manager` steps the worlds on several threads (`StepPool`), one
world per thread at a time. `stepWorld()` in `src/sim.cpp` does a whole world:

```mermaid
flowchart TB
    subgraph R["for each robot, in slot order"]
        S1["applySpawn<br/>SpawnCmd → Pose, Params, Motion, Path"]
        S2["applyControl<br/>ControlCmd → Motion.mode/cmdLin/cmdAng"]
        S3["applyCommand<br/>WaypointCmd → Path"]
        S4["drive<br/>move one dt; wall check"]
        S5["writeState<br/>→ RobotState"]
        S6["findContacts<br/>grid search → hit flags"]
        S1 --> S2 --> S3 --> S4 --> S5 --> S6
    end
    S7["resolveContacts<br/>revert pose, collided + stopped + hitRobot"]
    R --> S7
```

| Function | Reads | Writes | Skips when |
|---|---|---|---|
| `applySpawn` | `SpawnCmd` | `RobotPose`, `RobotParams`, `RobotMotion` (reset), `Path` (cleared) | `cmd.seq == spawnSeq` |
| `applyControl` | `ControlCmd` | `RobotMotion` (mode, setpoint, flags cleared), `Path` (cleared on a mode change) | inactive, or `cmd.seq == ctrlSeq` |
| `applyCommand` | `WaypointCmd` | `Path`, `RobotMotion` flags cleared | inactive, or `cmd.seq == cmdSeq` |
| `drive` | `RobotParams`, `Path`, `MapGrid` | `RobotPose`, `RobotMotion.v/prevX/prevY/stopped`, `Path.next` | inactive |
| `writeState` | `RobotPose`, `RobotMotion`, `Path` | `RobotState` | never for slots that have been used |
| `findContacts` | the robots already in nearby grid cells | hit flags of both robots of a pair | inactive |
| `resolveContacts` | the hit flags, `prevX/prevY` | `RobotPose.x/y`, `collided`, `stopped`, `hitRobot`, `v`, `RobotState` | no contact |

The three command functions run only in worlds that got a command since the
last step.

### What `drive` does

```mermaid
flowchart TD
    A{active?} -- no --> Z([return])
    A -- yes --> B[save prevX, prevY]
    B --> C{mode}
    C -- velocity --> V1{stopped?}
    V1 -- yes --> V0[v = 0] --> Z
    V1 -- no --> V2["v ramps to clamp(cmdLin, ±vMax), step aMax·dt<br/>θ += clamp(cmdAng, ±ωMax)·dt"]
    V2 --> V3{"circle at new x,y<br/>hits a wall?"}
    V3 -- yes --> V4[stopped = 1, v = 0] --> Z
    V3 -- no --> V5[move] --> Z
    C -- waypoint --> P1{"stopped, or<br/>no waypoints left?"}
    P1 -- yes --> V0
    P1 -- no --> P2{"distance to waypoint < 0.05 m?"}
    P2 -- yes --> P3[next++, v = 0] --> Z
    P2 -- no --> P4["turn toward waypoint, at most ωMax·dt"]
    P4 --> P5["v = trapezoidSpeed(dist, v)<br/>v = 0 if |heading err| > 0.5 rad"]
    P5 --> V3
```

---

## 5. Command handoff (sequence numbers)

Every command (path, velocity or mode, spawn) uses the same handshake
([D6](design_decisions.md)). The example below is a path.

```mermaid
sequenceDiagram
    autonumber
    participant C as Client
    participant App as app.cpp loop
    participant M as Manager
    participant B as WaypointCmd buffer [w*maxRobots+r]
    participant S as applyCommand

    C->>App: /cmd_path PathCommand(world, robot, poses)
    App->>M: setWaypoints(w, r, pts, err)
    M->>M: robot exists? path ≤ maxWaypoints? mode == waypoint?
    alt rejected
        M-->>App: false + reason
        App->>App: stderr (rate-limited)
    else accepted
        M->>B: write count, pts[]
        M->>B: seq = ++cmdSeq_[slot]
        M-->>App: true
    end
    Note over App,S: later in the same frame
    App->>M: step()
    S->>B: read cmd
    alt cmd.seq != motion.cmdSeq
        S->>S: copy into Path, next = 0, clear stopped/collided/hitRobot
        S->>S: motion.cmdSeq = cmd.seq
    else same seq
        S->>S: nothing to do
    end
```

---

## 6. Switching to velocity mode and driving

```mermaid
sequenceDiagram
    autonumber
    participant C as Client (e.g. sim_test planner)
    participant REP as REP :5557
    participant M as Manager
    participant Sim as Sim step
    participant PUB as PUB :5555

    C->>REP: ControlModeRequest(world_name, robot, VELOCITY)
    REP->>M: controlMode() / setControlMode(kModeVelocity)
    M->>M: mode_[slot] = velocity, ControlCmd{mode, 0, 0, ++seq}
    REP-->>C: ControlModeResponse(success, mode = VELOCITY)
    Note over Sim: next step: applyControl switches mode,<br/>clears the path, v = 0
    loop control rate
        PUB-->>C: /world_w/state (control_mode = VELOCITY)
        C->>M: /cmd_vel VelocityCommand(linear, angular)
        M->>M: ControlCmd{velocity, lin, ang, ++seq}
        Sim->>Sim: drive ramps v, turns, checks walls
    end
```

If a client sends `/cmd_vel` before the switch is confirmed, `Manager`
rejects the command and the sim prints why.

---

## 7. Adding robots at run time

```mermaid
sequenceDiagram
    autonumber
    participant C as Client
    participant App as App::addRobots()
    participant M as Manager
    participant P as placeRobots()
    participant B as SpawnCmd buffer
    participant S as applySpawn

    C->>App: /cmd_spawn {world, count} or {world, pose}
    alt count
        App->>M: autoPlace(w, count, defaults)
        M->>M: room = min(maxRobots, movable) - count_
        M->>M: occupants(): currentPose() for each robot
        M->>P: placeRobots(spec, occupants, n, defaults)
        P-->>App: RobotSpawn[]
    end
    loop each spawn
        App->>M: addRobot(w, spawn, err)
        M->>M: check capacity, limits > 0, wall, overlap
        M->>M: id = count_++, slotPose_, slotStep_ = steps_, mode = waypoint
        M->>B: write pose/limits, seq = ++spawnSeq_
        M-->>App: id (or -1 and the reason)
    end
    Note over S: next step: slot becomes active
    S->>S: set Pose, Params, Motion (active = 1, mode = waypoint), clear Path
```

---

## 8. Robot status

The status a client sees in `RobotState`, and the GUI colour for each.

```mermaid
stateDiagram-v2
    [*] --> Inactive: empty slot
    Inactive --> Idle: SpawnCmd
    [*] --> Idle: spawned in scene

    Idle --> Moving: path or velocity command
    Moving --> Finished: last waypoint reached (waypoint mode)
    Moving --> WallStop: next pose hits a wall
    Moving --> RobotContact: overlaps another robot
    Finished --> Moving: new path
    WallStop --> Moving: any new command
    RobotContact --> Moving: any new command
    Moving --> Idle: mode switch (path cleared, v = 0)
```

| State | `RobotState` fields | GUI colour |
|---|---|---|
| Idle / Moving | `stopped = 0` | blue |
| Finished | `count > 0 && next >= count` | cyan |
| WallStop | `stopped = 1`, `hitRobot = 0` | orange |
| RobotContact | `stopped = 1`, `hitRobot = 1` (`collided` is only set for the step the contact happened) | pink |

---

## 9. Data layout

### Command and state arrays

`Manager` owns these arrays and the sim uses them directly. Each is one flat array of length `numWorlds × maxRobots`.
Robot `r` of world `w` is at index:

```
slot = w * maxRobots + r
```

| Array | Written by | Read by | Purpose |
|---|---|---|---|
| `WaypointCmd` | `Manager::setWaypoints` | `applyCommand` | new path |
| `ControlCmd` | `Manager::setControlMode`, `Manager::setVelocity` | `applyControl` | mode and velocity setpoint |
| `SpawnCmd` | `Manager::addRobot` | `applySpawn` | fill a slot |
| `RobotState` | `writeState` | `Manager::robotState`, `Manager::robotStates` | state output |

### Components inside the sim

| Component | Kind | Holds |
|---|---|---|
| `MapGrid` | singleton per world | occupancy, `maxMapDim²` bytes |
| `RobotPose` | per robot | x, y, θ |
| `RobotParams` | per robot | radius, vMax, aMax, ωMax |
| `RobotMotion` | per robot | v, previous pose, flags, mode, applied sequence numbers, setpoint |
| `Path` | per robot | waypoints being followed and the index of the next one |

### Frames and units

- World frame: x to the right, y up, in metres. The origin is the
  bottom-left corner of the layout. Cell `(cx, cy)` covers
  `[cx, cx+1) × [cy, cy+1)`.
- θ is in radians, measured counter-clockwise from +x, and kept in (−π, π].
- Time: `dt` seconds per step. `stamp_ms = step × dt × 1000`.

---

## 10. Extending the sim

| You want to… | Do this |
|---|---|
| Add per-robot state | Add a struct in `types.hpp`, add it to the `Robot` archetype, register it in `Sim::registerTypes`, and initialise it in `Sim::Sim`. |
| Add behaviour each step | Add it to `stepWorld()` in `src/sim.cpp`, and to `src/gpu_sim.cu` for the GPU version ([D24](design_decisions.md)). |
| Let the host read or write it | Add an array to `Manager` and its pointer to `Sim::Columns` (as is done for `RobotState`). |
| Add a new command | Add a struct with a `seq` field, export it, write it from a `Manager` method that checks the input first and increments `seq` last, then apply it in a system ([D6](design_decisions.md)). |
| Add a new ZeroMQ message | Follow "Adding a new message type" in [Communication layer](communication.md). |
| Build a headless or training front end | Write a new `main` (or a nanobind module) that builds a `Manager` and calls `step()` in a tight loop. See the known limitations in [Design decisions](design_decisions.md). |

---

## API reference

Every public type and function in `src/` has a Doxygen comment. To build the
HTML reference:

```bash
cmake --build build --target api_docs     # or: doxygen docs/Doxyfile
open build/docs/html/index.html
```

`docs/Doxyfile` reads `src/`, `README.md` and `docs/*.md`, and leaves out
`external/`, `third_party/` and `gen/`.
