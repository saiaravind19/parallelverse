# Communication layer

Transport is ZeroMQ. Every message is two frames: a topic string, then a
protobuf body (definitions in `proto/sim2d_msgs.proto`).

| Topic | Message | Direction | Socket |
|---|---|---|---|
| `/world_<w>/state` | `WorldState` | sim -> clients | sim PUB binds `tcp://*:5555` |
| `/cmd_path` | `PathCommand` | clients -> sim | sim SUB binds `tcp://*:5556` |
| `/cmd_vel` | `VelocityCommand` | clients -> sim | same SUB socket (5556) |
| `/cmd_spawn` | `SpawnCommand` | clients -> sim | same SUB socket (5556) |
| `/robot_goal` | `RobotGoal` | clients -> sim | same SUB socket (5556), optional |
| service | `ControlModeRequest` -> `ControlModeResponse` | clients <-> sim | sim REP binds `tcp://*:5557` |

Clients connect (PUB for commands, SUB for state). Many clients can connect to
the same ports. Subscribe with the full topic, e.g. `/world_1/state`, so that
`/world_1/state` does not also match `/world_10/state`.

## Sequence

```mermaid
sequenceDiagram
    participant F as Fleet process (one per world)
    participant S as parallelverse main loop
    participant M as Madrona manager (ECS)

    loop every frame
        F->>S: /cmd_path PathCommand (world_id, robot_id, path)
        Note over S: read all queued commands (non-blocking)
        S->>M: setWaypoints(world, robot, points)
        Note over S: steps owed = elapsed real time x speed / dt
        loop each owed step
            S->>M: step() all worlds
            Note over M: apply command -> drive -> detect collision -> resolve -> status
            M-->>S: robot states
            S-->>F: /world_<w>/state WorldState (all robots, every step)
        end
    end
```

When it publishes: once per simulation step, one `WorldState` per world, so at
`1/dt` Hz of simulated time (25 Hz for dt = 0.04) at 1x speed. The header has
`seq` (step counter) and `stamp_ms` (simulated time). Pausing stops state
messages.

How to command a robot: publish a `PathCommand` on `/cmd_path`. A command takes
effect on the next step and clears the robot's stopped / collided flags. An
empty path clears the path. A path longer than `SIM2D_MAX_WAYPOINTS` is ignored
with a message on the sim's stderr. `tools/publish_waypoints.py` is a working
example.

## Control modes (waypoint or velocity)

Each robot takes commands in exactly one mode, `CONTROL_MODE_WAYPOINT`
(default, follows `PathCommand`) or `CONTROL_MODE_VELOCITY` (follows
`VelocityCommand`: linear m/s, angular rad/s, limited by the robot's `vmax`,
`omegamax` and `amax`). Commands for the other mode are ignored (the sim prints
a warning) until the mode is switched. Switching drops the robot's path and
stops it. The current mode is also in every `RobotState` (`control_mode`).

Read or change the mode with a request/reply call on port 5557. The world is
given by name (the tab title) or by index, and the reply contains the mode after
the request, so it confirms the change. Mode `UNSPECIFIED` only reads.

```
uv run set_control_mode.py <world> <robot> get | waypoint | velocity
uv run publish_velocity.py <world> <robot> <linear> <angular> [--hold seconds]
```

## Adding robots while it runs

Publish a `SpawnCommand` on `/cmd_spawn` (or use
`tools/spawn_robots.py`): `count` robots placed automatically, or one robot at
`pose`. New robots get the next ids. A world never holds more robots than it has
movable cells (cells with an arrow, or every free cell if the layout has no
arrows), nor more than its robot slots (`--max-robots`). The sim prints why a
spawn was refused. `control_mode` = `CONTROL_MODE_VELOCITY` lets the robot start
in velocity mode.

The **Add robots** button places robots itself while no planner is connected. As
soon as one sent a `RobotGoal`, the button only asks: `robots_wanted` in
`WorldState` says how many more are wanted, and the planner places them with one
`SpawnCommand` with a `pose` each, in cells it has promised to nobody. Every
robot placed that way lowers the number by one.

How to tell a robot is done: in `RobotState`, `finished` is true when it has
reached its last waypoint; `stopped` and `hit_robot` tell you why it halted.

## Goals for the deadlock view

The window shows held-up robots and deadlocks. To do that it must know whether a
standing robot wants to drive. Without help it goes by the unfinished path or
the last speed command, and takes the nearest robot ahead as the one in the way.

A planner that hands out only the next few cells should publish `RobotGoal` on
`/robot_goal`, because its waiting robots have finished their short paths and
look idle. `goal` is where the robot has to go in the end (left out = nothing to
do). `waits_for` is the robot that has to drive on first (left out = none).
`has_parcel` puts the mark for a parcel on the robot. Send it when one of the
three changes. It does not move the robot, and the last
message counts. `tools/publish_goal.py` is a working example.

## Adding a new message type

1. Add the `message` to `proto/sim2d_msgs.proto`. Use `repeated` or strings
   only if needed; for those add a line in `proto/sim2d_msgs.options`
   (repeated fields use `type:FT_CALLBACK`, strings need `max_size:<n>`).
2. Run `NANOPB_GEN=/path/to/nanopb_generator.py tools/gen_msgs.sh`. This
   regenerates `gen/sim2d_msgs.pb.c/.h` (simulator) and
   `tools/sim2d_msgs_pb2.py` (Python).
3. Pick a topic name (for example `/world_<w>/events`).
4. Simulator side (`src/bridge.cpp`):
   - to publish: fill the generated struct, encode with `pb_encode`, send the
     topic frame then the body (copy `Bridge::publish`);
   - to receive: add the topic to the list in `Bridge::open`, decode it with
     `pb_decode` in `Bridge::poll`, and act on it in `App::carryOut`
     (`src/app.cpp`).
5. Python side: import it from `sim2d_msgs_pb2`, send
   `[topic, msg.SerializeToString()]` or parse the body you receive.

Adding a field to an existing message is safe: use the next unused field number
and never reuse or renumber old ones.
