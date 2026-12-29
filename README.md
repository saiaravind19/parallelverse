# Parallelverse

A 2D batch simulator for mobile-robot fleets: many independent worlds, each with
up to thousands of differential-drive robots, stepped together in one process.
It runs on the CPU, or on an NVIDIA GPU with `--gpu`.

## Demo

[![Parallelverse demo](https://img.youtube.com/vi/JtwCn2WjRnU/maxresdefault.jpg)](https://youtu.be/JtwCn2WjRnU)

*Click the image to watch the demo on YouTube.*

## How to use

### Download

Ready-made programs are on the
[releases page](https://github.com/saiaravind19/parallelverse/releases).
Each download has a `README.txt` with the libraries it needs.

### Build

| System | CPU | `--gpu` | How to build |
|---|---|---|---|
| Linux x86_64 | yes | NVIDIA RTX | [below](#linux-x86_64) |
| Linux ARM: NVIDIA Jetson | yes | yes | [below](#nvidia-jetson) |
| macOS | yes | no | [below](#macos) |

First get the code:

```bash
git clone --recursive https://github.com/saiaravind19/parallelverse.git
cd parallelverse
```

If you cloned without `--recursive`, run `git submodule update --init --recursive`.

#### Linux x86_64

Ubuntu 24.04. The CPU must support AVX2.

```bash
sudo apt install git cmake python3 libglfw3-dev libgl1-mesa-dev \
    libx11-dev libxrandr-dev libxinerama-dev libxcursor-dev libxi-dev \
    libzmq3-dev nlohmann-json3-dev
```

For `--gpu`, also install the NVIDIA driver, CUDA and a C++ compiler that CUDA
accepts. Leave this out for a CPU-only build:

```bash
sudo ubuntu-drivers install        # restart afterwards
sudo apt install nvidia-cuda-toolkit g++ g++-12
```

```bash
cmake -S . -B build
cmake --build build -j
```

`cmake` prints `GPU support: on` if it found CUDA. Add `-DSIM2D_GPU=ON` to make
it stop with the reason if it did not.

#### macOS

```bash
brew install cmake glfw zeromq nlohmann-json
cmake -S . -B build
cmake --build build -j
```

On Linux x86_64 and macOS, the first `cmake` run downloads Madrona's own clang
compiler, so it needs internet access.

#### NVIDIA Jetson

Tested on an AGX Xavier with Ubuntu 24.04 and CUDA 12.2. Install CUDA as
described in [jetson/README.md](jetson/README.md), then:

```bash
sudo apt install git clang cmake patch nlohmann-json3-dev \
    libglfw3-dev libgl1-mesa-dev libzmq3-dev
jetson/build.sh                    # the programs go into build-jetson/
```

### Test

```bash
cd build                           # Jetson: cd build-jetson
./sim2d_collision_test
./sim2d_backend_test               # compares with a simple reference simulator
./sim2d_floor_plan_test            # zones and bins of a layout
./sim2d_heat_map_test              # heat map
./sim2d_parcel_counter_test        # parcel counter
./sim2d_bench 64 300 200           # speed: worlds, robots per world, steps
```

Add `--gpu` to any of them except the last three tests to test the GPU version.

### Step 1: start it

```bash
cd build                                              # Jetson: cd build-jetson
./parallelverse ../scenes/sample.json
```

A window opens. Each layout of the scene is a world with a tab of its own, and
all worlds run at the same time, whichever tab is open. The robots stand still
until something sends them commands (step 3).

| Option | What it does |
|---|---|
| `--robots 300` | start every world with 300 robots, placed automatically |
| `--max-robots 1500` | the most robots a world may have (default: every cell a robot can stand on) |
| `--gpu` | simulate on the NVIDIA GPU |

Some scenes to try: `sample.json` (small rooms), `sorting_floors.json` (four
sorting floors with 600 robots each: a ground-level H with walkways, a wider H,
a comb and a raised platform), `sorting_floor_h.json` (one of them).

### Step 2: the window

| Control | What it does |
|---|---|
| Playing, Speed | pause, or run at 0.1 to 20 times real time. If the computer or a planner cannot keep up, the real speed is shown below |
| Robots: 300 / 1500 | robots in this world, and the most it can have |
| Add robots | brings that many more while it runs |
| Parcels | delivered so far, and per hour from the last minute. The window counts them itself: a robot that stood in a loading cell and then in a dropping cell |
| Zoom +, Zoom -, Fit | or use the mouse: wheel = zoom, drag = move |
| Colour key | what the colours of the floor mean |
| Hide paths / Show paths | a green line from each robot through the waypoints it was sent and has not reached yet, with a dot at each of them |
| Show heat map | how much of the last minute or so a robot was in each cell: the brighter the red, the more traffic |
| F11 | full screen on and off |

**Robots** are blue while they drive, cyan when their path is done, orange when
a wall stopped them and pink when they touched another robot. A small square is
a parcel.

### Step 3: drive the robots

By hand, with the Python tools. They need [uv](https://docs.astral.sh/uv/).
Worlds and robots are counted from 0, positions are in metres from the bottom
left corner.

```bash
cd tools
uv run publish_waypoints.py 0 0 "2.5,9.5 5.5,9.5"     # world 0, robot 0: drive through these points
uv run spawn_robots.py 0 --count 20                   # 20 more robots in world 0
uv run set_control_mode.py 0 0 velocity               # robot 0 now follows speeds instead of points
uv run publish_velocity.py 0 0 1.0 0.0 --hold 5       # 1 m/s for 5 seconds
```

### Step 4: connect your own planner

A planner is a program of its own, in any language that has ZeroMQ and protobuf,
on the same computer or another one. The messages are in
[proto/sim2d_msgs.proto](proto/sim2d_msgs.proto).

1. **Listen** on port 5555, topic `/world_0/state`: where every robot is, after
   each step (25 times a simulated second).
2. **Send** on port 5556: waypoints (`/cmd_path`) or speeds (`/cmd_vel`). The same
   waypoint again with another heading is a turn on the spot.
3. **Place robots** yourself, if you like (`/cmd_spawn` with a pose). From then on
   **Add robots** asks your planner to choose the cells: `robots_wanted` in the
   state says how many more are wanted.

4. **Say when you are done** (`/state_answered` with the `seq` of the state), if
   you like. Then the simulator waits for you when it runs faster than your
   planner can think. Without it, commands come too late at high speed.

The Python tools above are short working examples.
[docs/communication.md](docs/communication.md) has every message in detail.

### Step 5: use your own floor

1. Draw the floor as a CSV file, one cell per square metre: arrows say which way
   robots may drive, empty cells are walls, a letter marks feeders, queues and
   dropping cells ([layout rules](docs/layout_rules.md)).
2. Optional: a file `NAME.bins.csv` beside it colours bins, racks and walkways
   ([format](docs/layout_rules.md#bins-optional)).
3. Make a scene from one or more floors and start it:

```bash
python3 tools/make_scene.py --map maps/my_floor.csv:50 --out scenes/my_floor.json    # 50 robots
build/parallelverse scenes/my_floor.json
```

### If something does not work

| What you see | What to do |
|---|---|
| `could not bind ZeroMQ ports` | another Parallelverse is still open: close it |
| `scene error: cannot open scene file` | the path is relative to the folder you are in |
| Robots do not move | nobody sends commands yet, or **Playing** is off |
| Commands have no effect | see the reason in the terminal; a robot takes either waypoints or speeds, not both |

### More detail

[Layout rules](docs/layout_rules.md),
[scene guide](docs/make_scene_guide.md),
[communication](docs/communication.md),
[GPU version](docs/gpu.md),
[architecture](docs/architecture.md),
[design decisions](docs/design_decisions.md).
The numbers behind the heat map are in `HeatSettings` in `src/heat_map.hpp`.

## How it uses Madrona

Parallelverse is built on the [Madrona](https://github.com/shacklettbp/madrona)
engine, which runs thousands of environments in one batch using an
Entity Component System (ECS).

- **Worlds** — each CSV layout becomes one Madrona world. On the CPU, the worlds
  are spread over all cores.
- **Entities and components** — every robot is a `Robot` entity built from
  components such as `RobotPose`, `RobotMotion` and `Path`.
- **One step** — spawn → control mode → waypoint commands → drive (trapezoidal
  profile) → collision detect → collision resolve → status.
- **Shared arrays** — commands and robot states are flat arrays, so the manager
  handles every world at once, and the ZeroMQ bridge publishes and accepts them
  as protobuf messages.

The GPU version does not use Madrona. It runs the same step in CUDA kernels
written for this simulator ([docs/gpu.md](docs/gpu.md)).

## Credits

Built on [Madrona](https://github.com/shacklettbp/madrona), starting from its
`madrona_escape_room` example. See [LICENSE](LICENSE).
