# Parallelverse

A 2D batch simulator for mobile-robot fleets: many independent worlds, each with
up to thousands of differential-drive robots, stepped together in one process.
It runs on the CPU, or on an NVIDIA GPU with `--gpu`.

## Demo

[![Parallelverse demo](https://img.youtube.com/vi/JtwCn2WjRnU/maxresdefault.jpg)](https://youtu.be/JtwCn2WjRnU)

*Click the image to watch the demo on YouTube.*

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
./sim2d_floor_watch_test           # heat map and deadlock detection
./sim2d_bench 64 300 200           # speed: worlds, robots per world, steps
```

Add `--gpu` to any of them except the two `sim2d_floor_` tests to test the GPU version.

### Run

```bash
cd build                                              # Jetson: cd build-jetson
./parallelverse ../scenes/sample.json                 # robots as listed in the scene
./parallelverse ../scenes/sample.json --robots 300    # 300 robots per world
./parallelverse ../scenes/sample.json --gpu           # simulate on the NVIDIA GPU
./parallelverse ../scenes/sorting_floors.json         # four sorting floors, 600 robots each
```

The sorting floors (`maps/sorting_floor_*.csv`) are a raised platform, a
ground-level H with walkways for people, a wider H and a comb. Robots stand still
until you send them commands, see [below](#drive-the-robots).

### Drive the robots

The Python tools need [uv](https://docs.astral.sh/uv/).

```bash
cd tools
uv run make_scene.py                                  # build a scene from layouts
uv run publish_waypoints.py 0 0 "2.5,9.5 5.5,9.5"     # world 0, robot 0
uv run spawn_robots.py 0 --count 20                   # add robots while running
```

### Colours of the floor

The window colours feeders, queues, waiting areas and dropping cells by the zone
letters in the layout, and bins, racks and walkways by the file `NAME.bins.csv`
beside it ([format](docs/layout_rules.md#bins-optional)). The controls show what
each colour means. A small square on a robot is a parcel. While the heat map is
on, the lanes show only the heat.

Robots are blue while they drive, cyan when their path is done, orange when a
wall stopped them and pink when they touched another robot. How many there are
at the start comes from the scene file; **Add robots** brings more while it runs.
If a planner is connected, it chooses where they start. F11 switches full screen on and off.

### Heat map and deadlocks

- **Show heat map** colours the cells by how much of the last minute or so a
  robot was in them: the brighter the red, the more traffic.
- A robot that wants to drive but has stood still for 10 seconds is **held up**
  (yellow ring).
- Held-up robots that wait for each other in a circle are a **deadlock** (white
  rings joined by lines). The world's tab says so, and **Show** jumps to it.

This works with any planner. If yours hands out only a few cells at a time, let
it send each robot's goal too ([how](docs/communication.md#goals-for-the-deadlock-view)):

```bash
uv run publish_goal.py 0 1 "8.5,3.5" --waits-for 2    # robot 1 waits for robot 2
```

The numbers (10 seconds, one minute, ...) are in `WatchSettings` in
`src/floor_watch.hpp`.

More detail: [layout rules](docs/layout_rules.md),
[scene guide](docs/make_scene_guide.md),
[communication](docs/communication.md),
[GPU version](docs/gpu.md),
[architecture](docs/architecture.md),
[design decisions](docs/design_decisions.md).

## Credits

Built on [Madrona](https://github.com/shacklettbp/madrona), starting from its
`madrona_escape_room` example. See [LICENSE](LICENSE).
