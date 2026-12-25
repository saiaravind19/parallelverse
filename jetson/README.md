# Parallelverse on NVIDIA Jetson (AGX Xavier)

The main build downloads a compiler that exists only for x86 Linux and macOS.
This folder builds the same sources with the compiler of the board instead.
How the GPU version works is described in [docs/gpu.md](../docs/gpu.md).

## What you need

- CUDA 11.5 or newer with `nvcc`. It was tested with CUDA 12.2 in an Ubuntu
  24.04 container. CUDA 13 no longer supports the Xavier.
- `git clang cmake patch nlohmann-json3-dev`
- For the window app also `libglfw3-dev libgl1-mesa-dev libzmq3-dev`

CUDA 12.2 is older than Ubuntu 24.04 and cannot read one of its C headers, nor
use its default C++ compiler. This works around both:

```bash
sudo apt install g++-11
sudo mkdir -p /opt/cuda-glibc-shim/bits
echo '#include <bits/libm-simd-decl-stubs.h>' | sudo tee /opt/cuda-glibc-shim/bits/math-vector.h
export PATH=/usr/local/cuda-12.2/bin:$PATH
export NVCC_PREPEND_FLAGS="-I/opt/cuda-glibc-shim -ccbin g++-11"
```

On JetPack 5, CUDA 12.2 also needs NVIDIA's `cuda-compat-12-2` package at run
time, and its folder `/usr/local/cuda-12.2/compat` in `LD_LIBRARY_PATH`.

## Build and test

```bash
JOBS=2 jetson/build.sh               # writes to build-jetson/
cd build-jetson
./sim2d_collision_test --gpu
./sim2d_backend_test --gpu           # compares with a simple reference simulator
./sim2d_bench 16 300 400 300 --compare
```

`jetson/benchmark.sh` measures speed. Run it with nothing else running on the
board.

## The window app

```bash
build-jetson/parallelverse scenes/warehouse_scene.json --robots 100 --gpu
```

If the build is in a container, run `jetson/show_on_screen.sh` on the board to
see the window on its own screen. Read the note at the top of that script
first: it gives a container access to your desktop.

## What is different from the main build

`madrona-jetson.patch` changes two small things in a copy of Madrona, inside
`build-jetson/`. The submodule itself is not changed.

- It accepts `aarch64` as an ARM CPU.
- It accepts the GNU C++ library.
