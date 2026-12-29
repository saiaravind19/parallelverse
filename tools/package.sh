#!/bin/bash
# Pack the built programs into dist/<name>.tar.gz, for a release.
#   tools/package.sh <build folder> <name> [text file about what it needs]
set -euo pipefail
cd "$(dirname "$0")/.."
build=$1 name=$2 needs=${3:-}
out=dist/$name
rm -rf "$out"
mkdir -p "$out/bin" "$out/licenses"
for p in parallelverse sim2d_bench sim2d_collision_test sim2d_backend_test sim2d_floor_plan_test sim2d_heat_map_test sim2d_parcel_counter_test sim2d_map_check; do
    cp "$build/$p" "$out/bin/"
done
cp -r scenes maps "$out/"
mkdir "$out/tools"
cp tools/*.py tools/pyproject.toml tools/uv.lock "$out/tools/"
cp LICENSE "$out/licenses/parallelverse.txt"
cp external/madrona/LICENSE "$out/licenses/madrona.txt"
cp external/madrona/external/imgui/LICENSE.txt "$out/licenses/imgui.txt"
cp third_party/nanopb/LICENSE.txt "$out/licenses/nanopb.txt"
{
    echo "Parallelverse, $name"
    echo
    [ -z "$needs" ] || { cat "$needs"; echo; }
    echo "Run, from the bin folder:"
    echo "  cd bin"
    echo "  ./parallelverse ../scenes/sample.json --robots 100"
    echo "  ./sim2d_collision_test"
    echo "  ./sim2d_backend_test          # correctness test"
    echo "  ./sim2d_bench 64 300 200      # speed test: worlds, robots per world, steps"
    echo
    echo "Documentation: https://github.com/saiaravind19/parallelverse"
} > "$out/README.txt"
tar -czf "dist/$name.tar.gz" -C dist "$name"
echo "dist/$name.tar.gz"
