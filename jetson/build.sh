#!/bin/bash
# Build Parallelverse for a Jetson board. Run it on the board (or in its CUDA
# container) from any folder. Everything it writes goes into build-jetson/.
#   JOBS=2 jetson/build.sh
set -euo pipefail
repo=$(cd "$(dirname "$0")/.." && pwd)
out=$repo/build-jetson
src=$repo/external/madrona
work=$out/madrona
patch_file=$repo/jetson/madrona-jetson.patch

# Patch a copy of Madrona, so the submodule itself stays unchanged.
sum=$(sha256sum "$patch_file" | cut -d' ' -f1)
if [ "$(cat "$work/.patched" 2>/dev/null || true)" != "$sum" ]; then
    rm -rf "$work"
    mkdir -p "$work"
    cp -r "$src/include" "$src/src" "$work/"
    patch -d "$work" -p1 < "$patch_file"
    echo "$sum" > "$work/.patched"
fi

cmake -S "$repo/jetson" -B "$out" -DMADRONA_DIR="$work" \
    -DCMAKE_C_COMPILER="${CC:-clang}" -DCMAKE_CXX_COMPILER="${CXX:-clang++}" "$@"
cmake --build "$out" -j "${JOBS:-2}"
