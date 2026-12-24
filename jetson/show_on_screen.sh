#!/bin/bash
# Show the Parallelverse window on the screen of the board. Run it on the board
# itself (not in the container), as the user who is logged in on the screen:
#   jetson/show_on_screen.sh                                   # the warehouse, 100 robots
#   jetson/show_on_screen.sh scenes/sample.json --robots 50 --gpu
#
# It starts a second container that may draw on the desktop. A program that may
# do that can also see the desktop and its keyboard input. The container is
# removed when the window closes. Nothing else on the board is changed.
#
# First build with jetson/build.sh in the build container ($BUILD_CONTAINER).
set -euo pipefail
repo=$(cd "$(dirname "$0")/.." && pwd)
build=${BUILD_CONTAINER:-parallelverse-1}
image=${IMAGE:-parallelverse:app}
sockets=${X_SOCKETS:-/tmp/.X11-unix}
cookie=${XAUTHORITY:-/run/user/$(id -u)/gdm/Xauthority}
[ $# -gt 0 ] || set -- scenes/warehouse_scene.json --robots 100 --gpu

[ -x "$repo/build-jetson/parallelverse" ] || { echo "Not built yet: run jetson/build.sh first"; exit 1; }
[ -f "$cookie" ] || { echo "No X cookie at $cookie. Is someone logged in on the screen?"; exit 1; }

# The packages of the build container, as an image. Made once, about 1 GB.
docker image inspect "$image" > /dev/null 2>&1 || docker commit "$build" "$image" > /dev/null

devices=()
for d in $(docker inspect "$build" --format '{{range .HostConfig.Devices}}{{.PathOnHost}} {{end}}'); do
    devices+=(--device "$d")
done

# The X cookie is tied to the host name. The window is drawn by the CPU (Mesa),
# since the board's OpenGL driver is not in the container.
exec docker run --rm --init --name parallelverse-screen --hostname "$(hostname)" \
    --memory 4g "${devices[@]}" \
    -v "$repo:/app" -w /app \
    -v "$sockets:/tmp/.X11-unix:ro" -v "$cookie:/xcookie:ro" \
    -e DISPLAY="${DISPLAY:-:0}" -e XAUTHORITY=/xcookie \
    -e __GLX_VENDOR_LIBRARY_NAME=mesa -e LIBGL_ALWAYS_SOFTWARE=1 \
    -p 127.0.0.1:5555-5557:5555-5557 \
    "$image" bash -lc '[ ! -f /etc/profile.d/cuda.sh ] || . /etc/profile.d/cuda.sh; exec build-jetson/parallelverse "$@"' app "$@"
