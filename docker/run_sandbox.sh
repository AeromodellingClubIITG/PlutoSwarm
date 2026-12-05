#!/usr/bin/env bash
set -e

IMAGE_NAME="${IMAGE_NAME:-pluto-swarm-sandbox:jazzy}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"

echo "Building Docker image: $IMAGE_NAME"
docker build -t "$IMAGE_NAME" "$REPO_ROOT"

DOCKER_ARGS=(
    --rm -it
    --net=host
    --ipc=host
    -e "DISPLAY=${DISPLAY:-:0}"
    -e "QT_X11_NO_MITSHM=1"
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw
    -v "$REPO_ROOT/logs:/ws/logs"
)

if [ -e /dev/video0 ]; then
    DOCKER_ARGS+=(--device=/dev/video0:/dev/video0)
fi

if [ -d /dev/dri ]; then
    DOCKER_ARGS+=(--device=/dev/dri:/dev/dri)
fi

xhost +local:docker >/dev/null 2>&1 || true

if [ "$#" -gt 0 ]; then
    exec docker run "${DOCKER_ARGS[@]}" "$IMAGE_NAME" "$@"
else
    exec docker run "${DOCKER_ARGS[@]}" "$IMAGE_NAME" ros2 run pluto_rc_interface pluto_gcs_gui
fi
