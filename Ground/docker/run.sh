#!/usr/bin/env bash
set -euo pipefail
xhost +local:root >/dev/null 2>&1 || true
exec docker run --rm -it \
  --gpus all \
  --network=host \
  --ipc=host \
  -e DISPLAY="${DISPLAY:-:0}" \
  -e QT_X11_NO_MITSHM=1 \
  -e DBUS_FATAL_WARNINGS=0 \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v /home/lu/bunker_aubo_ws:/ws \
  bunker-aubo:melodic "$@"
