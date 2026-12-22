#!/usr/bin/env bash
# Run tools/ros_smoke_test.sh locally in a ros:jazzy container (needs Docker; no ROS install).
# KOKALOS=/path/to/kokalos also builds kokalos and tests hardware:=real kokalos_mock:=true.
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
IMAGE=${IMAGE:-icarus-ros-jazzy}
docker build -q -t "$IMAGE" -f - "$ROOT/tools" <<'DOCKER'
FROM ros:jazzy
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-xacro \
      ros-jazzy-robot-state-publisher liburdfdom-tools python3-yaml \
    && rm -rf /var/lib/apt/lists/*
DOCKER
MOUNT=()
[ -n "${KOKALOS:-}" ] && MOUNT=(-v "$KOKALOS:/kokalos:ro")
docker run --rm -v "$ROOT:/src:ro" "${MOUNT[@]}" "$IMAGE" bash -c '
  mkdir -p /ws/src && cp -r /src/icarus_description /src/icarus_bringup /ws/src/
  if [ -d /kokalos ]; then
    mkdir /ws/src/kokalos && (cd /kokalos && git ls-files -z | xargs -0 -I{} cp --parents {} /ws/src/kokalos/)
  fi
  bash /src/tools/ros_smoke_test.sh'
