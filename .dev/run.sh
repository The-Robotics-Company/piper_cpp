#!/usr/bin/env bash
# Run a command inside the Jazzy dev image with this repo mounted at /ws/src/piper_cpp.
# Build artefacts persist in .dev/ws (gitignored). Usage: .dev/run.sh 'colcon build ...'
set -euo pipefail
repo="$(cd "$(dirname "$0")/.." && pwd)"
mkdir -p "$repo/.dev/ws"
exec docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp \
  -v "$repo:/ws/src/piper_cpp:ro" -v "$repo/.dev/ws:/ws/out" -w /ws/out \
  piper-cpp-dev bash -lc "source /opt/ros/jazzy/setup.bash && $*"
