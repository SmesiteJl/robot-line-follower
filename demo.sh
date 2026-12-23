#!/bin/bash
set -eu
cd "$(dirname "$0")"
if ! docker image inspect line-follower:jazzy >/dev/null 2>&1; then
  docker build -t line-follower:jazzy .
fi
docker run --rm --init -v "$PWD:/work" -w /work line-follower:jazzy \
  bash -lc 'source /opt/line_follower_ws/install/setup.bash && python3 -u /opt/line_follower_ws/install/line_follower_sim/lib/line_follower_sim/run_tests.py "$@"' _ "$@"
