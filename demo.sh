#!/bin/bash
set -eu
cd "$(dirname "$0")"
docker build -t line-follower:jazzy .
exec docker run --rm --init -v "$PWD:/work" -w /work line-follower:jazzy \
  bash -lc 'source /opt/line_follower_ws/install/setup.bash && exec ros2 run line_follower_sim run_tests.py "$@"' _ "$@"
