#!/bin/bash
set -eu
cd "$(dirname "$0")"
if ! docker image inspect itis-line:jazzy >/dev/null 2>&1; then
    docker build -t itis-line:jazzy - < Dockerfile
fi
docker run --init --rm -v "$PWD:/work" itis-line:jazzy python3 -u run.py "$@"
