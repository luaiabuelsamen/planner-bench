#!/bin/bash
# Build the Docker image with the STOMP library (ros-industrial/stomp, from source, pinned in the Dockerfile) and the
# STOMP driver (scripts/build/stomp_driver). Nothing is installed on the host.
#   scripts/build/build_stomp.sh [IMAGE] [JOBS]     defaults: planner-bench/stomp:latest  2
# Refuses to start with less than MIN_FREE_GB (default 9.5) free on /.
set -eo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
IMAGE=${1:-planner-bench/stomp:latest}; JOBS=${2:-2}
FREE_KB=$(df --output=avail -k / | tail -1)
NEED_KB=$(awk -v g="${MIN_FREE_GB:-9.5}" 'BEGIN {printf "%d", (g + 1) * 1024 * 1024}')   # the limit plus 1 GB for the build
if [ "$FREE_KB" -lt "$NEED_KB" ]; then
  echo "not building: $((FREE_KB / 1024)) MB free on /, need $((NEED_KB / 1024)) MB" >&2; exit 1
fi
DOCKER_BUILDKIT=1 docker build --build-arg JOBS="$JOBS" -t "$IMAGE" "$HERE/stomp_driver"
docker image inspect "$IMAGE" --format 'built {{index .RepoTags 0}}: stomp {{index .Config.Labels "planner_bench.stomp_commit"}}'
