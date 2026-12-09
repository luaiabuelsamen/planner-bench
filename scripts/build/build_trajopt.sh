#!/bin/bash
# Build the TrajOpt image (tesseract core + trajopt from source, and scripts/build/trajopt_driver) with Docker.
#   scripts/build/build_trajopt.sh [IMAGE] [JOBS]     defaults: planner-bench/trajopt:latest  3
# Nothing is installed on the host. Needs network access (GitHub, Ubuntu packages) and about 3 GB of disk while
# building; the image is about 1 GB. On a Jetson Orin NX with 3 jobs the first build takes about 9 minutes.
# The pinned sources are ARGs at the top of scripts/build/trajopt_driver/Dockerfile.
set -eo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
IMAGE=${1:-planner-bench/trajopt:latest}; JOBS=${2:-3}
docker build --build-arg JOBS="$JOBS" -t "$IMAGE" "$HERE/trajopt_driver"
echo "built $IMAGE"
docker run --rm --entrypoint cat "$IMAGE" /opt/trajopt/VERSIONS
docker image inspect "$IMAGE" --format 'size {{.Size}} bytes'
