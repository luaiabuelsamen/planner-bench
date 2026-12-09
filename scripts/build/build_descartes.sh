#!/bin/bash
# Build the Descartes + TrajOpt image (descartes_light and scripts/build/descartes_driver on top of the TrajOpt image).
#   scripts/build/build_descartes.sh [IMAGE] [JOBS] [BASE]   defaults: planner-bench/descartes:latest  3  planner-bench/trajopt:latest
# The base image must exist (scripts/build/build_trajopt.sh); it is not rebuilt or changed. Nothing is installed on the host.
# Needs network access (GitHub, Ubuntu packages). The pinned sources are ARGs at the top of
# scripts/build/descartes_driver/Dockerfile; tesseract's and trajopt's must be the ones the base image was built from.
set -eo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
IMAGE=${1:-planner-bench/descartes:latest}; JOBS=${2:-3}; BASE=${3:-planner-bench/trajopt:latest}
docker image inspect "$BASE" > /dev/null 2>&1 || { echo "the base image $BASE is missing: build it with scripts/build/build_trajopt.sh" >&2; exit 1; }
docker build --build-arg JOBS="$JOBS" --build-arg BASE="$BASE" -t "$IMAGE" "$HERE/descartes_driver"
echo "built $IMAGE"
docker run --rm --entrypoint cat "$IMAGE" /opt/trajopt/DESCARTES_VERSIONS
docker image inspect "$IMAGE" "$BASE" --format '{{index .RepoTags 0}} size {{.Size}} bytes'
