#!/bin/bash
# Start or stop the UR controller simulator for `planner-bench track controller`.
#   scripts/run/ursim_controller.sh start [ROBOT_TYPE]    (default UR5e)   prints the address to use as URSIM_HOST
#   scripts/run/ursim_controller.sh log > runs/tracks/controller/controller_stream.log     the controller's log, after a run
#   scripts/run/ursim_controller.sh stop
#
# WARNING (found 2026-11-24, docs/record/runs.md, T3 amendment 3): on the Jetson's 5.15 kernel every start of this container leaves
# its 1.5 GB in-memory image store pinned in the kernel after the container is removed (emulated amd64 programs run from an
# overlay filesystem are never released). Ten starts took about 14 GB; only a reboot gives it back. Do not use this on a
# shared board without a plan for that.
#
# What this runs, and what it does not (docs/record/runs.md, T3):
# - Image universalrobots/ursim_polyscopex:10.14.0. It is a Docker-in-Docker image for arm64 whose inner images
#   (controller, user interface, services) are all amd64: on an aarch64 host they run under QEMU user emulation
#   (the host needs qemu-x86_64 registered in binfmt_misc).
# - Only the controller container is loaded and started. The whole PolyScope X stack needs over 4 GB of image store;
#   the controller alone needs 1.5 GB, kept here in RAM (--tmpfs) so the disk is not used for it. The container's own
#   writable layer still takes about 1 GB of disk while it runs.
# - The inner Docker daemon needs the legacy iptables backend and no `raw` table on a Jetson kernel, and the classic
#   image store (scripts/run/ursim/daemon.json) to avoid keeping every image twice.
# - No ports are published (the host's Docker cannot publish ports on this kernel either): the controller is reached
#   at the container's bridge address, ports 30001 to 30004.
# - Without PolyScope there is no dashboard or Robot API. The robot is powered on with the controller's legacy
#   primary-interface commands ("power on", "brake release", "set robotmode run"), and its safety configuration is the
#   controller's default, never confirmed by a user interface.
set -eo pipefail
HERE=$(cd "$(dirname "$0")" && pwd); NAME=pb_ursim; IMAGE=universalrobots/ursim_polyscopex:10.14.0
case "${1:-}" in
  start)
    docker rm -f $NAME > /dev/null 2>&1 || true
    docker run -d --name $NAME --privileged -e ROBOT_TYPE="${2:-UR5e}" -e HOST_ARCH="$(uname -m)" \
      -e DOCKER_IPTABLES_LEGACY=1 -e DOCKER_INSECURE_NO_IPTABLES_RAW=1 --tmpfs /var/lib/docker:rw,exec,suid,dev,size=4g \
      -v "$HERE/ursim/daemon.json:/etc/docker/daemon.json:ro" -v "$HERE/ursim/start_controller_only.sh:/root/start_controller_only.sh:ro" \
      $IMAGE /root/start_controller_only.sh > /dev/null
    for i in $(seq 1 90); do
      if docker logs $NAME 2>&1 | grep -q "ROBOT_MODE_POWER_OFF"; then
        echo "controller up: URSIM_HOST=$(docker inspect $NAME --format '{{.NetworkSettings.IPAddress}}')"; exit 0
      fi
      sleep 2
    done
    echo "the controller did not come up in 3 minutes; see: docker logs $NAME" >&2; exit 1 ;;
  log) docker logs $NAME 2>&1 | grep -v "\[ROS2\] register" ;;       # the controller's own log, for the torque warnings and stops
  stop) docker rm -f $NAME > /dev/null && echo stopped ;;
  *) sed -n 2,4p "$0"; exit 2 ;;
esac
